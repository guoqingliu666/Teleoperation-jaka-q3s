"""纯输入逻辑：时效、松握离合和相对位姿；不含逆解或机器人通信。"""
from dataclasses import dataclass
import ipaddress
import math
import uuid
import numpy as np
from scipy.spatial.transform import Rotation


def vector(value, names):
    if isinstance(value, dict): value = [value[k] for k in names]
    a = np.asarray(value, dtype=float)
    if a.shape != (len(names),) or not np.isfinite(a).all(): raise ValueError('invalid vector')
    return a


@dataclass
class Target:
    position: np.ndarray
    rotation: np.ndarray
    sequence: int
    received: float


class TargetStability:
    """Raw-pose anchor, independent of heartbeat and execution-reference motion.

    2 mm / 0.01745 rad and 250 ms retain the existing Supervisor criterion.
    Compare against the window anchor, never just against the previous sample.
    """
    def __init__(self, window=.25, position_tolerance=.002, rotation_tolerance=.01745):
        self.window=window; self.position_tolerance=position_tolerance
        self.rotation_tolerance=rotation_tolerance; self.reset()

    def reset(self):
        self.anchor=None; self.since=None; self.received=-math.inf

    def observe(self, target):
        if self.anchor is None or target.received-self.received>.08 or (
                np.linalg.norm(target.position-self.anchor[0])>self.position_tolerance or
                Rotation.from_matrix(target.rotation @ self.anchor[1].T).magnitude()>self.rotation_tolerance):
            self.anchor=(target.position.copy(),target.rotation.copy());self.since=target.received
        self.received=target.received

    def stable(self, now):
        return (self.since is not None and 0<=now-self.received<=.08
                and now-self.since>=self.window)


class Clutch:
    def __init__(self, basis, timeout=.08):
        self.basis = np.asarray(basis, dtype=float)
        if self.basis.shape != (3,3) or not np.allclose(self.basis.T @ self.basis, np.eye(3), atol=1e-8):
            raise ValueError('tracking basis must be orthogonal')
        self.timeout = timeout
        self.source = None; self.sequence = -1; self.source_time = -1.
        self.received = -math.inf; self.previous = None
        self.released = False; self.held = False; self.anchor = None
        self.target = None; self.reason = 'WAIT_RELEASE'; self.stopped = False
        self.minimum_clock_offset = None
        self.relay_session = None
        self.session_id=uuid.uuid4().hex
        self.grip_generation=0; self.mapping_generation=0; self.target_version=0
        self.stability=TargetStability(); self.last_target=None

    def invalidate(self, reason):
        self.released = False; self.held = False; self.anchor = None
        self.target = None; self.previous = None; self.reason = reason
        self.stability.reset()

    def expire(self, now):
        if now - self.received > self.timeout: self.invalidate('INPUT_STALE')

    def relay_received(self, packet, source, now):
        """识别本机转发服务确认的新连接，并返回原始接收时间。

        网页刷新会重置网页时钟和序号；服务重启还会换 UDP 源端口。
        只有更新且未过期的连接标识才能重建这些基准，旧包不能把基准改回去。
        新连接清除旧锚点和松握许可，必须松 Grip 再握才能跟随。
        """
        relay = packet.get('_quest_relay')
        if relay is None:
            # 保留离线输入和旧转发器的兼容性，但建立连接边界后不能降级。
            if self.relay_session is not None:
                raise ValueError('missing current relay session')
            return now
        if not isinstance(relay, dict):
            raise ValueError('invalid relay metadata')
        # 5006 也兼容旧远端 UDP 输入；远端不能自称本机转发器来换掉其
        # 已锁定来源。recvfrom 给出的源地址必须属于 loopback。
        if (not isinstance(source, tuple) or len(source) != 2 or
                not isinstance(source[0], str) or not ipaddress.ip_address(source[0]).is_loopback):
            raise ValueError('relay metadata requires loopback source')
        session, received = relay.get('session'), relay.get('received_monotonic')
        if type(session) is not int or session <= 0:
            raise ValueError('invalid relay session')
        if (type(received) not in (int, float) or not math.isfinite(received) or
                not math.isfinite(now) or not 0 <= now-received < self.timeout):
            raise ValueError('relay packet stale or from future')
        if self.relay_session is not None and session < self.relay_session:
            raise ValueError('retired relay session')
        if session != self.relay_session:
            self.invalidate('WAIT_RELEASE')
            self.relay_session = session
            self.session_id=uuid.uuid4().hex
            self.source = source
            self.sequence = -1; self.source_time = -1.
            self.received = -math.inf
            self.minimum_clock_offset = None
            # stopped 不在这里清除。仍沿用原规则：有效松 Grip 才解除软件停止。
        return received

    def consume(self, packet, source, received, robot_position, robot_rotation, *, ready=True, constrained=False):
        try:
            seq, stamp = packet['sequence'], packet['unity_time_s']
            if type(seq) is not int or isinstance(stamp, bool) or not math.isfinite(stamp):
                raise ValueError('missing source sequence/time')
            received = self.relay_received(packet, source, received)
            if self.source is not None and source != self.source: raise ValueError('source changed')
            if seq <= self.sequence or stamp <= self.source_time: raise ValueError('reordered/replayed packet')
            offset=received-stamp
            if self.minimum_clock_offset is not None and offset-self.minimum_clock_offset>self.timeout:
                raise ValueError('source stream delayed/backlogged')
            self.minimum_clock_offset=offset if self.minimum_clock_offset is None else min(offset,self.minimum_clock_offset)
            right = packet['right']
            if any(type(right.get(k)) is not bool for k in ('connected', 'tracked', 'pose_valid')):
                raise ValueError('invalid tracking flags')
            p = vector(right['position_m'], 'xyz')
            q = vector(right['rotation_xyzw'], 'xyzw')
            if abs(np.linalg.norm(q) - 1) > .01: raise ValueError('non-unit quaternion')
            r = Rotation.from_quat(q).as_matrix()
            grip = right['grip']
            if isinstance(grip, bool) or not math.isfinite(grip) or not 0 <= grip <= 1:
                raise ValueError('invalid grip')
            click = right.get('thumbstick_click', False)
            if type(click) is not bool: raise ValueError('invalid stop button')
            if self.previous is not None:
                pp, pr = self.previous
                if (stamp - self.source_time > self.timeout or received - self.received > self.timeout
                    or np.linalg.norm(p-pp) > .08 or Rotation.from_matrix(r @ pr.T).magnitude() > .5):
                    self.invalidate('INPUT_GAP_OR_JUMP')
            self.source = source; self.sequence = seq; self.source_time = stamp; self.received = received
            self.previous = (p, r)
            if click:
                self.stopped = True; self.invalidate('SOFTWARE_STOP'); return None
            if not all(right[k] for k in ('connected','tracked','pose_valid')):
                self.invalidate('TRACKING_LOST'); return None
            if not ready:
                self.invalidate('WAIT_ROBOT_READY'); return None
            if grip < .3:
                self.invalidate('RELEASED'); self.released = True; self.stopped = False; return None
            if self.stopped or not self.released: return None
            if grip > .7 and not self.held:
                self.anchor = (p.copy(), r.copy(), vector(robot_position, 'xyz'), np.array(robot_rotation))
                self.held = True
                self.grip_generation+=1;self.mapping_generation+=1
                self.last_target=None
            if not self.held: return None
            hp, hr, rp, rr = self.anchor
            target_p = rp + self.basis @ (p-hp)
            target_r = self.basis @ (r @ hr.T) @ self.basis.T @ rr
            # 执行限制不拥有输入映射。constrained 仅为旧调用兼容保留；
            # 唯一锚点只能在合法 Grip 起始建立，执行限幅由 TargetStreams 完成。
            # 内容代次按同一稳定容差与固定内容锚点判定；小幅抖动不使未来
            # 规划结果永远过期，缓慢累计移动仍会越过锚点并增加代次。
            changed=(self.last_target is None or
                np.linalg.norm(target_p-self.last_target.position)>self.stability.position_tolerance or
                Rotation.from_matrix(target_r @ self.last_target.rotation.T).magnitude()>self.stability.rotation_tolerance)
            if changed:
                self.target_version+=1
            self.target = Target(target_p, target_r, seq, received)
            if changed:self.last_target=self.target
            self.stability.observe(self.target)
            self.reason = 'FOLLOWING'
            return self.target
        except (KeyError, TypeError, ValueError, OverflowError) as exc:
            self.invalidate('REJECTED: ' + str(exc))
            raise ValueError(self.reason) from exc


class ExecutionReference:
    """Execution eligibility and reference only; never owns a mapping anchor."""
    def __init__(self, requested):
        self.requested=requested;self.held=False;self.target=None
        self.reason='WAIT_RELEASE';self.blocked=False

    def __getattr__(self, name):
        if name in ('received','sequence','stopped'):return getattr(self.requested,name)
        raise AttributeError(name)

    def invalidate(self, reason):
        self.held=False;self.target=None;self.reason=reason;self.blocked=True


class TargetStreams:
    """One raw mapping, one derived execution reference, no history queue.

    A temporary constraint bounds the reference to the same 5 mm / 1 degree
    envelope as before. It cannot consume raw travel or rotate the raw anchor.
    On recovery the newest request flows through the existing Servo governors,
    Ruckig and final guards. Fault/feedback loss still revoke execution until a
    new released-then-held Grip; continuing display cannot rearm the robot.
    """
    def __init__(self, basis):
        self.requested = Clutch(basis)
        self.control = ExecutionReference(self.requested)

    def expire(self, now):
        self.requested.expire(now)
        if not self.requested.held:self.control.invalidate(self.requested.reason)

    def invalidate(self, reason):
        self.control.invalidate(reason)
        self.requested.invalidate(reason)

    def consume(self, packet, source, received, robot_reference, *, ready, constrained):
        p, r = robot_reference if robot_reference is not None else (None, None)
        try:
            previous_grip=self.requested.grip_generation
            requested = self.requested.consume(packet, source, received, p, r,
                ready=(ready and robot_reference is not None) or self.requested.held)
            if requested is None:
                self.control.invalidate(self.requested.reason)
                return None,None
            if not ready or robot_reference is None:
                self.control.invalidate('WAIT_ROBOT_READY')
                return None,requested
            if self.requested.grip_generation!=previous_grip:self.control.blocked=False
            if self.control.blocked:return None,requested
            target_p=requested.position.copy();target_r=requested.rotation.copy()
            if constrained:
                error=target_p-p;length=np.linalg.norm(error)
                if length>.005:target_p=np.asarray(p)+error*(.005/length)
                turn=Rotation.from_matrix(target_r @ np.asarray(r).T).as_rotvec();angle=np.linalg.norm(turn)
                if angle>math.radians(1):
                    target_r=Rotation.from_rotvec(turn*(math.radians(1)/angle)).as_matrix() @ r
            control=Target(target_p,target_r,requested.sequence,requested.received)
            self.control.target=control;self.control.held=True
            self.control.reason='FOLLOWING_LIMITED' if constrained else 'FOLLOWING'
            return control,requested
        except ValueError:
            self.invalidate('REJECTED_INPUT')
            raise

    def snapshot(self, now):
        raw=self.requested
        def pose(target):
            return None if target is None else dict(position_m=target.position.tolist(),
                quaternion_xyzw=Rotation.from_matrix(target.rotation).as_quat().tolist())
        return dict(schema=1,session_id=raw.session_id,relay_session=raw.relay_session,
            grip_generation=raw.grip_generation,mapping_generation=raw.mapping_generation,
            target_version=raw.target_version,input_sequence=raw.sequence,frame_id='base_link',
            source_time_s=raw.source_time,received_monotonic=raw.received if math.isfinite(raw.received) else None,
            valid=raw.held,fresh=0<=now-raw.received<=raw.timeout,stable=raw.held and raw.stability.stable(now),
            stable_since=raw.stability.since,reason=raw.reason,execution_valid=self.control.held,
            execution_reason=self.control.reason,requested=pose(raw.target),reference=pose(self.control.target))
