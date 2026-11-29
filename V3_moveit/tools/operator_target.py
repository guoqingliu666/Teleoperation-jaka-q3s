"""Read-only target samples and five-second trails in robot base coordinates."""
import math
from collections import deque

TTL = 5.0
FRESH = .15
CONTROL_SOURCE = '/v3/hand_target'
REQUESTED_SOURCE = '/v3/hand_requested_target'


def finite_vector(value, size):
    return (isinstance(value, (list, tuple)) and len(value) == size and
            all(type(v) in (int, float) and math.isfinite(v) for v in value))


class TargetHistory:
    def __init__(self, started, source=CONTROL_SOURCE):
        if source not in (CONTROL_SOURCE, REQUESTED_SOURCE):
            raise ValueError('unknown target source')
        self.source = source
        self.started = started
        self.points = deque(maxlen=750)
        self.target = None
        self.segment = 0
        self.held = False
        self.input_at = -math.inf
        self.reason = 'WAIT_RELEASE'
        self.last_stamp = -math.inf
        self.last_sample = -math.inf

    def inputs(self, data, now):
        held = (data.get('held') is True and type(data.get('age_s')) in (int, float)
                # The bridge timestamps its tick before receiving the packet,
                # so same-tick input age can be a few milliseconds negative.
                and -.01 <= data['age_s'] <= .08 and not data.get('software_stop'))
        if held and not self.held:
            self.segment += 1
            self.last_sample = -math.inf
            self.target = None
        self.held = held
        self.reason = str(data.get('reason', '等待输入'))
        self.input_at = now

    def pose(self, position, quaternion, frame, source_stamp, source_age, now):
        if not (frame == 'base_link' and finite_vector(position, 3) and
                finite_vector(quaternion, 4) and abs(sum(v*v for v in quaternion)-1) < .02 and
                math.isfinite(source_stamp) and source_stamp > self.last_stamp and
                0 <= source_age <= .08 and self.held and 0 <= now-self.input_at <= .08):
            return False
        if self.target is not None and now-self.target['received_monotonic'] > FRESH:
            self.segment += 1
            self.last_sample = -math.inf
        self.last_stamp = source_stamp
        self.target = dict(position_m=list(position), quaternion_xyzw=list(quaternion),
                           received_monotonic=now, source_stamp=source_stamp)
        if now-self.last_sample >= 1/60:
            self.points.append(dict(position_m=list(position), received_monotonic=now, segment=self.segment))
            self.last_sample = now
        return True

    def active_target(self, now, max_age=FRESH):
        if (self.held and 0 <= now-self.input_at <= .08 and self.target is not None and
                0 <= now-self.target['received_monotonic'] < max_age):
            return self.target
        return None

    def snapshot(self, now):
        while self.points and now-self.points[0]['received_monotonic'] >= TTL:
            self.points.popleft()
        target = self.active_target(now)
        return dict(schema=1, frame='base_link', source=self.source, updated=now,
                    session_started=self.started, active=target is not None, reason=self.reason,
                    target=target, trail=list(self.points), trail_seconds=TTL)


def current_target(data, now, session_started=0):
    """Reject stale/old-session/malformed display data; never retain old axes."""
    if not (isinstance(data, dict) and data.get('frame') == 'base_link' and
            data.get('source') in (CONTROL_SOURCE, REQUESTED_SOURCE) and data.get('session_started', -1) >= session_started and
            0 <= now-data.get('updated', -math.inf) < FRESH and data.get('active') is True):
        return None
    target = data.get('target')
    if not isinstance(target, dict):
        return None
    q = target.get('quaternion_xyzw')
    if (not finite_vector(target.get('position_m'), 3) or not finite_vector(q, 4) or
            abs(sum(v*v for v in q)-1) >= .02 or
            not 0 <= now-target.get('received_monotonic', -math.inf) < FRESH):
        return None
    return target


def current_execution_target(data, now, session_started=0):
    """黄色球表示手柄请求；执行目标另存，不能用请求球冒充控制指令。"""
    if not isinstance(data, dict):
        return None
    execution = data.get('execution', {})
    if (not isinstance(execution, dict) or execution.get('source') != CONTROL_SOURCE or
            execution.get('session_started') != data.get('session_started')):
        return None
    return current_target(execution, now, session_started)


def target_separation(requested, execution):
    """比较同一轮附近的两个目标，不把它称为机械臂实际跟随误差。

    受限时执行参考可限幅，原始请求不变；实际动作仍经过 Servo 的动态约束。
    请求球仍保存原始手柄位置，因此二者可以持续分离。不同轮消息
    可能短暂错开，超过 4 ms 时暂不显示差值，等下一对新鲜样本。
    """
    if requested is None or execution is None:
        return None
    stamps = [p.get('source_stamp') for p in (requested, execution)]
    if not finite_vector(stamps, 2) or abs(stamps[0] - stamps[1]) > .004:
        return None
    distance = math.dist(requested['position_m'], execution['position_m']) * 1000
    qa, qb = requested['quaternion_xyzw'], execution['quaternion_xyzw']
    dot = abs(sum(a*b for a,b in zip(qa,qb)))
    norm = math.sqrt(sum(v*v for v in qa)*sum(v*v for v in qb))
    angle = math.degrees(2*math.acos(min(1., dot/norm)))
    return dict(distance_mm=distance, angle_deg=angle, separated=distance>1. or angle>math.degrees(.002))
