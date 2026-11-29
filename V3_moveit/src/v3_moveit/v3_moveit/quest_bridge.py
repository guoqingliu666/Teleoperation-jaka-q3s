"""Quest UDP -> 有原始接收时间的末端目标。只连接输入，不拥有 SDK。"""
import json
import socket
import time
import numpy as np
from scipy.spatial.transform import Rotation
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener, TransformException
from .input import TargetStreams


class QuestBridge(Node):
    def __init__(self):
        super().__init__('quest_bridge')
        self.declare_parameter('bind', '0.0.0.0'); self.declare_parameter('port', 5006)
        self.declare_parameter('basis', [0.,0.,1.,-1.,0.,0.,0.,1.,0.])
        self.targets = TargetStreams(np.array(self.get_parameter('basis').value).reshape(3,3))
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.socket.bind((self.get_parameter('bind').value, self.get_parameter('port').value))
        self.socket.setblocking(False)
        self.tf = Buffer(); self.listener = TransformListener(self.tf, self)
        self.publisher = self.create_publisher(PoseStamped, '/v3/hand_target', 1)
        self.state = self.create_publisher(String, '/v3/input_state', 1)
        self.requested_publisher = self.create_publisher(PoseStamped, '/v3/hand_requested_target', 1)
        self.requested_state = self.create_publisher(String, '/v3/hand_requested_state', 1)
        self.snapshot_publisher = self.create_publisher(String, '/v3/target_snapshot', 8)
        self.feedback_at = -float('inf')
        self.supervisor_mode='BOOT'; self.supervisor_at=-float('inf')
        self.supervisor_auto_replan=False;self.planning_handoff=False
        self.governor_at=-float('inf'); self.constrained=False; self.servo_ready=False
        self.constraint_discards_input=True;self.servo_ready_at=-float('inf')
        self.create_subscription(JointState, '/joint_states', self.feedback, 1)
        self.create_subscription(String, '/v3/state', self.supervisor, 1)
        self.create_subscription(String, '/v3/follow_governor', self.governor, 1)
        self.create_timer(.004, self.receive)

    def supervisor(self, msg):
        try:
            data=json.loads(msg.data)
            self.supervisor_mode=data['mode']
            self.supervisor_auto_replan=(data.get('auto_replan') is True or data.get('planning_interface_enabled') is True)
            self.planning_handoff=data.get('planning_handoff') is True
            self.supervisor_at=time.monotonic()
        except (ValueError,KeyError,TypeError):
            self.supervisor_mode='BOOT';self.supervisor_auto_replan=False;self.planning_handoff=False

    def governor(self, msg):
        try:
            data=json.loads(msg.data)
            self.constrained=data['discard_input'] is True
            self.constraint_discards_input=data.get('discard_input_due_to_constraint',self.constrained) is True
            self.servo_ready=data['ready'] is True
            self.governor_at=time.monotonic()
            stamp=data.get('emitted_monotonic')
            # 回执沿用 Servo 的产生时间；不能把迟到的旧 ready 改成接收时刻。
            self.servo_ready_at=(stamp if self.servo_ready and type(stamp) in (int,float)
                and np.isfinite(stamp) and 0<=self.governor_at-stamp<.08 else -float('inf'))
        except (ValueError,KeyError,TypeError):
            self.governor_at=-float('inf');self.servo_ready_at=-float('inf')

    def feedback(self, msg):
        if all(f'joint_{i}' in msg.name for i in range(1,7)) and np.isfinite(msg.position).all():
            age = (self.get_clock().now().nanoseconds - (msg.header.stamp.sec*10**9 + msg.header.stamp.nanosec))/1e9
            if 0 <= age <= .024: self.feedback_at = time.monotonic()

    def control_input_gate(self, now):
        """新握持须就绪；已有握持可陪同一次自动规划完成交接。

        OMPL 的正常顺序是先制动、暂停 Servo、规划，再执行动作。
        如果把这些状态当成输入失效，刚开始制动就会虚构一次松手，
        Supervisor 永远走不到规划。继续读取只提供目标和取消条件；
        只有 Supervisor 在 FOLLOW 状态才把目标转发给 Servo。
        """
        fresh=(0<=now-self.supervisor_at<.08 and 0<=now-self.governor_at<.08)
        handoff=(self.planning_handoff and self.supervisor_auto_replan and self.targets.control.held and
                 self.supervisor_mode in ('BRAKING','PAUSING','PLANNING',
                                          'EXECUTING','CANCELING','RESUMING'))
        ready=fresh and (handoff or (self.servo_ready and self.supervisor_mode in ('IDLE','FOLLOW')))
        # 计划停车时保持原目标，移动手柄仍会让 Supervisor 取消旧计划。
        # 真实约束只限幅执行参考，原始请求和映射锚点始终保留。
        return ready, self.constraint_discards_input if handoff else self.constrained

    def receive(self):
        now = time.monotonic(); self.targets.expire(now)
        # 有界排空，处理所有追踪/停止边沿；过量排队直接失效，不能把老包续成新输入。
        for index in range(65):
            try: raw, source = self.socket.recvfrom(8192)
            except BlockingIOError: break
            if index == 64:
                self.targets.invalidate('INPUT_BACKLOG'); break
            try:
                reference = None
                if time.monotonic() - self.feedback_at <= .024:
                    try:
                        tf = self.tf.lookup_transform('base_link', 'tcp', rclpy.time.Time())
                        tf_age=(self.get_clock().now().nanoseconds-(tf.header.stamp.sec*10**9+tf.header.stamp.nanosec))/1e9
                        if 0<=tf_age<=.024:
                            p, q = tf.transform.translation, tf.transform.rotation
                            reference = ([p.x,p.y,p.z], Rotation.from_quat([q.x,q.y,q.z,q.w]).as_matrix())
                    except TransformException:
                        pass
                now = time.monotonic()
                ready, constrained = self.control_input_gate(now)
                control, requested = self.targets.consume(json.loads(raw), source, now, reference,
                    ready=ready, constrained=constrained)
                stamp=self.get_clock().now().to_msg()
                self.publish_target(control, self.publisher, stamp)
                self.publish_target(requested, self.requested_publisher, stamp)
                self.publish_snapshot(now,stamp,reference)
            except (ValueError, KeyError, TransformException, json.JSONDecodeError) as exc:
                self.targets.invalidate(str(exc))
        now = time.monotonic()
        for clutch, publisher in ((self.targets.control, self.state), (self.targets.requested, self.requested_state)):
            publisher.publish(String(data=json.dumps(dict(held=clutch.held, reason=clutch.reason,
                age_s=now-clutch.received if np.isfinite(clutch.received) else None,
                sequence=clutch.sequence, software_stop=clutch.stopped,
                # Supervisor 等桥接器自己看到 ready 后才结束规划交接。
                # 服务应答与 governor 是不同通道，不能假设它们按发送顺序到达。
                servo_ready=self.servo_ready and 0<=now-self.governor_at<.08,
                servo_ready_at=self.servo_ready_at if 0<=now-self.servo_ready_at<.08 else None))))
        if not self.targets.requested.held:
            self.publish_snapshot(now,self.get_clock().now().to_msg(),None)

    def publish_snapshot(self, now, stamp, reference):
        data=self.targets.snapshot(now);data['ros_stamp_ns']=stamp.sec*10**9+stamp.nanosec
        data['observed_monotonic']=now
        data['actual']=None
        data['operator_error_m']=data['operator_error_rad']=None
        data['reference_error_m']=data['reference_error_rad']=None
        if reference is not None:
            p,r=reference
            data['actual']=dict(position_m=list(p),quaternion_xyzw=Rotation.from_matrix(r).as_quat().tolist())
            for name,target in (('operator',self.targets.requested.target),('reference',self.targets.control.target)):
                if target is not None:
                    data[name+'_error_m']=float(np.linalg.norm(target.position-p))
                    data[name+'_error_rad']=float(Rotation.from_matrix(target.rotation @ r.T).magnitude())
        self.snapshot_publisher.publish(String(data=json.dumps(data,allow_nan=False)))

    def publish_target(self, target, publisher, stamp=None):
        if target is None:
            return
        msg = PoseStamped(); msg.header.frame_id = 'base_link'
        msg.header.stamp = stamp if stamp is not None else self.get_clock().now().to_msg()
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = target.position.tolist()
        q = Rotation.from_matrix(target.rotation).as_quat()
        msg.pose.orientation.x, msg.pose.orientation.y, msg.pose.orientation.z, msg.pose.orientation.w = q.tolist()
        publisher.publish(msg)


    def close(self):
        self.targets.invalidate('SHUTDOWN');self.socket.close()


def main():
    from .observer_runtime import run_observer
    run_observer(QuestBridge)
