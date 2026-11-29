"""Read-only visual prompts and telemetry for the desktop and headset."""
import argparse,json,time,os
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_parameter_events
from rcl_interfaces.msg import ParameterEvent, ParameterType
from rcl_interfaces.srv import GetParameters
from std_msgs.msg import String
from sensor_msgs.msg import JointState
from geometry_msgs.msg import PoseStamped
from trajectory_msgs.msg import JointTrajectory
from operator_target import TargetHistory, REQUESTED_SOURCE
from operator_guidance import live_phase
from operator_servo_diagnostics import TcpJacobian, command_anchor, protection, governor_protection
import xml.etree.ElementTree as ET
from numpy.linalg import LinAlgError
import math
ROOT=Path.cwd()
from operator_settings import atomic,RUNTIME
parser=argparse.ArgumentParser();parser.add_argument("--continuous",action="store_true");parser.add_argument("--mode",choices=["fake","hardware"],default="fake");parser.add_argument('--session-started',type=float)
parser.add_argument('--diagnostics', type=Path)
args=parser.parse_args()

HARD_LIMIT = 'moveit_servo.hard_stop_singularity_threshold'
SLOW_LIMIT = 'moveit_servo.lower_singularity_threshold'

class Cues(Node):
    def __init__(self):
        super().__init__('v3_operator_audio_cues',start_parameter_services=False,enable_rosout=False)
        self.phase=0;self.held=False;self.due=None;self.state={};self.input={};self.last_print=0.;self.ready=False;self.input_at=0.;self.state_at=0.;self.joints=[];self.joints_at=0.;self.position=[];self.velocity=[];self.sample_due=0.;self.settings_at=0.;self.rate=20
        self.followed=False;self.instruction=''
        self.model = None
        self.hard_stop = self.slowdown = None
        self.limit_query = None
        self.query_at = -math.inf
        self.command = None
        self.command_at = 0.
        self.last_q = self.condition = None
        self.last_event = None
        self.diagnostics_error = False
        self.controller_fault = ''
        self.limit_client = self.create_client(GetParameters, '/servo_node/get_parameters')
        self.create_subscription(ParameterEvent, '/parameter_events', self.parameter_update, qos_profile_parameter_events)
        self.create_subscription(String, '/robot_description', self.model_update,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(String, '/v3/controller_fault', self.fault_update,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(JointTrajectory, '/v3/servo_trajectory', self.command_update,
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_subscription(String,"/v3/state",self.state_update,10)
        self.create_subscription(JointState,"/joint_states",self.joint_update,10)
        self.create_subscription(String,'/v3/input_state',self.inputs,10)
        self.governor={};self.governor_at=-math.inf
        self.create_subscription(String,'/v3/follow_governor',self.governor_update,1)
        self.targets=TargetHistory(time.monotonic());self.target_due=0.
        self.create_subscription(PoseStamped,'/v3/hand_target',self.target_update,1)
        self.requested_targets=TargetHistory(self.targets.started, source=REQUESTED_SOURCE)
        self.create_subscription(PoseStamped,REQUESTED_SOURCE,self.requested_target_update,1)
        self.create_subscription(String,'/v3/hand_requested_state',self.requested_inputs,10)
        self.create_timer(.008,self.tick)
        if not args.continuous:self.prompt('握住右侧 Grip，轻移手柄')
    def model_update(self, msg):
        self.model = self.last_q = self.condition = None
        try:
            self.model = TcpJacobian(msg.data)
        except (ValueError, ET.ParseError, AttributeError, KeyError, RuntimeError) as exc:
            print(f'无法用本次模型复核奇异保护：{exc}', flush=True)

    def parameter_update(self, msg):
        if msg.node == '/servo_node' and any(p.name in (HARD_LIMIT, SLOW_LIMIT) for p in
                [*msg.new_parameters, *msg.changed_parameters, *msg.deleted_parameters]):
            if self.limit_query is not None:
                self.limit_client.remove_pending_request(self.limit_query)
                self.limit_query = None
            self.hard_stop = self.slowdown = None
            self.query_at = -math.inf

    def read_limits(self, now):
        if self.hard_stop is not None:
            return
        if self.limit_query is not None and self.limit_query.done():
            try:
                reply = self.limit_query.result()
            except RuntimeError:
                reply = None
            self.limit_query = None
            if reply and len(reply.values) == 2 and all(v.type == ParameterType.PARAMETER_DOUBLE for v in reply.values):
                hard, slow = (v.double_value for v in reply.values)
                if 0 < slow < hard and math.isfinite(hard):
                    self.hard_stop, self.slowdown = hard, slow
                    return
        if now - self.query_at >= 1 and self.limit_client.service_is_ready():
            if self.limit_query is not None:
                self.limit_client.remove_pending_request(self.limit_query)
            self.query_at = now
            self.limit_query = self.limit_client.call_async(GetParameters.Request(names=[HARD_LIMIT, SLOW_LIMIT]))

    def command_update(self, msg):
        self.command = command_anchor(msg, self.get_clock().now().nanoseconds)
        self.command_at = time.monotonic()

    def fault_update(self, msg):
        self.controller_fault = msg.data

    def governor_update(self,msg):
        try:self.governor=json.loads(msg.data);self.governor_at=time.monotonic()
        except (ValueError,TypeError):self.governor_at=-math.inf

    def report(self, now, phase, code, notice, command, condition, target):
        reason = notice['reason'] if notice else None
        key = phase, code, reason
        if now - self.last_print < 1 and key == self.last_event:
            return
        self.last_print, self.last_event = now, key
        mode = self.state.get('mode') if now - self.state_at < .5 else None
        input_reason = self.input.get('reason') if now - self.input_at < .5 else None
        fresh = now - self.joints_at < .5
        message = notice['title'] + '。' + notice['detail'] if notice else '运行状态：' + (mode or '等待新状态')
        event = dict(message=message, control_mode=mode, input_reason=input_reason or '等待新输入状态',
                     joint_degrees=self.joints if fresh else [], joint_feedback_fresh=fresh,
                     guide_phase=phase, servo_code=code, protection=notice)
        print('OP ' + json.dumps(event, ensure_ascii=False), flush=True)
        if args.diagnostics is None:
            return
        row = dict(monotonic=now, session_started=args.session_started, mode=args.mode, control_mode=mode,
                   input_reason=input_reason, phase=phase, servo_code=code, protection=reason,
                   state_received_monotonic=self.state_at if mode else None,
                   input_received_monotonic=self.input_at if input_reason else None,
                   hard_stop_threshold=self.hard_stop, slowdown_threshold=self.slowdown,
                   controller_fault=self.controller_fault if phase=='fault' else None,
                   command_condition_number='infinite' if condition==math.inf else condition,
                   command_stamp_ns=command[0] if command else None, command_q_rad=command[1] if command else None,
                   feedback_monotonic=self.joints_at if fresh else None, measured_q_rad=self.position if fresh else None,
                   target_base_link=target,
                   requested_target_base_link=self.requested_targets.active_target(now, max_age=.08),
                   follow_governor=self.governor if now-self.governor_at<.08 else None)
        try:
            with args.diagnostics.open('a', encoding='utf-8') as stream:
                stream.write(json.dumps(row, ensure_ascii=False, allow_nan=False) + '\n')
            self.diagnostics_error = False
        except OSError as exc:
            if not self.diagnostics_error:
                print(f'会话保护记录写入失败：{exc}', flush=True)
            self.diagnostics_error = True

    def joint_update(self,msg):
        positions=dict(zip(msg.name,msg.position))
        values=[positions.get('joint_'+str(i)) for i in range(1,7)]
        if all(isinstance(v,(int,float)) and math.isfinite(v) for v in values):
            self.joints=[round(math.degrees(v),1) for v in values];self.joints_at=time.monotonic();self.position=values;velocities=dict(zip(msg.name,msg.velocity));self.velocity=[velocities.get("joint_"+str(i)) for i in range(1,7)]
            if not all(isinstance(v,(int,float)) and math.isfinite(v) for v in self.velocity):self.velocity=[]
    def state_update(self,msg):
        self.state=json.loads(msg.data);self.state_at=time.monotonic()
    def target_update(self,msg):
        self.record_target(self.targets,msg)
    def requested_target_update(self,msg):
        self.record_target(self.requested_targets,msg)
    def requested_inputs(self,msg):
        self.requested_targets.inputs(json.loads(msg.data),time.monotonic())
    def record_target(self,history,msg):
        p=msg.pose.position;q=msg.pose.orientation
        stamp=msg.header.stamp.sec+msg.header.stamp.nanosec/1e9
        age=self.get_clock().now().nanoseconds/1e9-stamp
        history.pose([p.x,p.y,p.z],[q.x,q.y,q.z,q.w],msg.header.frame_id,stamp,age,time.monotonic())
    def prompt(self,text):
        self.instruction=text
        print('OP '+json.dumps(dict(message=text,instruction=text),ensure_ascii=False),flush=True)
    def inputs(self,msg):
        d=json.loads(msg.data);self.input=d;now=time.monotonic();self.input_at=now;held=d.get('held') is True
        self.targets.inputs(d,now)
        if args.continuous:
            self.held=held;return
        if self.phase in (0,3) and held and not self.held:
            self.phase+=1;self.due=now+.5
        if self.phase in (1,2) and not held and d.get('reason')=='RELEASED':
            self.phase=6;self.due=now+3.;self.prompt('已松开，等待第二次检查')
        if self.phase in (4,5) and d.get('software_stop') is True:
            self.phase=7;self.due=None;self.prompt('已收到停止指令，松开 Grip')
        self.held=held
    def tick(self):
        now=time.monotonic()
        if now>=self.target_due:
            self.target_due=now+1/30
            # 两条流只供显示。请求球不能替代经过离合限幅的执行目标，
            # 否则受限后看起来会一直“追不上”；分别保存各自时效。
            display = self.requested_targets.snapshot(now)
            display['execution'] = self.targets.snapshot(now)
            atomic(ROOT/'.cache/operator/target_state.json', display)
        if now-self.settings_at>.5:
            self.settings_at=now
            self.read_limits(now)
            try:self.rate=max(1,min(60,int(json.loads(RUNTIME.read_text()).get('scope_hz',20))))
            except (OSError,ValueError,TypeError):self.rate=20
        if now>=self.sample_due:
            self.sample_due=max(now-.05,self.sample_due)+1/max(20,self.rate)
            phase=live_phase(self.state,self.input,now,self.state_at,self.input_at,self.joints_at,self.followed)
            if phase=='waiting_feedback' and not self.ready:phase='starting'
            if phase=='following':self.followed=True
            if not self.ready and phase in ('ready','following'):
                self.ready=True
                if args.continuous:print('OP '+json.dumps(dict(message='遥操作已就绪。',ready=True),ensure_ascii=False),flush=True)
            code = self.state.get('servo_code') if now - self.state_at < .08 else None
            command = self.command if now - self.command_at < .08 else None
            target = self.targets.active_target(now, max_age=.08)
            condition = None
            if phase == 'following' and self.model is not None and command and target:
                if command[1] != self.last_q:
                    self.last_q = command[1]
                    try:
                        self.condition = self.model.condition(self.last_q)
                    except (ValueError, LinAlgError, RuntimeError):
                        self.condition = None
                condition = self.condition
            notice = protection(phase, code, condition, self.hard_stop, self.slowdown)
            if now-self.governor_at<.08:
                notice = governor_protection(phase,code,self.governor) or notice
            if notice and notice['halt']:
                phase = 'protection_stop'
            elif phase == 'fault' and self.controller_fault:
                notice = dict(reason='controller_fault', title='控制器保护停机', detail=self.controller_fault, halt=True)
            atomic(ROOT/'.cache/operator/telemetry.json',dict(received_monotonic=self.joints_at,mode=args.mode,position=self.position,velocity=self.velocity,
                   input_received_monotonic=self.input_at,input_reason=self.input.get("reason"),input_age_s=self.input.get("age_s",999),
                   guide_phase=notice['reason'] if phase=='protection_stop' else phase,
                   guide_updated=now,session_started=args.session_started,check_instruction=self.instruction,
                   protection=notice))
            self.report(now, phase, code, notice, command, condition, target)
        if args.continuous:return
        if self.due is None or time.monotonic()<self.due:return
        self.due=None
        if self.phase==1:
            self.phase=2;self.prompt('现在松开 Grip')
        elif self.phase==6:
            self.phase=3;self.prompt('再次握住 Grip，轻移手柄')
        elif self.phase==4:
            self.phase=5;self.prompt('按下右摇杆，检查停止')
rclpy.init();node=Cues();end=float("inf") if args.continuous else time.monotonic()+65
owner=os.getppid()
try:
    while rclpy.ok() and time.monotonic()<end and os.getppid()==owner:rclpy.spin_once(node,timeout_sec=.05)
except (KeyboardInterrupt,rclpy.executors.ExternalShutdownException):pass
finally:
    node.destroy_node()
    if rclpy.ok():rclpy.shutdown()
