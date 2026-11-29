"""Stage 3: the existing sole command owner, with raw-goal planning contracts.

The inherited coordinator retains the tested Servo/action arbitration, native
cancel stop and fresh resume acknowledgement. This layer admits requests only
after raw-input/scene checks and rechecks them before and during joint execution.
"""
import copy
import json
import time
import numpy as np
import rclpy
from rclpy.qos import QoSProfile,DurabilityPolicy
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String
from std_srvs.srv import Trigger,SetBool
from .supervisor import Supervisor
from .planning_contract import PlanningContract
from .planning_validation import validate_trajectory


class PlanningSupervisor(Supervisor):
    RESULT_MAX_AGE=3.0  # .3 s search + 2 s retiming/validation + transport; not a search setting
    ACTIVE=('BRAKING','PAUSING','PLANNING','EXECUTING')

    def __init__(self):
        super().__init__()
        self.follow_speed=int(self.declare_parameter('follow_tcp_mm_s',100).value)
        self.interface_enabled=bool(self.declare_parameter('planning_interface_enabled',False).value)
        if self.get_parameter('mode').value!='fake' or self.follow_speed!=100:self.interface_enabled=False
        self.contract=PlanningContract(self.interface_enabled,float(self.get_parameter('planning_time').value))
        self.pending_request=None;self.plan_snapshot=None;self.request_counter=0
        self.planning_outcome='DISABLED' if not self.interface_enabled else 'IDLE'
        self.last_rejection=[];self.execution_began=None
        self.planning_status=self.create_publisher(String,'/v3/planning_status',8)
        self.create_subscription(String,'/v3/target_snapshot',self.raw_target,8)
        self.create_subscription(String,'/v3/scene_audit',self.audit,
            QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_service(Trigger,'/v3/planning_request',self.request)
        self.create_service(Trigger,'/v3/planning_cancel',self.cancel_request)
        self.create_service(SetBool,'/v3/planning_interface_enabled',self.enable)
        self.create_timer(.04,self.report_planning)

    def sync_contract(self):
        self.contract.enabled=self.interface_enabled
        self.contract.supervisor_mode=self.mode;self.contract.supervisor_at=time.monotonic()
        return time.monotonic(),self.get_clock().now().nanoseconds

    def audit(self,msg):
        try:
            data=json.loads(msg.data);self.contract.scene=data if isinstance(data,dict) else None
        except (ValueError,TypeError):self.contract.scene=None

    def raw_target(self,msg):
        try:self.contract.update_target(json.loads(msg.data))
        except (ValueError,TypeError):self.contract.target=None
        target=self.contract.target or {}
        stable=target.get('stable_since')
        self.stable_at=stable if type(stable) in (int,float) and 0<=time.monotonic()-stable else time.monotonic()
        if self.pending_request is not None:
            reasons=self.identity_rejections(self.pending_request)
            if reasons:self.reject_active(reasons)

    def hand(self,msg):
        # This is the bounded Servo reference. It must never define the global
        # goal, target stability or the version of a planning request.
        age=(self.get_clock().now().nanoseconds-(msg.header.stamp.sec*10**9+msg.header.stamp.nanosec))*1e-9
        if msg.header.frame_id!='base_link' or not 0<=age<=.08:return
        self.goal=msg;self.goal_at=time.monotonic()
        if self.mode=='FOLLOW' and self.held:self.pose_pub.publish(msg)

    def joints(self,msg):
        super().joints(msg)
        try:
            if len(set(msg.name))!=len(msg.name):raise ValueError('duplicate joint names')
            indices=[msg.name.index(f'joint_{i}') for i in range(1,7)]
            self.contract.update_feedback([msg.position[i] for i in indices],[msg.velocity[i] for i in indices],
                msg.header.stamp.sec*10**9+msg.header.stamp.nanosec,time.monotonic(),self.get_clock().now().nanoseconds)
        except (ValueError,IndexError,TypeError):self.contract.feedback_valid=False;self.contract.rest_since=None

    def physical_stopped(self):
        now,stamp=self.sync_contract();gates=self.contract.readiness(now,stamp,self.ACTIVE+('IDLE','FOLLOW','RESUMING'))['gates']
        return gates['feedback_valid'] and gates['robot_stopped']

    def scene_in_sync(self):
        scene=self.contract.scene or {}
        return bool(self.scene_version and scene.get('environment_signature')==self.scene_version)

    def admission_rejections(self):
        now,stamp=self.sync_contract()
        reasons=[x for x in self.contract.readiness(now,stamp)['missing'] if x!='robot_stopped']
        if not self.interface_enabled:reasons.append('mode_disabled')
        if not self.held or not 0<=now-self.input_at<=.08:reasons.append('controller_input_invalid')
        if not self.scene_in_sync():reasons.append('scene_readback_not_synchronized')
        if self.plan_future is not None or self.execute_future is not None or self.execute_result_future is not None:
            reasons.append('previous_request_pending')
        return reasons

    def identity_rejections(self,request):
        target=self.contract.target or {};scene=self.contract.scene or {};reasons=[]
        for key in ('session_id','grip_generation','mapping_generation','target_version'):
            if target.get(key)!=request.get(key):reasons.append(key+'_changed')
        if scene.get('revision')!=request.get('scene_revision'):reasons.append('scene_changed')
        if self.scene_version!=request.get('environment_signature'):reasons.append('monitored_scene_changed')
        if request.get('cancel_generation')!=self.contract.cancel_generation:reasons.append('canceled')
        return reasons

    def can_auto_plan(self):
        return bool(self.get_parameter('auto_replan').value and not self.admission_rejections())

    def should_plan_after_stop(self):return self.pending_request is not None and self.planning_handoff

    def request_planning_stop(self):
        reasons=self.admission_rejections()
        if reasons:self.last_rejection=reasons;return False
        self.request_counter+=1;target=self.contract.target
        self.pending_request={key:copy.deepcopy(target[key]) for key in
            ('session_id','grip_generation','mapping_generation','target_version')}
        self.pending_request.update(request_id=self.request_counter,scene_revision=self.contract.scene['revision'],
            environment_signature=self.scene_version,cancel_generation=self.contract.cancel_generation)
        self.plan_snapshot=None;self.last_rejection=[];self.planning_outcome='STOPPING'
        super().request_planning_stop();return True

    def request(self,request,response):
        response.success=self.request_planning_stop()
        response.message=json.dumps(dict(status='ACCEPTED' if response.success else 'NOT_READY',
            request_id=self.request_counter if response.success else None,reasons=self.last_rejection))
        return response

    def enable(self,request,response):
        if request.data and self.get_parameter('mode').value!='fake':
            response.success=False;response.message='Stage 3 is qualified for fake only';return response
        if request.data and self.follow_speed!=100:
            response.success=False;response.message='Stage 3 requires the baseline 100 mm/s profile';return response
        self.cancel('planning mode changed')
        self.interface_enabled=bool(request.data);self.contract.enabled=self.interface_enabled
        response.success=True;response.message='Planning requests '+('enabled' if request.data else 'disabled')
        return response

    def cancel_request(self,request,response):
        self.cancel('explicit planning cancel')
        response.success=True;response.message=json.dumps(dict(status='CANCEL_REQUESTED',
            cancel_generation=self.contract.cancel_generation,physical_rest_confirmed=self.physical_stopped()))
        return response

    def cancel(self,reason):
        self.contract.cancel(reason);self.pending_request=None
        self.planning_outcome='CANCELED';super().cancel(reason)

    def fault(self,reason):
        self.contract.cancel(reason);self.pending_request=None;self.planning_outcome='FAULT'
        super().fault(reason)

    def close(self):
        from std_msgs.msg import Bool
        self.lease.publish(Bool(data=False))

    def reject_active(self,reasons):
        self.last_rejection=list(dict.fromkeys(reasons));self.cancel('planning invalidated: '+', '.join(self.last_rejection))

    def begin_plan(self):
        if self.pending_request is None:return
        now,stamp=self.sync_contract()
        reasons=self.contract.readiness(now,stamp,('BRAKING',))['missing']+self.identity_rejections(self.pending_request)
        if not self.interface_enabled:reasons.append('mode_disabled')
        if not self.scene_in_sync():reasons.append('scene_readback_not_synchronized')
        if reasons:self.reject_active(reasons);return
        if not self.command_ready() or not self.physical_stopped():return
        if self.plan_future is not None or self.execute_future is not None or self.execute_result_future is not None:return
        if not self.plan.service_is_ready() or not self.execute.server_is_ready() or not self.pause.service_is_ready():return
        self.plan_snapshot=self.contract.snapshot(now)
        self.plan_snapshot.update(self.pending_request)
        self.plan_snapshot['command_start']=dict(position_rad=self.command_q.tolist(),ros_stamp_ns=self.command_stamp_ns,
            received_monotonic=self.command_at)
        self.ticket=self.epoch.ticket(self.q);self.plan_start_command=self.command_q.copy()
        self.plan_goal=PoseStamped();self.plan_goal.header.frame_id='base_link'
        self.plan_goal.header.stamp=self.get_clock().now().to_msg()
        pose=self.plan_snapshot['target']
        self.plan_goal.pose.position.x,self.plan_goal.pose.position.y,self.plan_goal.pose.position.z=pose['position_m']
        (self.plan_goal.pose.orientation.x,self.plan_goal.pose.orientation.y,
         self.plan_goal.pose.orientation.z,self.plan_goal.pose.orientation.w)=pose['quaternion_xyzw']
        self.mode='PAUSING';self.planning_outcome='PAUSING';self.last_replan=now
        self.service_future=self.pause.call_async(SetBool.Request(data=True))

    def result_rejections(self,executing=False):
        if self.plan_snapshot is None:return ['no_snapshot']
        now,stamp=self.sync_contract()
        reasons=self.contract.result_rejection_reasons(self.plan_snapshot,now,stamp,owner_modes=self.ACTIVE,
            executing=executing,max_age=None if executing else self.RESULT_MAX_AGE)
        reasons+=self.identity_rejections(self.plan_snapshot)
        if not self.scene_in_sync():reasons.append('scene_readback_not_synchronized')
        return reasons

    def send_plan(self):
        reasons=self.result_rejections()
        if reasons:self.reject_active(reasons);return
        self.planning_outcome='PLANNING';super().send_plan()

    def planned(self,future,ticket):
        if future is not self.plan_future:return
        reasons=self.result_rejections()
        if self.mode!='PLANNING':reasons.append('request_no_longer_active')
        if reasons:
            self.plan_future=None
            if self.mode=='PLANNING':self.reject_active(reasons)
            return
        try:
            result=future.result().motion_plan_response
            if result.error_code.val!=1:
                self.plan_future=None;self.planning_outcome='NO_SOLUTION';self.pending_request=None;self.resume();return
            reasons=validate_trajectory(result.trajectory.joint_trajectory,self.plan_start_command)
        except Exception as exc:reasons=['invalid_planning_response: '+str(exc)]
        if reasons:self.plan_future=None;self.reject_active(reasons);return
        self.planning_outcome='EXECUTING';self.execution_began=time.monotonic()
        super().planned(future,ticket)

    def executed(self,result):
        active=result is self.execute_result_future and self.mode=='EXECUTING'
        if active:
            try:self.planning_outcome='COMPLETED' if result.result().status==4 else 'CANCELED'
            except Exception:self.planning_outcome='FAILED'
            self.pending_request=None
        super().executed(result)

    def resume(self):
        # Any coordinator-level rejection also closes the request; it must not
        # revive when FOLLOW resumes. Keep its snapshot for the audit trail.
        self.pending_request=None
        if self.planning_outcome in ('PAUSING','PLANNING','EXECUTING'):
            self.planning_outcome='REJECTED';self.last_rejection=['coordinator_rejected_start_or_result']
        super().resume()

    def tick(self):
        if self.pending_request is not None and self.mode in self.ACTIVE:
            if self.plan_snapshot is None:
                now,stamp=self.sync_contract()
                reasons=[x for x in self.contract.readiness(now,stamp,self.ACTIVE)['missing'] if x!='robot_stopped']
                reasons+=self.identity_rejections(self.pending_request)
            else:reasons=self.result_rejections(executing=self.mode=='EXECUTING')
            if reasons:self.reject_active(reasons)
        if self.mode=='EXECUTING' and self.execute_future is not None and self.execution_began is not None:
            if time.monotonic()-self.execution_began>.5:self.cancel('action acceptance deadline exceeded')
        super().tick()

    def report_planning(self):
        self.planning_status.publish(String(data=json.dumps(dict(schema=1,enabled=self.interface_enabled,
            mode=self.mode,status=self.planning_outcome,request_id=self.request_counter,
            cancel_generation=self.contract.cancel_generation,rejection_reasons=self.last_rejection,
            snapshot=self.plan_snapshot,physical_acceptance=False,
            command_owner='trajectory_action' if self.mode=='EXECUTING' else 'supervisor'))))


def main():
    from .observer_runtime import run_observer
    run_observer(PlanningSupervisor)
