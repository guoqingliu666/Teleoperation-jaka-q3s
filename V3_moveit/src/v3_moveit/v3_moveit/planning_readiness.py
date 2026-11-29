"""Read-only ROS adapter for the staged planning contract; no motion outputs."""
import json
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile,DurabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger,SetBool
from .planning_contract import PlanningContract


class PlanningReadiness(Node):
    def __init__(self):
        super().__init__('planning_readiness')
        self.contract=PlanningContract(self.declare_parameter('enabled',False).value,
            self.declare_parameter('search_budget_s',.3).value)
        self.publisher=self.create_publisher(String,'/v3/planning_readiness',1)
        self.create_subscription(String,'/v3/target_snapshot',self.target,8)
        self.create_subscription(String,'/v3/scene_audit',self.scene,QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(JointState,'/joint_states',self.feedback,8)
        self.create_subscription(String,'/v3/state',self.state,1)
        self.create_service(Trigger,'/v3/planning_preview',self.preview)
        self.create_timer(.04,self.tick)

    def target(self,msg):
        try:self.contract.update_target(json.loads(msg.data))
        except (ValueError,TypeError):self.contract.target=None

    def scene(self,msg):
        try:self.contract.scene=json.loads(msg.data)
        except (ValueError,TypeError):self.contract.scene=None

    def state(self,msg):
        try:
            data=json.loads(msg.data)
            self.contract.supervisor_mode=data['mode'];self.contract.supervisor_at=time.monotonic()
            self.contract.enabled=data.get('planning_interface_enabled') is True
        except (ValueError,TypeError,KeyError):self.contract.supervisor_mode='BOOT'

    def feedback(self,msg):
        try:
            if len(set(msg.name))!=len(msg.name):raise ValueError('ambiguous joint names')
            indices=[msg.name.index(f'joint_{i}') for i in range(1,7)]
            self.contract.update_feedback([msg.position[i] for i in indices],[msg.velocity[i] for i in indices],
                msg.header.stamp.sec*10**9+msg.header.stamp.nanosec,time.monotonic(),self.get_clock().now().nanoseconds)
        except (ValueError,IndexError,TypeError):self.contract.feedback_valid=False;self.contract.rest_since=None

    def tick(self):
        self.publisher.publish(String(data=json.dumps(self.contract.readiness(time.monotonic(),self.get_clock().now().nanoseconds))))

    def preview(self,request,response):
        response.success=False
        response.message=json.dumps(self.contract.preview(time.monotonic(),self.get_clock().now().nanoseconds))
        return response



def main():
    from .observer_runtime import run_observer
    run_observer(PlanningReadiness)
