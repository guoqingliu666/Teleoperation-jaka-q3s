"""Exercise the real bridge receive callback with synthetic I/O, no ROS graph or UDP."""
import json
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch
import numpy as np
from builtin_interfaces.msg import Time as TimeMessage

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'src/v3_moveit'))
from v3_moveit.input import TargetStreams
from v3_moveit.quest_bridge import QuestBridge
from verify_offline import packet


class Publisher:
    def __init__(self):self.messages=[]
    def publish(self,msg):self.messages.append(msg)


class Receiver:
    def __init__(self):self.queue=[]
    def recvfrom(self,_):
        if not self.queue:raise BlockingIOError
        return json.dumps(self.queue.pop(0)).encode(),('127.0.0.1',1)


class Bridge(QuestBridge):
    def __init__(self):
        self.origin=10.;self.now=10.;self.servo_ready_at=-float('inf');self.targets=TargetStreams([[0,0,1],[-1,0,0],[0,1,0]])
        self.socket=Receiver();self.publisher=Publisher();self.state=Publisher()
        self.requested_publisher=Publisher();self.requested_state=Publisher()
        self.snapshot_publisher=Publisher()
        self.feedback_at=self.supervisor_at=self.governor_at=self.now
        self.supervisor_mode='IDLE';self.supervisor_auto_replan=False;self.planning_handoff=False
        self.constraint_discards_input=False
        self.servo_ready=True;self.constrained=False
        self.tf=SimpleNamespace(lookup_transform=lambda *args:SimpleNamespace(
            header=SimpleNamespace(stamp=self.stamp()),transform=SimpleNamespace(
                translation=SimpleNamespace(x=.4,y=.1,z=.3),rotation=SimpleNamespace(x=0.,y=0.,z=0.,w=1.))))
    def stamp(self):return TimeMessage(sec=int(self.now),nanosec=round((self.now-int(self.now))*1e9))
    def get_clock(self):return SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=round(self.now*1e9),to_msg=self.stamp))
    def feed(self,seq,grip=1,z=0.,fresh=True,**flags):
        self.now=self.origin+seq*.01;self.supervisor_at=self.governor_at=self.now
        self.feedback_at=self.now if fresh else 0.
        p=packet(seq,self.now,grip,[0,0,z]);p['right'].update(flags);self.socket.queue.append(p)
        with patch('v3_moveit.quest_bridge.time.monotonic',return_value=self.now):self.receive()
        return (json.loads(self.state.messages[-1].data),json.loads(self.requested_state.messages[-1].data))


class BridgeTests(unittest.TestCase):
    def test_fault_keeps_publishing_requested_pose_without_publishing_control(self):
        b=Bridge();b.feed(1,grip=0);b.feed(2)
        b.constrained=True;b.feed(3,z=.02)
        self.assertAlmostEqual(b.publisher.messages[-1].pose.position.x,.405)
        self.assertAlmostEqual(b.requested_publisher.messages[-1].pose.position.x,.42)
        admitted=len(b.publisher.messages);requested=len(b.requested_publisher.messages)
        b.supervisor_mode='FAULT';control,display=b.feed(4,z=.04)
        self.assertFalse(control['held']);self.assertTrue(display['held'])
        self.assertEqual(len(b.publisher.messages),admitted)
        self.assertEqual(len(b.requested_publisher.messages),requested+1)
        self.assertAlmostEqual(b.requested_publisher.messages[-1].pose.position.x,.44)
        control,display=b.feed(5,z=.06,fresh=False)
        self.assertFalse(control['held']);self.assertTrue(display['held'])
        self.assertAlmostEqual(b.requested_publisher.messages[-1].pose.position.x,.46)
        b.supervisor_mode='IDLE';b.feed(6,z=.06)
        self.assertEqual(len(b.publisher.messages),admitted)
        b.feed(7,grip=0,z=.06);b.constrained=False;b.feed(8,z=.06)
        self.assertAlmostEqual(b.publisher.messages[-1].pose.position.x,.4)
        self.assertAlmostEqual(b.requested_publisher.messages[-1].pose.position.x,.4)

    def test_existing_grip_survives_planning_handoff_without_slipping_goal(self):
        b=Bridge();b.supervisor_auto_replan=True;b.planning_handoff=True
        b.feed(1,grip=0);b.feed(2);b.feed(3,z=.012)
        # 规划之前主动刹车，不是操作者松手。保持12mm原目标供OMPL规划。
        for seq,mode in enumerate(('BRAKING','PAUSING','PLANNING','EXECUTING','CANCELING','RESUMING'),4):
            b.supervisor_mode=mode;b.servo_ready=mode=='BRAKING';b.constrained=True
            control,_=b.feed(seq,z=.012)
            self.assertTrue(control['held'],mode)
            self.assertAlmostEqual(b.publisher.messages[-1].pose.position.x,.412,msg=mode)
        b.supervisor_mode='IDLE';b.servo_ready=True;b.constrained=False
        control,_=b.feed(10,z=.012)
        self.assertTrue(control['held'])

    def test_planning_cannot_acquire_a_new_grip_or_revive_a_released_grip(self):
        for mode in ('BRAKING','PAUSING','PLANNING','EXECUTING','CANCELING','RESUMING'):
            b=Bridge();b.supervisor_auto_replan=True;b.planning_handoff=True;b.feed(1,grip=0)
            b.supervisor_mode=mode
            control,_=b.feed(2)
            self.assertFalse(control['held'],mode)
            self.assertFalse(b.publisher.messages)
        b=Bridge();b.supervisor_auto_replan=True;b.planning_handoff=True;b.feed(1,grip=0);b.feed(2)
        b.supervisor_mode='EXECUTING';b.servo_ready=False
        control,_=b.feed(3,grip=0);self.assertFalse(control['held'])
        control,_=b.feed(4);self.assertFalse(control['held'])

    def test_planning_continuation_keeps_stop_tracking_and_feedback_checks(self):
        for flags in ({'thumbstick_click':True},{'tracked':False},{'fresh':False}):
            b=Bridge();b.supervisor_auto_replan=True;b.planning_handoff=True;b.feed(1,grip=0);b.feed(2)
            b.supervisor_mode='PLANNING';b.servo_ready=False
            control,_=b.feed(3,**flags)
            self.assertFalse(control['held'],flags)
        for auto,mode in ((False,'BRAKING'),(True,'FAULT'),(True,'BOOT')):
            b=Bridge();b.supervisor_auto_replan=auto;b.feed(1,grip=0);b.feed(2)
            b.supervisor_mode=mode
            control,_=b.feed(3);self.assertFalse(control['held'])
        b=Bridge();b.supervisor_auto_replan=True;b.planning_handoff=True;b.feed(1,grip=0);b.feed(2)
        b.supervisor_mode='PLANNING';b.servo_ready=False;b.now+=.081
        with patch('v3_moveit.quest_bridge.time.monotonic',return_value=b.now):b.receive()
        self.assertFalse(json.loads(b.state.messages[-1].data)['held'])

    def test_unplanned_braking_revokes_execution_and_handoff_constraints_bound_reference(self):
        b=Bridge();b.supervisor_auto_replan=True;b.feed(1,grip=0);b.feed(2)
        b.supervisor_mode='BRAKING';b.planning_handoff=False
        control,_=b.feed(3,z=.012)
        self.assertFalse(control['held'])
        b=Bridge();b.supervisor_auto_replan=True;b.feed(1,grip=0);b.feed(2)
        b.supervisor_mode='BRAKING';b.planning_handoff=True
        b.constrained=True;b.constraint_discards_input=True
        control,_=b.feed(3,z=.012)
        self.assertTrue(control['held'])
        self.assertEqual(control['reason'],'FOLLOWING_LIMITED')
        self.assertAlmostEqual(b.publisher.messages[-1].pose.position.x,.405)
        b.governor_at=b.now-.081
        self.assertFalse(b.control_input_gate(b.now)[0])

    def test_resume_service_waits_for_bridge_ready_receipt_before_idle(self):
        # 使用真实 bridge.receive、Supervisor.input/tick 交换消息，显式交换
        # 服务应答与 ready topic 的到达次序，不靠“通常先发就先到”。
        from supervisor_tests import supervisor_harness, pending_future, MONOTONIC
        from std_msgs.msg import String
        for ready_arrives_first in (False,True):
            b=Bridge();b.origin=MONOTONIC-.03
            b.supervisor_auto_replan=True;b.planning_handoff=True
            b.feed(1,grip=0);b.feed(2)
            b.supervisor_mode='RESUMING';b.servo_ready=ready_arrives_first
            b.servo_ready_at=b.now if ready_arrives_first else -float('inf')
            supervisor=supervisor_harness();supervisor.mode='RESUMING'
            supervisor.planning_handoff=True
            supervisor.service_future=pending_future()
            supervisor.service_future.set_result(SimpleNamespace(success=True))
            b.feed(3)
            with patch('v3_moveit.supervisor.time.monotonic',return_value=MONOTONIC):
                supervisor.input(b.state.messages[-1]);supervisor.tick()
            self.assertEqual(supervisor.mode,'RESUMING')
            self.assertTrue(supervisor.planning_handoff)
            self.assertTrue(b.targets.control.held)
            # ready 即使早到，也需一份服务完成后的新鲜 bridge 回执。
            b.now+=.001
            with patch('v3_moveit.quest_bridge.time.monotonic',return_value=b.now):
                b.governor(String(data=json.dumps(dict(ready=True,discard_input=False,
                    discard_input_due_to_constraint=False,emitted_monotonic=b.now))))
            b.feed(4)
            self.assertTrue(json.loads(b.state.messages[-1].data)['servo_ready'])
            with patch('v3_moveit.supervisor.time.monotonic',return_value=MONOTONIC+.01):
                supervisor.input(b.state.messages[-1]);supervisor.tick()
            self.assertEqual(supervisor.mode,'IDLE')
            self.assertFalse(supervisor.planning_handoff)
            with patch('v3_moveit.quest_bridge.time.monotonic',return_value=b.now):
                b.supervisor(supervisor.state.publish.call_args.args[0])
            control,_=b.feed(5)
            self.assertTrue(control['held'])
            self.assertEqual(control['reason'],'FOLLOWING')

    def test_stop_and_missing_input_hide_both_streams(self):
        for flag in ('thumbstick_click','tracked'):
            b=Bridge();b.feed(1,grip=0);b.feed(2)
            control,display=b.feed(3,**{flag:flag=='thumbstick_click'})
            self.assertFalse(control['held']);self.assertFalse(display['held'])
        b=Bridge();b.feed(1,grip=0);b.feed(2)
        b.now+=.2
        with patch('v3_moveit.quest_bridge.time.monotonic',return_value=b.now):b.receive()
        self.assertFalse(json.loads(b.state.messages[-1].data)['held'])
        self.assertFalse(json.loads(b.requested_state.messages[-1].data)['held'])


if __name__=='__main__':unittest.main()
