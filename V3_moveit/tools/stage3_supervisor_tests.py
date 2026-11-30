#!/usr/bin/env python3
"""Production Stage 3 callbacks with mocked transport; no graph/hardware."""
import copy
import json
from pathlib import Path
import sys
import unittest
from types import MethodType,SimpleNamespace
from unittest.mock import Mock,patch
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'src/v3_moveit'))
from supervisor_tests import supervisor_harness,pending_future,successful_response,MONOTONIC
from v3_moveit.planning_supervisor import PlanningSupervisor
from v3_moveit.planning_contract import PlanningContract
from v3_moveit.planning_validation import validate_trajectory
from std_msgs.msg import String
from std_srvs.srv import SetBool,Trigger
from trajectory_msgs.msg import JointTrajectoryPoint


def harness():
    old=supervisor_harness();node=object.__new__(PlanningSupervisor)
    node.__dict__.update({k:v for k,v in vars(old).items() if not isinstance(v,MethodType)})
    node.mode='FOLLOW';node.scene_version='environment-1'
    node.follow_speed=100;node.interface_enabled=True;node.contract=PlanningContract(True)
    node.contract.target=dict(valid=True,execution_valid=True,frame_id='base_link',session_id='session',
        grip_generation=1,mapping_generation=1,target_version=1,stable=True,stable_since=MONOTONIC-.3,
        received_monotonic=MONOTONIC,requested=dict(position_m=[.4,.1,.3],quaternion_xyzw=[0.,0.,0.,1.]))
    node.contract.scene=dict(planning_qualified=True,revision='scene-1',environment_signature=node.scene_version,
        fresh=True,observed_monotonic=MONOTONIC)
    node.contract.update_feedback([0.]*6,[0.]*6,42_000_000_000,MONOTONIC,42_000_000_000)
    node.contract.rest_since=MONOTONIC-.2
    node.pending_request=None;node.plan_snapshot=None;node.request_counter=0;node.planning_outcome='IDLE'
    node.last_rejection=[];node.execution_began=None;node.planning_status=Mock()
    node.plan.call_async.return_value=pending_future()
    node.stable_at=MONOTONIC-.3
    node.get_parameter=Mock(side_effect=lambda name:SimpleNamespace(value=dict(auto_replan=True,planning_time=.3,mode='fake')[name]))
    return node


def trajectory():
    response=successful_response();t=response.motion_plan_response.trajectory.joint_trajectory;t.points=[]
    for i in range(126):
        u=i/125.;p=.001*(10*u**3-15*u**4+6*u**5)
        v=.001*(30*u**2-60*u**3+30*u**4);a=.001*(60*u-180*u**2+120*u**3)
        point=JointTrajectoryPoint(positions=[p]*6,velocities=[v]*6,accelerations=[a]*6)
        ns=i*8_000_000;point.time_from_start.sec=ns//10**9;point.time_from_start.nanosec=ns%10**9
        t.points.append(point)
    return response


class Stage3(unittest.TestCase):
    def setUp(self):
        self.clock=patch('v3_moveit.supervisor.time.monotonic',return_value=MONOTONIC);self.clock.start()
    def tearDown(self):self.clock.stop()

    def prepared(self):
        n=harness();self.assertTrue(n.request_planning_stop());n.begin_plan()
        self.assertEqual(n.mode,'PAUSING');return n

    def test_raw_goal_and_measured_command_start_are_separate(self):
        n=self.prepared();self.assertEqual(n.plan_goal.pose.position.x,.4)
        self.assertEqual(n.goal.pose.position.x,0.)
        self.assertEqual(n.plan_snapshot['target'],n.contract.target['requested'])
        self.assertIn('command_start',n.plan_snapshot)
        n.send_plan();req=n.plan.call_async.call_args.args[0].motion_plan_request
        self.assertEqual(req.goal_constraints[0].position_constraints[0].constraint_region.primitive_poses[0].position.x,.4)
        self.assertEqual(list(req.start_state.joint_state.position),list(n.command_q))

    def test_mode_scene_and_raw_gates_block_admission(self):
        for mutate,reason in [
            (lambda n:setattr(n,'interface_enabled',False),'mode_disabled'),
            (lambda n:setattr(n,'held',False),'controller_input_invalid'),
            (lambda n:n.contract.target.update(stable=False),'target_stable'),
            (lambda n:n.contract.target.update(execution_valid=False),'target_valid'),
            (lambda n:n.contract.target.update(received_monotonic=MONOTONIC-.09),'input_fresh'),
            (lambda n:n.contract.scene.update(planning_qualified=False),'scene_qualified'),
            (lambda n:n.contract.scene.update(observed_monotonic=MONOTONIC-1),'scene_fresh'),
            (lambda n:n.contract.scene.update(environment_signature='old'),'scene_readback_not_synchronized'),
            (lambda n:setattr(n,'plan_future',pending_future()),'previous_request_pending')]:
            n=harness();mutate(n);self.assertFalse(n.request_planning_stop());self.assertIn(reason,n.last_rejection)
            n.pause.call_async.assert_not_called();n.execute.send_goal_async.assert_not_called()

    def test_moving_request_stops_before_snapshot(self):
        n=harness();n.contract.rest_since=None;n.v=np.ones(6)*.01
        self.assertTrue(n.request_planning_stop());self.assertEqual(n.mode,'BRAKING')
        self.assertIsNone(n.plan_snapshot)
        # begin_plan cannot bypass the measured rest predicate.
        n.begin_plan();self.assertIsNone(n.plan_snapshot);n.plan.call_async.assert_not_called()

    def test_raw_change_cancels_and_stale_response_cannot_execute(self):
        n=self.prepared();n.send_plan();future=n.plan_future
        changed=copy.deepcopy(n.contract.target);changed['target_version']=2
        n.raw_target(String(data=json.dumps(changed)))
        self.assertEqual(n.mode,'CANCELING');self.assertIn('target_version_changed',n.last_rejection)
        future.set_result(trajectory());n.execute.send_goal_async.assert_not_called()

    def test_all_identity_dimensions_reject_result(self):
        for key,value in [('session_id','new'),('grip_generation',2),('mapping_generation',2),('target_version',2)]:
            n=self.prepared();n.contract.target[key]=value
            self.assertIn(key+'_changed',n.result_rejections())

    def test_scene_revision_start_drift_cancel_and_deadline_reject(self):
        for mutate,reason in [
            (lambda n:n.contract.scene.update(revision='new'),'scene_changed'),
            (lambda n:setattr(n.contract,'q',np.ones(6)*.02),'start_state_changed'),
            (lambda n:n.contract.cancel('test'),'canceled'),
            (lambda n:n.plan_snapshot.update(created_monotonic=MONOTONIC-3.01),'result_expired')]:
            n=self.prepared();mutate(n);self.assertIn(reason,n.result_rejections())
            n.send_plan();n.plan.call_async.assert_not_called()

    def test_execution_motion_is_not_mistaken_for_start_drift(self):
        n=self.prepared();n.mode='EXECUTING';n.contract.q=np.ones(6)*.02;n.contract.rest_since=None
        self.assertEqual(n.result_rejections(executing=True),[])
        n.contract.target['received_monotonic']=MONOTONIC-.09;n.tick()
        self.assertIn('input_fresh',n.last_rejection);self.assertEqual(n.planning_outcome,'CANCELED')

    def test_valid_final_trajectory_executes_once(self):
        n=self.prepared();n.send_plan();future=n.plan_future
        self.assertEqual(validate_trajectory(trajectory().motion_plan_response.trajectory.joint_trajectory,np.zeros(6)),[])
        future.set_result(trajectory())
        self.assertEqual(n.mode,'EXECUTING');n.execute.send_goal_async.assert_called_once()
        n.planned(future,n.ticket);n.execute.send_goal_async.assert_called_once()

    def test_bad_grid_and_dynamics_never_dispatch(self):
        for change in (lambda t:t.points.pop(40),lambda t:setattr(t.points[40],'positions',[1.]*6),
                       lambda t:setattr(t.points[-1],'velocities',[.001]*6)):
            n=self.prepared();n.send_plan();response=trajectory();change(response.motion_plan_response.trajectory.joint_trajectory)
            n.plan_future.set_result(response);n.execute.send_goal_async.assert_not_called()

    def test_explicit_cancel_invalidates_pending_generation(self):
        n=self.prepared();before=n.contract.cancel_generation
        reply=n.cancel_request(Trigger.Request(),Trigger.Response())
        self.assertTrue(reply.success);self.assertGreater(n.contract.cancel_generation,before)
        self.assertIsNone(n.pending_request)

    def test_hardware_cannot_enable_stage3(self):
        n=harness();n.get_parameter=Mock(return_value=SimpleNamespace(value='hardware'))
        reply=n.enable(SetBool.Request(data=True),SetBool.Response());self.assertFalse(reply.success)

    def test_reference_changes_do_not_retarget_plan(self):
        n=self.prepared();msg=copy.deepcopy(n.goal);msg.pose.position.x=.9
        n.hand(msg);self.assertEqual(n.mode,'PAUSING');self.assertEqual(n.plan_goal.pose.position.x,.4)


if __name__=='__main__':unittest.main(verbosity=2)
