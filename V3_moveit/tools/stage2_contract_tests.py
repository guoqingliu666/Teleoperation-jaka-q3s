"""Planner-scene and preflight behavior using real ROS message types; no graph."""
import copy
import json
import sys
import unittest
from concurrent.futures import Future
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch
import numpy as np
from geometry_msgs.msg import Pose,Point,TransformStamped
from shape_msgs.msg import SolidPrimitive,Mesh,MeshTriangle
from moveit_msgs.msg import PlanningScene,CollisionObject,AttachedCollisionObject,AllowedCollisionEntry
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'src/v3_moveit'))
from v3_moveit.scene_audit import audit_scene
from v3_moveit.scene_loader import SceneLoader
from v3_moveit.planning_contract import PlanningContract
from v3_moveit.planning_readiness import PlanningReadiness


def world():
    scene=PlanningScene();scene.robot_model_name='test'
    obj=CollisionObject(id='table');obj.header.frame_id='world';obj.pose.orientation.w=1.
    obj.primitives=[SolidPrimitive(type=SolidPrimitive.BOX,dimensions=[1.,2.,.1])]
    p=Pose();p.orientation.w=1.;obj.primitive_poses=[p]
    scene.world.collision_objects=[obj]
    return scene


class SceneTests(unittest.TestCase):
    def setUp(self):
        self.expected=world();self.actual=copy.deepcopy(self.expected)
        self.model=dict(name='test',collision_counts={'link':1,'tcp':0},disabled_pairs=[],urdf_sha256='urdf')
        self.coverage={'table':dict(status='verified'),'second_arm':dict(status='missing')}

    def audit(self):return audit_scene(self.expected,self.actual,self.model,self.coverage,model_parameters_match=True)

    def test_consistency_is_not_completeness(self):
        report=self.audit();self.assertTrue(report['consistent']);self.assertFalse(report['planning_qualified'])
        self.assertEqual(report['completeness'],'incomplete')

    def test_same_id_geometry_position_or_owner_is_rejected(self):
        for changed in ('geometry','position','owner','missing','frame'):
            self.setUp();obj=self.actual.world.collision_objects[0]
            if changed=='geometry':obj.primitives[0].dimensions[0]=2.
            if changed=='position':obj.pose.position.x=.01
            if changed=='owner':
                self.actual.robot_state.attached_collision_objects=[AttachedCollisionObject(link_name='link',object=obj)]
                self.actual.world.collision_objects=[]
            if changed=='missing':self.actual.world.collision_objects=[]
            if changed=='frame':obj.header.frame_id='unknown'
            self.assertFalse(self.audit()['consistent'],changed)
            self.assertTrue(self.audit()['findings'])

    def test_equivalent_quaternion_and_compound_poses(self):
        self.actual.world.collision_objects[0].pose.orientation.w=-1.
        self.assertTrue(self.audit()['consistent'])
        a=self.audit()['revision'];self.actual.world.collision_objects[0].pose.orientation.w=1.
        self.assertEqual(a,self.audit()['revision'])
        obj=self.actual.world.collision_objects[0];obj.pose.position.x=.1;obj.primitive_poses[0].position.x=-.1
        self.assertTrue(self.audit()['consistent'])

    def test_expanded_mesh_geometry_not_filename(self):
        for scene in (self.expected,self.actual):
            obj=scene.world.collision_objects[0];obj.primitives=[];obj.primitive_poses=[]
            obj.meshes=[Mesh(vertices=[Point(x=0.,y=0.,z=0.),Point(x=1.,y=0.,z=0.),Point(x=0.,y=1.,z=0.)],
                triangles=[MeshTriangle(vertex_indices=[0,1,2])])]
            pose=Pose();pose.orientation.w=1.;obj.mesh_poses=[pose]
        self.assertTrue(self.audit()['consistent'])
        self.actual.world.collision_objects[0].meshes[0].vertices[1].x=1.01
        self.assertFalse(self.audit()['consistent'])

    def test_fixed_transform_converts_to_same_frame(self):
        obj=self.actual.world.collision_objects[0];obj.header.frame_id='offset';obj.pose.position.x=-.1
        transform=TransformStamped();transform.header.frame_id='offset';transform.child_frame_id='world'
        transform.transform.translation.x=.1;transform.transform.rotation.w=1.
        self.actual.fixed_frame_transforms=[transform]
        self.assertTrue(self.audit()['consistent'])
        self.actual.fixed_frame_transforms=[];self.assertFalse(self.audit()['consistent'])

    def test_attachment_relationship_and_touch_links(self):
        for scene in (self.expected,self.actual):
            obj=scene.world.collision_objects.pop();obj.header.frame_id='link'
            scene.robot_state.attached_collision_objects=[AttachedCollisionObject(link_name='link',object=obj,touch_links=['link'])]
        self.assertTrue(self.audit()['consistent'])
        self.actual.robot_state.attached_collision_objects[0].touch_links=['tcp']
        self.assertFalse(self.audit()['consistent'])

    def test_acm_bypass_fails_and_revision_ignores_joint_heartbeat(self):
        revision=self.audit()['revision']
        self.actual.robot_state.joint_state.position=[1.]
        self.actual.robot_state.joint_state.header.stamp.sec=2
        self.assertEqual(revision,self.audit()['revision'])
        acm=self.actual.allowed_collision_matrix;acm.entry_names=['table','link']
        acm.entry_values=[AllowedCollisionEntry(enabled=[True,True]),AllowedCollisionEntry(enabled=[True,True])]
        self.assertFalse(self.audit()['consistent'])
        self.assertNotEqual(revision,self.audit()['revision'])

    def test_loader_failure_and_timeout_revoke_readiness(self):
        class Publisher:
            def publish(self,msg):self.message=json.loads(msg.data)
        for timeout in (False,True):
            future=Future()
            if not timeout:future.set_exception(RuntimeError('readback failed'))
            node=SimpleNamespace(pending=future,requested_at=1.,observed_at=1.,model_pending=None,
                model_request_at=1.,parameters=SimpleNamespace(service_is_ready=lambda:False),
                apply=SimpleNamespace(service_is_ready=lambda:False),applied=True,confirmed=True,
                report=None,coverage={},ready=Publisher(),audit=Publisher(),scene_id='s5_only',objects=[])
            with patch('v3_moveit.scene_loader.time.monotonic',return_value=2.):SceneLoader.tick(node)
            self.assertFalse(node.ready.message['ready'])
            self.assertFalse(node.audit.message['planning_qualified'])


class PlanningTests(unittest.TestCase):
    def setUp(self):
        self.c=PlanningContract(enabled=True);self.now=1.1
        self.c.update_target(dict(valid=True,execution_valid=True,frame_id='base_link',received_monotonic=self.now,
            stable=True,session_id='s',grip_generation=1,mapping_generation=1,target_version=2,
            requested=dict(position_m=[.4,.1,.3],quaternion_xyzw=[0.,0.,0.,1.])))
        self.c.scene=dict(planning_qualified=True,fresh=True,observed_monotonic=self.now,revision='scene1')
        self.c.supervisor_mode='FOLLOW';self.c.supervisor_at=self.now
        for tick in range(11):
            stamp=round((1+tick*.01)*1e9);self.c.update_feedback([0.]*6,[0.]*6,stamp,1+tick*.01,stamp)

    def preview(self):return self.c.preview(self.now,round(self.now*1e9))

    def test_default_disabled_and_ready_stub_has_no_motion(self):
        self.assertFalse(PlanningContract().enabled)
        result=self.preview();self.assertEqual(result['status'],'PREVIEW');self.assertIsNotNone(result['snapshot'])
        response=SimpleNamespace(success=True,message='')
        node=SimpleNamespace(contract=self.c,get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=1100000000)))
        with patch('v3_moveit.planning_readiness.time.monotonic',return_value=self.now):
            PlanningReadiness.preview(node,None,response)
        self.assertFalse(response.success)
        self.assertEqual(json.loads(response.message)['status'],'PREVIEW')

    def test_input_freshness_target_stability_and_actual_rest_independent(self):
        self.c.target['stable']=False
        self.assertEqual(self.preview()['readiness']['missing'],['target_stable'])
        self.c.target['stable']=True;self.c.target['received_monotonic']-=.1
        self.assertIn('input_fresh',self.preview()['readiness']['missing'])
        self.c.target['received_monotonic']=self.now
        self.c.update_feedback([0.]*6,[.1]*6,1101000000,1.101,1101000000);self.now=1.101
        self.assertIn('robot_stopped',self.preview()['readiness']['missing'])
        self.assertTrue(self.preview()['readiness']['gates']['target_stable'])

    def test_zero_reported_velocity_cannot_hide_drift_or_gap(self):
        self.c.update_feedback([.001]*6,[0.]*6,1101000000,1.101,1101000000);self.now=1.101
        self.assertIn('robot_stopped',self.preview()['readiness']['missing'])
        self.now+=.1
        self.assertIn('feedback_valid',self.preview()['readiness']['missing'])

    def test_old_snapshot_rejected_on_content_scene_cancel_or_start_change(self):
        snapshot=self.preview()['snapshot']
        self.assertFalse(self.c.result_rejection_reasons(snapshot,self.now,1100000000))
        self.c.target['received_monotonic']+=.001;self.now+=.001
        self.assertFalse(self.c.result_rejection_reasons(snapshot,self.now,1101000000))
        self.c.target['target_version']+=1
        self.assertIn('target_version_changed',self.c.result_rejection_reasons(snapshot,self.now,1101000000))
        self.c.scene['revision']='scene2';self.c.q=np.ones(6)*.02;self.c.cancel('test')
        reasons=self.c.result_rejection_reasons(snapshot,self.now,1101000000)
        self.assertIn('canceled',reasons);self.assertIn('scene_changed',reasons);self.assertIn('start_state_changed',reasons)

    def test_scene_incomplete_or_stale_never_produces_snapshot(self):
        self.c.scene['planning_qualified']=False
        self.assertIsNone(self.preview()['snapshot'])
        self.c.scene['planning_qualified']=True;self.c.scene['observed_monotonic']-=1.
        self.assertIsNone(self.preview()['snapshot'])

    def test_malformed_or_identity_free_target_is_not_ready(self):
        self.c.target.pop('session_id')
        self.assertEqual(self.preview()['status'],'NOT_READY')
        self.c.update_target([])
        self.assertEqual(self.preview()['status'],'NOT_READY')


if __name__=='__main__':unittest.main()
