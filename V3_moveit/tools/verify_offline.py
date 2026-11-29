"""跨平台离线验证。不会导入 JAKA DLL/SO、ROS 驱动或连接硬件。"""
import ast
import copy
import hashlib
import json
import math
from pathlib import Path
import sys
import unittest
import xml.etree.ElementTree as ET
import numpy as np
from scipy.linalg import expm
from scipy.spatial.transform import Rotation
import yaml

ROOT=Path(__file__).resolve().parents[1]
PKG=ROOT/'src/v3_moveit'
sys.path.insert(0,str(PKG))
from v3_moveit.input import Clutch, TargetStreams
from v3_moveit.coordinator import Epoch


def source_digest():
    digest=hashlib.sha256()
    files=list(PKG.rglob('*'))+list((ROOT/'vendor/jaka').rglob('*'))+list((ROOT/'quest').glob('*'))
    for path in sorted(files):
        if path.is_file() and '__pycache__' not in path.parts:
            digest.update(path.relative_to(ROOT).as_posix().encode())
            if path == PKG/'config/payload.json':
                # Load calibration is operating data. It is checked against fresh
                # cabinet reads and bound separately to physical acceptance.
                # TCP geometry still invalidates the model/software evidence.
                from v3_moveit.tool_config import tool_values
                tool,tcp=tool_values(json.loads(path.read_text()))
                digest.update(json.dumps(dict(tool_id=tool,tcp_mm_rad=tcp),sort_keys=True).encode())
            else:digest.update(path.read_bytes())
    return digest.hexdigest()


def calibration_digest(root=ROOT):
    from v3_moveit.tool_config import tool_values
    payload=json.loads((root/'src/v3_moveit/config/payload.json').read_text())
    tool,tcp=tool_values(payload)
    mass=payload['payload_kg'];cog=payload['cog_mm']
    if type(mass) not in (int,float) or not math.isfinite(mass) or not 0<=mass<=5 or not isinstance(cog,list) or len(cog)!=3 or any(type(v) not in (int,float) or not math.isfinite(v) for v in cog):
        raise ValueError('负载或质心配置无效，请重新读取 JAKA 校准数据')
    data=dict(tool_id=tool,tcp_mm_rad=tcp,payload_kg=mass,cog_mm=cog)
    return hashlib.sha256(json.dumps(data,sort_keys=True).encode()).hexdigest()


def packet(seq,stamp,grip=0,position=(0,0,0),rotation=(0,0,0,1)):
    return dict(sequence=seq,unity_time_s=stamp,right=dict(connected=True,tracked=True,pose_valid=True,
        position_m=list(position),rotation_xyzw=list(rotation),grip=grip,thumbstick_click=False))


def origin(e):
    t=np.eye(4)
    if e is not None:
        t[:3,3]=np.fromstring(e.get('xyz','0 0 0'),sep=' ')
        t[:3,:3]=Rotation.from_euler('xyz',np.fromstring(e.get('rpy','0 0 0'),sep=' ')).as_matrix()
    return t


def fk(robot,q):
    transforms={'world':np.eye(4)}
    joints=list(robot.findall('joint'))
    while joints:
        before=len(joints)
        for joint in joints[:]:
            parent=joint.find('parent').get('link')
            if parent not in transforms:continue
            t=transforms[parent]@origin(joint.find('origin'))
            if joint.get('type')=='revolute':
                axis=np.fromstring(joint.find('axis').get('xyz'),sep=' ')
                turn=np.eye(4);turn[:3,:3]=Rotation.from_rotvec(axis*q[int(joint.get('name').split('_')[-1])-1]).as_matrix()
                t=t@turn
            transforms[joint.find('child').get('link')]=t;joints.remove(joint)
        if len(joints)==before:raise ValueError('disconnected model')
    return np.linalg.inv(transforms['base_link'])@transforms['tcp']


class InputTests(unittest.TestCase):
    def setUp(self):self.c=Clutch([[0,0,1],[-1,0,0],[0,1,0]])
    def feed(self,p,now=None):return self.c.consume(p,('127.0.0.1',1),p['unity_time_s'] if now is None else now,[.4,.1,.3],np.eye(3))
    def arm(self):self.feed(packet(1,1.,0));self.feed(packet(2,1.01,1))
    def test_start_requires_release(self):self.assertIsNone(self.feed(packet(1,1,1)));self.assertFalse(self.c.held)
    def test_boot_grip_cannot_create_a_future_goal(self):
        def feed(seq,grip,ready):
            return self.c.consume(packet(seq,1+seq*.01,grip),('127.0.0.1',1),1+seq*.01,[.4,.1,.3],np.eye(3),ready=ready)
        self.assertIsNone(feed(1,0,False));self.assertIsNone(feed(2,1,False))
        self.assertIsNone(feed(3,1,True));self.assertFalse(self.c.held)
        self.assertIsNone(feed(4,0,True));self.assertIsNotNone(feed(5,1,True))
    def test_execution_constraints_cannot_write_raw_anchor(self):
        self.arm()
        anchor=tuple(x.copy() for x in self.c.anchor)
        for i in range(3,23):
            t=self.c.consume(packet(i,1+i*.01,1,[0,0,(i-2)*.01]),('127.0.0.1',1),1+i*.01,
                [.4,.1,.3],np.eye(3),constrained=True)
            np.testing.assert_allclose(t.position,[.4+(i-2)*.01,.1,.3])
            for actual,expected in zip(self.c.anchor,anchor):np.testing.assert_array_equal(actual,expected)
        t=self.c.consume(packet(23,1.23,1,[0,0,.2]),('127.0.0.1',1),1.23,[.4,.1,.3],np.eye(3))
        np.testing.assert_allclose(t.position,[.6,.1,.3])
        t=self.c.consume(packet(24,1.24,1,[0,0,.19]),('127.0.0.1',1),1.24,[.4,.1,.3],np.eye(3))
        self.assertAlmostEqual(t.position[0],.59)
    def test_constrained_rotation_preserves_full_request(self):
        self.arm();rotation=Rotation.from_euler('x',5,degrees=True).as_quat()
        for i,constrained in ((3,True),(4,False)):
            t=self.c.consume(packet(i,1+i*.01,1,rotation=rotation),('127.0.0.1',1),1+i*.01,
                [.4,.1,.3],np.eye(3),constrained=constrained)
            self.assertAlmostEqual(Rotation.from_matrix(t.rotation).magnitude(),math.radians(5),places=8)
    def test_mapping_and_anchor(self):
        self.arm();t=self.feed(packet(3,1.02,1,[0,0,.02]));np.testing.assert_allclose(t.position,[.42,.1,.3]);np.testing.assert_allclose(t.rotation,np.eye(3))
    def test_release_reanchor(self):
        self.arm();self.feed(packet(3,1.02,0,[.02,0,0]));t=self.feed(packet(4,1.03,1,[.02,0,0]));np.testing.assert_allclose(t.position,[.4,.1,.3])
    def test_tracking_loss(self):
        self.arm();p=packet(3,1.02,1);p['right']['tracked']=False;self.assertIsNone(self.feed(p));self.assertFalse(self.c.held)
        self.assertIsNone(self.feed(packet(4,1.03,1)))
    def test_timeout_requires_release(self):self.arm();self.c.expire(1.2);self.assertIsNone(self.feed(packet(3,1.21,1)))
    def test_replay_rejected(self):
        self.arm()
        with self.assertRaises(ValueError):self.feed(packet(2,1.02,1))
        self.assertFalse(self.c.held)
    def test_delay_not_freshened(self):
        self.arm()
        with self.assertRaises(ValueError):self.feed(packet(3,1.02,1),now=1.2)
    def test_quaternion_and_nonfinite(self):
        self.arm()
        with self.assertRaises(ValueError):self.feed(packet(3,1.02,1,rotation=[0,0,0,0]))
        with self.assertRaises(ValueError):self.feed(packet(4,1.03,1,position=[float('nan'),0,0]))
    def test_jump_drops_clutch(self):self.arm();self.assertIsNone(self.feed(packet(3,1.02,1,[.2,0,0])));self.assertFalse(self.c.held)
    def test_software_stop(self):
        self.arm();p=packet(3,1.02,1);p['right']['thumbstick_click']=True;self.feed(p)
        self.assertFalse(self.c.held);self.assertTrue(self.c.stopped)
    def test_reflection_rotation_is_proper(self):
        self.arm();t=self.feed(packet(3,1.02,1,rotation=Rotation.from_rotvec([.1,.2,0]).as_quat()))
        self.assertAlmostEqual(np.linalg.det(t.rotation),1.);self.assertAlmostEqual(Rotation.from_matrix(t.rotation).magnitude(),math.sqrt(.05))


class RelayInputTests(unittest.TestCase):
    """真实 Clutch 的连接换代边界；不启动网络、ROS 或 SDK。"""
    def setUp(self):
        self.c=Clutch(np.eye(3))
        self.source=('127.0.0.1',41000)

    def feed(self,seq,stamp,received,grip,session=1000,source=None,now=None,position=(0,0,0),**flags):
        data=packet(seq,stamp,grip,position);data['right'].update(flags)
        if session is not None:
            data['_quest_relay']=dict(session=session,received_monotonic=received)
        return self.c.consume(data,self.source if source is None else source,
                              received if now is None else now,[.4,.1,.3],np.eye(3))

    def arm(self):
        self.feed(100,8.,10.,0)
        self.assertIsNotNone(self.feed(101,8.01,10.01,1))

    def test_refresh_resets_clock_and_anchor_only_after_new_release(self):
        self.arm()
        self.assertIsNone(self.feed(0,.1,11.,1,session=2000,position=(1,2,3)))
        self.assertEqual(self.c.reason,'WAIT_RELEASE');self.assertIsNone(self.c.anchor)
        self.assertFalse(self.c.released)
        self.feed(1,.11,11.01,0,session=2000,position=(1,2,3))
        target=self.feed(2,.12,11.02,1,session=2000,position=(1,2,3))
        np.testing.assert_allclose(target.position,[.4,.1,.3])

    def test_relay_restart_can_change_source_but_same_connection_cannot(self):
        self.arm();new_source=('127.0.0.1',42000)
        with self.assertRaisesRegex(ValueError,'source changed'):
            self.feed(102,8.02,10.02,0,source=new_source)
        self.assertIsNone(self.feed(0,.1,11.,1,session=2000,source=new_source))
        self.feed(1,.11,11.01,0,session=2000,source=new_source)
        self.assertIsNotNone(self.feed(2,.12,11.02,1,session=2000,source=new_source))
        with self.assertRaisesRegex(ValueError,'retired relay session'):
            self.feed(103,8.03,11.03,0)
        self.assertEqual(self.c.relay_session,2000)
        self.assertFalse(self.c.held);self.assertFalse(self.c.released)

    def test_queue_age_future_time_and_missing_metadata_cannot_reset_connection(self):
        self.arm()
        for received,now in [(11.,11.081),(11.01,11.)]:
            with self.subTest(received=received),self.assertRaisesRegex(ValueError,'stale or from future'):
                self.feed(0,.1,received,0,session=2000,now=now)
            self.assertEqual(self.c.relay_session,1000)
        with self.assertRaisesRegex(ValueError,'missing current relay session'):
            self.feed(102,8.02,11.02,0,session=None)
        self.assertFalse(self.c.released)

    def test_remote_metadata_cannot_replace_legacy_or_relay_source(self):
        remote=('192.0.2.10',41000)
        for legacy in (True,False):
            with self.subTest(legacy=legacy):
                self.setUp()
                if legacy:
                    self.feed(10,1.,10.,0,session=None,source=remote)
                    self.feed(11,1.01,10.01,1,session=None,source=remote)
                else:self.arm()
                before=(self.c.relay_session,self.c.source,self.c.sequence,self.c.source_time)
                with self.assertRaisesRegex(ValueError,'loopback source'):
                    self.feed(0,.1,11.,0,session=2000,source=remote)
                self.assertEqual((self.c.relay_session,self.c.source,self.c.sequence,self.c.source_time),before)
                self.assertFalse(self.c.held);self.assertFalse(self.c.released)

    def test_same_session_replay_cannot_authorize_a_new_grip(self):
        self.arm()
        with self.assertRaisesRegex(ValueError,'reordered/replayed'):
            self.feed(101,8.01,10.02,0)
        self.assertIsNone(self.feed(102,8.02,10.03,1))
        self.feed(103,8.03,10.04,0)
        self.assertIsNotNone(self.feed(104,8.04,10.05,1))

    def test_software_stop_survives_refresh_until_valid_release(self):
        self.arm();self.feed(102,8.02,10.02,1,thumbstick_click=True)
        self.assertTrue(self.c.stopped)
        self.assertIsNone(self.feed(0,.1,11.,1,session=2000))
        self.assertTrue(self.c.stopped)
        self.feed(1,.11,11.01,0,session=2000)
        self.assertFalse(self.c.stopped)
        self.assertIsNotNone(self.feed(2,.12,11.02,1,session=2000))

    def test_original_relay_timestamp_is_preserved_in_target_and_expiry(self):
        self.feed(100,8.,10.,0,now=10.01)
        target=self.feed(101,8.01,10.01,1,now=10.03)
        self.assertEqual(target.received,10.01)
        self.assertEqual(self.c.received,10.01)
        self.c.expire(10.10)
        self.assertFalse(self.c.held)

    def test_invalid_generation_is_rejected_without_changing_connection(self):
        self.arm()
        for session in (True,0,-1,1000.1,'2000'):
            with self.subTest(session=session),self.assertRaisesRegex(ValueError,'invalid relay session'):
                self.feed(0,.1,11.,0,session=session)
            self.assertEqual(self.c.relay_session,1000)


class TargetStreamTests(unittest.TestCase):
    def setUp(self):
        self.streams=TargetStreams([[0,0,1],[-1,0,0],[0,1,0]])
        self.reference=([.4,.1,.3],np.eye(3))
        self.feed(1,grip=0)
        self.feed(2)

    def feed(self,seq,position=(0,0,0),grip=1,ready=True,constrained=False,reference=True,**changes):
        p=packet(seq,1+seq*.01,grip,position)
        p['right'].update(changes)
        return self.streams.consume(p,('127.0.0.1',1),1+seq*.01,
            self.reference if reference else None,ready=ready,constrained=constrained)

    def test_reference_is_bounded_then_recovers_latest_request(self):
        for i in range(3,23):
            control,requested=self.feed(i,(0,0,(i-2)*.01),constrained=True)
            self.assertLessEqual(np.linalg.norm(control.position-self.reference[0]),.00500001)
            np.testing.assert_allclose(requested.position,[.4+(i-2)*.01,.1,.3])
        control,requested=self.feed(23,(0,0,.2))
        np.testing.assert_allclose(control.position,[.6,.1,.3])
        np.testing.assert_allclose(requested.position,[.6,.1,.3])
        control,requested=self.feed(24,(0,0,.19))
        self.assertAlmostEqual(control.position[0],.59)
        np.testing.assert_allclose(requested.position,[.59,.1,.3])

    def test_robot_fault_or_missing_feedback_does_not_freeze_the_display(self):
        self.feed(3,(0,0,.02))
        for seq,reference in ((4,True),(5,False)):
            control,requested=self.feed(seq,(0,0,(seq-2)*.02),ready=False,reference=reference)
            self.assertIsNone(control)
            np.testing.assert_allclose(requested.position,[.4+(seq-2)*.02,.1,.3])
        control,requested=self.feed(6,(0,0,.07),ready=True)
        self.assertIsNone(control)  # Display never arms the robot on recovery.
        self.assertIsNotNone(requested)
        self.feed(7,(0,0,.07),grip=0)
        control,requested=self.feed(8,(0,0,.07))
        np.testing.assert_allclose(control.position,self.reference[0])
        np.testing.assert_allclose(requested.position,self.reference[0])

    def test_new_grip_requires_fresh_robot_reference(self):
        self.feed(3,grip=0,reference=False)
        self.assertEqual(self.feed(4,reference=False),(None,None))
        self.assertEqual(self.feed(5),(None,None))
        self.feed(6,grip=0)
        self.assertIsNotNone(self.feed(7)[1])

    def test_bad_tracking_stop_release_and_timeout_clear_both_streams(self):
        for changes in (dict(tracked=False),dict(thumbstick_click=True),dict(grip=0)):
            with self.subTest(changes=changes):
                self.setUp()
                self.assertEqual(self.feed(3,**changes),(None,None))
                self.assertFalse(self.streams.control.held)
                self.assertFalse(self.streams.requested.held)
        self.setUp();self.streams.expire(1.2)
        self.assertFalse(self.streams.requested.held)
        self.assertIsNone(self.streams.requested.target)


class EpochTests(unittest.TestCase):
    def test_stale_plan_rejected(self):
        e=Epoch();ticket=e.ticket([0]*6);self.assertTrue(e.accepts(ticket,[0]*6,True));e.invalidate();self.assertFalse(e.accepts(ticket,[0]*6,True))
    def test_scene_and_start_state(self):
        e=Epoch();ticket=e.ticket([0]*6);self.assertFalse(e.accepts(ticket,[.02]*6,True));self.assertFalse(e.accepts(ticket,[0]*6,False))
        e.scene_changed();self.assertFalse(e.accepts(ticket,[0]*6,True))


class LaunchPolicyTests(unittest.TestCase):
    def test_follow_speed_endpoints_match_the_existing_profile_and_s5_rating(self):
        from v3_moveit.follow_speed import joint_speed_limits, validate_follow_speed, MIN_TCP_MM_S, MAX_TCP_MM_S
        servo=yaml.safe_load((PKG/'config/servo.yaml').read_text())
        self.assertEqual(servo['scale']['linear']*1000,MIN_TCP_MM_S)
        limits=yaml.safe_load((PKG/'config/joint_limits.yaml').read_text())['joint_limits']
        for axis in limits.values():
            np.testing.assert_allclose(joint_speed_limits(MIN_TCP_MM_S),
                [axis['max_velocity'],axis['max_acceleration'],axis['max_jerk']],atol=1e-10,rtol=0)
        self.assertEqual(MAX_TCP_MM_S,3000)
        np.testing.assert_allclose(np.degrees(joint_speed_limits(MAX_TCP_MM_S)),[180.,180.,720.])
        np.testing.assert_allclose(np.degrees(joint_speed_limits(1550)),[95.,110.,440.])
        for bad in (99,3001,None,True,1550.5,'3000',float('nan')):
            with self.subTest(value=bad),self.assertRaises(ValueError):validate_follow_speed(bad)

    def test_authorized_tracking_profile_and_fake_override_separation(self):
        from v3_moveit.launch_policy import tracking_config
        cfg=yaml.safe_load((PKG/'config/runtime.yaml').read_text())
        self.assertTrue(tracking_config(cfg,'hardware'))
        self.assertTrue(tracking_config(cfg,'fake'))
        self.assertFalse(tracking_config({'velocity_tracking':False},'hardware'))
        self.assertTrue(tracking_config({'velocity_tracking':False},'fake',True))
        with self.assertRaises(ValueError):tracking_config(cfg,'hardware',True)
        for value in ('true',1,None):
            with self.assertRaises(ValueError):tracking_config({'velocity_tracking':value},'hardware')


    def test_fake_threshold_does_not_change_hardware_default_or_scene(self):
        from v3_moveit.launch_policy import servo_config
        config=yaml.safe_load((PKG/'config/servo.yaml').read_text())
        before=copy.deepcopy(config)
        self.assertEqual(servo_config(config,'hardware'),before)
        tuned=servo_config(config,'fake','0.02')
        self.assertEqual(tuned['self_collision_proximity_threshold'],.02)
        self.assertEqual(tuned['scene_collision_proximity_threshold'],before['scene_collision_proximity_threshold'])
        self.assertEqual(config,before)
        for bad in ('0','-1','nan','inf','invalid'):
            with self.subTest(bad=bad),self.assertRaises(ValueError):servo_config(config,'fake',bad)
        for value in ('0.03','0.02','nan'):
            with self.subTest(hardware=value),self.assertRaises(ValueError):servo_config(config,'hardware',value)
        with self.assertRaises(ValueError):servo_config(dict(config,check_collisions=False),'fake','.02')


class ModelTests(unittest.TestCase):
    def test_exact_fk(self):
        robot=ET.parse(PKG/'description/s5.urdf').getroot()
        evidence=json.loads((ROOT/'reference/official_fk_evidence.json').read_text())['model']
        meta=json.loads((PKG/'config/model_metadata.json').read_text())
        screws=np.array(evidence['space_screws_v_w']);q0=np.array(evidence['q_reference_rad']);home=np.array(meta['tcp_home'])
        rng=np.random.default_rng(20261112);worst_p=0.;worst_r=0.
        for q in [q0]+list(rng.uniform(meta['joint_lower'],meta['joint_upper'],size=(64,6))):
            expected=np.eye(4)
            for i in range(6):
                x,y,z=screws[3:,i];a=np.zeros((4,4));a[:3,:3]=[[0,-z,y],[z,0,-x],[-y,x,0]];a[:3,3]=screws[:3,i]
                expected=expected@expm(a*(q[i]-q0[i]))
            expected=expected@home;actual=fk(robot,q)
            worst_p=max(worst_p,float(np.linalg.norm(expected[:3,3]-actual[:3,3])))
            worst_r=max(worst_r,float(Rotation.from_matrix(expected[:3,:3]@actual[:3,:3].T).magnitude()))
        self.assertLess(worst_p,1e-8);self.assertLess(worst_r,1e-8)
        print(f'FK: 65 configurations, max position error {worst_p:.3g} m, rotation {worst_r:.3g} rad')
    def test_assets_and_scenes(self):
        robot=ET.parse(PKG/'description/s5.urdf').getroot()
        self.assertEqual(len(robot.findall("joint[@type='revolute']")),6)
        self.assertGreaterEqual(len(robot.findall('.//collision')),20)
        for mesh in robot.findall('.//mesh'):
            self.assertTrue((PKG/mesh.get('filename').replace('package://v3_moveit/','')).is_file())
        scenes=json.loads((PKG/'config/scenes.json').read_text());self.assertEqual(len(scenes['s5_only']),1);self.assertGreater(len(scenes['workcell']),100)
        srdf=ET.parse(PKG/'description/s5.srdf').getroot();self.assertEqual(len(srdf.findall('disable_collisions')),7)
    def test_hand_visuals_are_not_collision_envelopes(self):
        robot=ET.parse(PKG/'description/s5.urdf').getroot()
        link=robot.find("link[@name='Link_06']")
        visuals={x.get('name') for x in link.findall('visual')}
        collisions={x.get('name') for x in link.findall('collision')}
        for n in range(1,6):
            self.assertIn(f'DH_finger{n}_sweep',collisions)
            self.assertNotIn(f'DH_finger{n}_sweep',visuals)
        self.assertEqual(len([x for x in visuals if x.startswith('DH_static_')]),16)
    def test_configs_and_python_syntax(self):
        for path in list(PKG.rglob('*.py'))+list((ROOT/'quest').glob('*.py')):ast.parse(path.read_text('utf8'),filename=str(path))
        for path in (PKG/'config').glob('*.yaml'):yaml.safe_load(path.read_text('utf8'))
        servo=yaml.safe_load((PKG/'config/servo.yaml').read_text())
        self.assertTrue(servo['check_collisions']);self.assertFalse(servo['use_smoothing'])
        self.assertEqual(servo['publish_period'],.008)
    def test_hand_mount_matches_native_1116_assembly(self):
        from update_hand_mount_20261116 import derive, CONFIG, REF, affected
        expected, evidence = derive()
        self.assertEqual((PKG/'description/s5.urdf').read_bytes(), expected)
        recorded = json.loads(CONFIG.read_text())
        # Moving a verified distribution changes its read path, not the CAD
        # identity. All source hashes, geometry and other provenance still match.
        self.assertEqual({k:v for k,v in recorded.items() if k != 'source_file'},
                         {k:v for k,v in evidence.items() if k != 'source_file'})
        before = ET.parse(REF/'before_s5.urdf').getroot()
        after = ET.fromstring(expected)
        # Outside the hand origins every joint, TCP, rigid attachment, mesh,
        # and envelope dimension must remain identical to the audited model.
        for robot in (before, after):
            for element in robot.find("link[@name='Link_06']"):
                if affected(element):
                    element.find('origin').attrib.clear()
        self.assertEqual(ET.tostring(before), ET.tostring(after))
        self.assertAlmostEqual(evidence['rotation_change_deg'], 90., places=8)
        self.assertEqual(evidence['unchanged_components'], 8)
        self.assertEqual(len(evidence['changed_components']),58)

    def test_old_files_unchanged(self):
        manifest=json.loads((ROOT/'reference/source_manifest.json').read_text('utf8'))
        checked=0
        for name,digest in manifest.items():
            path=Path(name)
            if not path.is_file():continue # Linux 不依赖旧的 Windows 路径。
            self.assertEqual(hashlib.sha256(path.read_bytes()).hexdigest(),digest,name);checked+=1
        print(f'Read-only source identities checked: {checked}')


if __name__=='__main__':
    result=unittest.TextTestRunner(verbosity=2).run(unittest.defaultTestLoader.loadTestsFromModule(sys.modules[__name__]))
    out=ROOT/'artifacts';out.mkdir(exist_ok=True)
    report=dict(passed=result.wasSuccessful(),tests=result.testsRun,failures=len(result.failures),errors=len(result.errors),
        package_sha256=source_digest(),robot_connections=0,robot_commands=0,ros_built=False,
        note='Pure logic/model checks; no ROS compilation or physical acceptance implied')
    (out/'offline_verification.json').write_text(json.dumps(report,indent=2),encoding='utf8')
    sys.exit(0 if result.wasSuccessful() else 1)
