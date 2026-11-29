"""Raw mapping/lifecycle/stability regressions; no ROS graph or hardware."""
import math
import sys
import unittest
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'src/v3_moveit'))
from v3_moveit.input import TargetStreams
from verify_offline import packet


class Targets(unittest.TestCase):
    def setUp(self):
        self.streams=TargetStreams(np.eye(3));self.seq=0;self.now=1.
        self.feed(grip=0);self.feed()

    def feed(self,p=(0,0,0),angle=0.,grip=1.,constrained=False,**flags):
        self.seq+=1;self.now+=.01
        q=Rotation.from_euler('z',angle).as_quat()
        data=packet(self.seq,self.now,grip,list(p),q.tolist());data['right'].update(flags)
        return self.streams.consume(data,('127.0.0.1',1),self.now,([.4,.1,.3],np.eye(3)),
                                    ready=True,constrained=constrained)

    def test_position_and_orientation_recover_latest_only(self):
        anchor=tuple(x.copy() for x in self.streams.requested.anchor)
        generation=self.streams.snapshot(self.now)['mapping_generation']
        for i in range(1,21):
            control,requested=self.feed((i*.01,0,0),angle=i*.01,constrained=True)
            self.assertLessEqual(np.linalg.norm(control.position-[.4,.1,.3]),.005000001)
            self.assertLessEqual(Rotation.from_matrix(control.rotation).magnitude(),math.radians(1)+1e-9)
            self.assertAlmostEqual(requested.position[0],.4+i*.01)
            self.assertAlmostEqual(Rotation.from_matrix(requested.rotation).magnitude(),i*.01)
        control,requested=self.feed((.19,0,0),angle=.18)
        np.testing.assert_allclose(control.position,requested.position)
        np.testing.assert_allclose(control.rotation,requested.rotation)
        self.assertAlmostEqual(control.position[0],.59)
        for actual,expected in zip(self.streams.requested.anchor,anchor):np.testing.assert_array_equal(actual,expected)
        self.assertEqual(generation,self.streams.snapshot(self.now)['mapping_generation'])

    def test_heartbeats_do_not_change_version_or_stable_anchor(self):
        version=self.streams.snapshot(self.now)['target_version']
        for _ in range(30):self.feed()
        s=self.streams.snapshot(self.now)
        self.assertTrue(s['fresh']);self.assertTrue(s['stable']);self.assertEqual(s['target_version'],version)
        self.assertFalse(self.streams.snapshot(self.now+.081)['stable'])

    def test_slow_accumulated_translation_and_rotation_reset_stability(self):
        for rotate in (False,True):
            self.setUp()
            for i in range(1,60):
                self.feed(p=(0,0,0) if rotate else (i*.0002,0,0),angle=i*.002 if rotate else 0,
                          constrained=True)
                self.assertFalse(self.streams.snapshot(self.now)['stable'])

    def test_quaternion_sign_is_same_content(self):
        before=self.streams.snapshot(self.now)
        self.seq+=1;self.now+=.01
        self.streams.consume(packet(self.seq,self.now,1,rotation=[0,0,0,-1]),('127.0.0.1',1),
            self.now,([.4,.1,.3],np.eye(3)),ready=True,constrained=False)
        self.assertEqual(before['target_version'],self.streams.snapshot(self.now)['target_version'])

    def test_content_generation_uses_accumulated_material_change(self):
        before=self.streams.snapshot(self.now)['target_version']
        for i in range(1,20):self.feed((i*.0001,0,0))
        self.assertEqual(before,self.streams.snapshot(self.now)['target_version'])
        self.feed((.0021,0,0))
        self.assertEqual(before+1,self.streams.snapshot(self.now)['target_version'])

    def test_release_stop_expiry_revoke_and_new_grip_advances_mapping(self):
        for event in ('release','stop','expiry','tracking'):
            self.setUp();before=self.streams.snapshot(self.now)
            if event=='expiry':self.streams.expire(self.now+.1);self.now+=.1
            else:self.feed(grip=0 if event=='release' else 1,thumbstick_click=event=='stop',tracked=event!='tracking')
            self.assertFalse(self.streams.snapshot(self.now)['execution_valid'])
            if event!='release':self.assertIsNone(self.feed()[0])
            self.feed(grip=0);self.feed()
            after=self.streams.snapshot(self.now)
            self.assertTrue(after['execution_valid'])
            self.assertGreater(after['mapping_generation'],before['mapping_generation'])


if __name__=='__main__':unittest.main()
