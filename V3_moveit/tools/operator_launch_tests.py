"""Expand real ROS launch actions without starting any nodes or loading the SDK."""
import importlib.util
import json
import os
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
import xml.etree.ElementTree as ET
from operator_settings import ROOT


def backend_parameters(root, runtime, follow_speed=100, hardware=True, singularity_method='legacy'):
    from launch import LaunchContext
    from launch.actions import DeclareLaunchArgument, OpaqueFunction
    from launch_ros.actions import Node
    from hardware_hold_check import launch_source as hold
    from hardware_quest_commissioning import launch_source as commissioning

    source=root/'src/v3_moveit/launch/bringup.launch.py'
    spec=importlib.util.spec_from_file_location('operator_bringup',source)
    bringup=importlib.util.module_from_spec(spec);spec.loader.exec_module(bringup)
    descriptions=[]
    node_init=Node.__init__
    def capture(node,**kwargs):
        if kwargs.get('package')=='robot_state_publisher':
            descriptions.append(kwargs['parameters'][0]['robot_description'])
        node_init(node,**kwargs)

    def expand(description,overrides):
        context=LaunchContext();context.launch_configurations.update(overrides)
        descriptions.clear()
        for action in description.entities:
            if isinstance(action,(DeclareLaunchArgument,OpaqueFunction)):action.execute(context)
        assert len(descriptions)==1
        hw=ET.fromstring(descriptions[0]).find('ros2_control/hardware')
        assert hw.findtext('plugin')==('v3_moveit/JakaSystem' if hardware else 'v3_moveit/GuardedGenericSystem')
        return {param.attrib['name']:param.text for param in hw.findall('param')}

    payload=root/'src/v3_moveit/config/payload.json'
    config=dict(mode='hardware' if hardware else 'fake',runtime_config=str(runtime),rviz='false',singularity_method=singularity_method)
    audit=root/'.tmp/launch-test.jsonl'
    if not hardware:
        config.update(guarded_fake='true',guard_strict='true',guard_audit_path=str(audit))
    with patch.object(Node,'__init__',capture):
        result={'teleop':expand(bringup.generate_launch_description(),dict(config,payload_config=str(payload),follow_tcp_mm_s=str(follow_speed)))}
        for name,code in [('hold',hold(root,hardware,audit)),('commission',commissioning(root,hardware,runtime,audit,False))]:
            namespace={};exec(code,namespace)
            result[name]=expand(namespace['generate_launch_description'](),{})
    return result


@unittest.skipUnless(importlib.util.find_spec('launch_ros'),'ROS Jazzy environment required')
class LaunchPayload(unittest.TestCase):
    def test_partitioned_policy_cannot_enable_hardware(self):
        with tempfile.TemporaryDirectory(dir=ROOT/'.tmp') as tmp:
            runtime=Path(tmp)/'runtime.yaml';runtime.write_text('auto_replan: false\n')
            for method in ('partitioned','partitioned_tr'):
                with self.assertRaisesRegex(ValueError,'fake-only'):
                    backend_parameters(ROOT,runtime,hardware=True,singularity_method=method)
                fake=backend_parameters(ROOT,runtime,hardware=False,singularity_method=method)['teleop']
                self.assertEqual(fake['allow_hardware'],'false')
                self.assertEqual(fake['strict'],'true')
    def test_daily_fake_and_hardware_share_the_same_guard_limits_and_tool(self):
        with tempfile.TemporaryDirectory(dir=ROOT/'.tmp') as tmp:
            runtime=Path(tmp)/'runtime.yaml';runtime.write_text('auto_replan: false\n')
            for speed in (100,1500,3000):
                real=backend_parameters(ROOT,runtime,speed)['teleop']
                fake=backend_parameters(ROOT,runtime,speed,hardware=False)['teleop']
                self.assertEqual(fake['strict'],'true')
                self.assertEqual(fake['allow_hardware'],'false')
                self.assertEqual(fake['feedback_lag_s'],'0.0')
                self.assertEqual({k:v for k,v in real.items() if k!='allow_hardware'},
                                 {k:v for k,v in fake.items() if k not in ('allow_hardware','strict','audit_path','feedback_lag_s')})

    def test_selected_speed_reaches_the_real_driver_only_in_daily_teleop(self):
        from v3_moveit.follow_speed import MIN_TCP_MM_S
        with tempfile.TemporaryDirectory(dir=ROOT/'.tmp') as tmp:
            runtime=Path(tmp)/'runtime.yaml'
            runtime.write_text('auto_replan: false\n')
            for speed in (MIN_TCP_MM_S,1550,3000):
                with self.subTest(speed=speed):
                    launches=backend_parameters(ROOT,runtime,speed)
                    self.assertEqual(launches['teleop']['follow_tcp_mm_s'],str(speed))
                    for task in ('hold','commission'):
                        self.assertEqual(int(launches[task].get('follow_tcp_mm_s',MIN_TCP_MM_S)),MIN_TCP_MM_S)
            for invalid in (99,3001,'3000.1','nan'):
                with self.subTest(invalid=invalid),self.assertRaises(ValueError):
                    backend_parameters(ROOT,runtime,invalid)
            runtime.write_text('auto_replan: true\n')
            with self.assertRaises(ValueError):backend_parameters(ROOT,runtime,3000)

    def test_refreshed_payload_reaches_every_driver_launch_without_reinstall(self):
        with tempfile.TemporaryDirectory(dir=ROOT/'.tmp') as tmp:
            root=Path(tmp);pkg=root/'src/v3_moveit';(pkg/'config').mkdir(parents=True)
            (pkg/'launch').symlink_to(ROOT/'src/v3_moveit/launch')
            site=root/'site_ubuntu.yaml';site.write_text((ROOT/'site_ubuntu.yaml').read_text())
            fresh=dict(tool_id=3,tcp_mm_rad=[1,2,180,0,0,0],payload_kg=1.234567891234,cog_mm=[-1.5,2.25,60.1234567])
            (pkg/'config/payload.json').write_text(json.dumps(fresh))
            with patch.dict(os.environ,V3_PAYLOAD_CONFIG='/unused/stale-payload.json'):
                params=backend_parameters(root,site)
            for name,p in params.items():
                with self.subTest(launch=name):
                    self.assertEqual(float(p['payload_kg']),fresh['payload_kg'])
                    self.assertEqual([float(p[f'cog_{i}']) for i in range(3)],fresh['cog_mm'])
                    self.assertEqual(int(p['tool_id']),fresh['tool_id'])
                    self.assertEqual([float(p[f'tool_tcp_{i}']) for i in range(6)],fresh['tcp_mm_rad'])
