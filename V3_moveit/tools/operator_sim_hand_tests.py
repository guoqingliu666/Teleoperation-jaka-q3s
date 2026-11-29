"""Synthetic Quest -> real Qt callbacks -> native/XR display snapshot; no hardware."""
import copy
import json
import math
import os
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

os.environ['QT_QPA_PLATFORM']='offscreen'
from PyQt5.QtWidgets import QApplication
from grasp_profiles import Presets, TriggerInput, action_settings, defaults
from grasp_profiles_tests import packet
from operator_hand import decode_sample
from operator_hand_tests import sample
from operator_panel import Panel
from operator_sim_hand import SimulatedHand, current_simulated_hand
from operator_xr.state import snapshot


class Receiver:
    def __init__(self):self.queue=[]
    def recvfrom(self,_):
        if not self.queue:raise BlockingIOError
        return json.dumps(self.queue.pop(0)).encode(),('127.0.0.1',5008)
    def close(self):pass


class Simulation(unittest.TestCase):
    @classmethod
    def setUpClass(cls):cls.app=QApplication.instance() or QApplication([])
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory(dir=Path(__file__).resolve().parents[1]/'.tmp')
        self.root=Path(self.temp.name);self.cache=self.root/'.cache/operator';self.cache.mkdir(parents=True)
        with patch('operator_grasp.Presets',return_value=Presets(self.root/'presets.json')):
            self.panel=Panel(preview=True)
        self.panel.grasp_socket=Receiver();self.panel.job=object();self.panel.job_started_at=9.;self.panel.preview=False
        self.panel.device_boxes['hand'].setChecked(True)
        self.panel.hand_control_tabs.setCurrentIndex(0)
        self.panel.action_editor.follow_input.setChecked(False)
        self.root_patch=patch('operator_grasp.ROOT',self.root);self.root_patch.start()
        self.sequence=0;self.now=10.
    def tearDown(self):
        self.panel.job=None;self.panel.preview=True;self.panel.close();self.root_patch.stop();self.temp.cleanup()
    def feed(self,trigger,**flags):
        self.sequence+=1;self.now+=.02
        data=packet(self.sequence,self.now,trigger);data['right'].update(flags)
        self.panel.grasp_socket.queue.append(data)
        with patch('operator_grasp.time.monotonic',return_value=self.now):self.panel.tick_grasp()
        return json.loads((self.cache/'sim_hand_state.json').read_text())
    def closed(self):
        self.feed(0.)
        for _ in range(55):state=self.feed(1.)
        return state
    def scene(self):return dict(mode='fake',target_session_started=9.)
    def test_default_teleop_page_drives_all_six_axes_without_hardware_or_editor_switch(self):
        p=self.panel
        with patch.object(p.grasp,'start') as start,patch.object(p.grasp,'send_input') as send,patch.object(p.grasp,'manual_send') as manual:
            state=self.closed()
            self.assertEqual(state['values'],[1500]*6);self.assertEqual(p.hand_model.values,[1500]*6)
            self.assertEqual(p.hand_control_tabs.currentIndex(),0)
            self.assertIsNotNone(current_simulated_hand(state,self.scene(),self.now))
            start.assert_not_called();send.assert_not_called();manual.assert_not_called()
        q=dict(zip(state['joint_names'],state['position']))
        self.assertAlmostEqual(q['finger11'],math.radians(9))
        self.assertAlmostEqual(q['finger21'],math.radians(12))
        self.assertAlmostEqual(q['finger22'],q['finger21']*1.1411+.011072)
        self.assertNotIn('feedback_verified',state);self.assertNotIn('tactile',state)
        opening=self.feed(0.)
        self.assertEqual(opening['target_values'],[0]*6)
        self.assertGreater(opening['values'][0],0)
        for _ in range(40):opened=self.feed(0.)
        self.assertEqual(opened['values'],[0]*6)
    def test_editor_page_and_preview_checkbox_do_not_gate_simulation(self):
        self.feed(0.)
        for _ in range(15):self.feed(1.)
        before=self.panel.simulated_hand_state['phase']
        self.panel.hand_control_tabs.setCurrentIndex(1)
        for _ in range(15):state=self.feed(1.)
        self.assertGreater(state['phase'],before)
        self.assertEqual(self.panel.hand_model.values,state['values'])
        self.panel.action_editor.position(0.)
        self.assertEqual(self.panel.hand_model.values,state['values'])
    def test_loss_holds_pose_and_requires_release_and_stop_requires_reset(self):
        closed=self.closed()
        lost=self.feed(1.,tracked=False);self.assertFalse(lost['active']);self.assertEqual(lost['values'],closed['values'])
        self.assertFalse(self.feed(1.)['active'])
        self.assertTrue(self.feed(0.)['active'])
        stopped=self.feed(1.,thumbstick_click=True);self.assertFalse(stopped['active'])
        self.assertFalse(self.feed(0.)['active'])
        self.panel.reset_grasp_input();self.assertTrue(self.feed(0.)['active'])
        self.now+=.09
        with patch('operator_grasp.time.monotonic',return_value=self.now):self.panel.tick_grasp()
        self.assertFalse(self.panel.simulated_hand_state['active'])
    def test_current_session_and_input_age_fence_both_display_consumers(self):
        state=self.closed();scene=self.scene()
        for changed,clock in [(dict(mode='hardware'),self.now),(dict(target_session_started=10.),self.now),(scene,self.now+.081)]:
            self.assertIsNone(current_simulated_hand(state,{**scene,**changed},clock))
        for changed in [dict(active=False),dict(input_received=self.now+1),dict(source='hardware'),dict(joint_names=['joint_1']*11),dict(position=[float('nan')]*11)]:
            self.assertIsNone(current_simulated_hand({**state,**changed},scene,self.now))
        (self.cache/'scene_state.json').write_text(json.dumps(scene))
        # Real feedback must not override the simulated hand in a fake scene.
        (self.cache/'grasp_state.json').write_text(json.dumps(dict(ok=True,updated=self.now,joint_names=['finger11'],position=[9.])))
        xr=snapshot(self.cache,self.now)
        self.assertTrue(xr['hand_simulated']);self.assertFalse(xr['hand_fresh'])
        self.assertAlmostEqual(xr['joints']['DH_finger11'],math.radians(9))
        self.assertNotIn('DH_finger11',snapshot(self.cache,self.now+.081)['joints'])
        (self.cache/'scene_state.json').write_text(json.dumps(dict(scene,mode='hardware')))
        xr=snapshot(self.cache,self.now);self.assertFalse(xr['hand_simulated']);self.assertEqual(xr['joints']['DH_finger11'],9.)
    def test_stop_or_deselection_clears_the_simulation_channel(self):
        self.closed();self.panel.stop_requested=True
        with patch('operator_grasp.time.monotonic',return_value=self.now):self.panel.tick_grasp()
        self.assertEqual(json.loads((self.cache/'sim_hand_state.json').read_text()),{})
        self.panel.stop_requested=False;self.feed(0.);self.panel.device_boxes['hand'].setChecked(False)
        with patch('operator_grasp.time.monotonic',return_value=self.now):self.panel.tick_grasp()
        self.assertEqual(self.panel.simulated_hand_state,{})
    def test_feedback_mapping_is_unchanged_including_negative_encoder_values(self):
        data=sample();data['axis_status']=[18]*6;raw=bytearray.fromhex(data['raw_hex']);raw[164:170]=bytes([18]*6);data['raw_hex']=raw.hex()
        actual=decode_sample(data,100.01)
        q=dict(zip(actual['joint_names'],actual['position']))
        self.assertAlmostEqual(q['finger11'],math.radians(-11/10000*60))
        self.assertAlmostEqual(q['finger12'],math.radians(-88/10000*30))
        self.assertAlmostEqual(q['finger13'],q['finger12']*1.2334+.004592)

    def test_hand_diagnostics_survive_channel_clear(self):
        self.closed()
        path=self.panel.hand_diagnostic_path
        self.panel.reset_simulated_hand()
        records=[json.loads(line) for line in path.read_text().splitlines()]
        self.assertTrue(any(item['active'] and item['trigger']==1 for item in records))
        self.assertEqual(records[-1]['detail'],'仿真手指会话已结束')
        self.assertEqual(records[-1]['mode'],'fake')


class SpeedParity(unittest.TestCase):
    def test_timeline_target_and_speed_limited_pose_are_distinct(self):
        profile=defaults()['profiles'][0]
        profile['closed']=[10000]*6
        profile.update(action_settings(profile),close_percent=5,open_percent=10)
        policy=TriggerInput();hand=SimulatedHand()
        for seq in range(101):
            now=10+seq*.02
            policy.consume(packet(seq,now,0 if seq==0 else 1),now)
            state=hand.update(policy,profile,now,9)
        self.assertEqual(state['target_values'],[10000]*6)
        self.assertEqual(state['values'],[2000]*6)  # 5% of 20,000 counts/s for 2 s.
        policy.consume(packet(101,12.02,0),12.02)
        opened=hand.update(policy,profile,12.02,9)
        self.assertEqual(opened['target_values'],[0]*6)
        self.assertEqual(opened['values'],[1960]*6)  # 10% opening speed, 20 ms.

    def test_nonzero_open_limits_match_hardware_trigger_rejection(self):
        profile=defaults()['profiles'][0];profile['open']=[1]*6
        policy=TriggerInput();policy.consume(packet(1,10,0),10)
        state=SimulatedHand().update(policy,profile,10,9)
        self.assertFalse(state['active']);self.assertIn('展开下限',state['detail'])


if __name__=='__main__':unittest.main()
