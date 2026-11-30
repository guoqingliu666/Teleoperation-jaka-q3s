"""Model/state/relay regression for the read-only Quest workbench."""
import asyncio
import hashlib
import json
import math
from pathlib import Path
import socket
import tempfile
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch
from aiohttp import WSServerHandshakeError
from aiohttp.test_utils import TestClient, TestServer
from operator_xr import server
from operator_xr.model import export_model
from operator_xr.state import snapshot
from operator_guidance import live_phase
from operator_servo_diagnostics import JOINT_NAMES, TcpJacobian, command_anchor, protection, governor_protection
from operator_target import TargetHistory, REQUESTED_SOURCE


class DisplayState(unittest.TestCase):
    def test_partitioned_states_do_not_infer_halt_from_full_condition(self):
        data=dict(singularity_method='partitioned_tr',task_state='normal_tracking',condition=1e12,
                  limited=False,scale=1.)
        self.assertEqual(governor_protection('following',4,data)['reason'],'collision_proximity')
        for state,reason in [('normal_tracking','partitioned_normal'),('orientation_limited','partitioned_orientation'),
                             ('task_infeasible','partitioned_infeasible'),('recovering','partitioned_recovering')]:
            data['task_state']=state
            self.assertEqual(governor_protection('following',0,data)['reason'],reason)
            for code in (-1,2,5,6):self.assertIsNone(governor_protection('following',code,data))
    def test_governor_display_preserves_hard_faults_and_reports_recovery(self):
        data=dict(recovering=True,scale=.3)
        for code in (-1,2,5,6):self.assertIsNone(governor_protection('following',code,data))
        notice=governor_protection('following',4,data)
        self.assertEqual(notice['reason'],'singularity_recovery');self.assertFalse(notice['halt'])
        self.assertIsNone(governor_protection('fault',4,data))
        notice=governor_protection('following',0,dict(scale=.3,tracking_error_rad=math.radians(2)))
        self.assertEqual(notice['reason'],'following_error_slowdown')
        notice=governor_protection('following',0,dict(scale=.3,tracking_error_rad=math.radians(.1)))
        self.assertEqual(notice['reason'],'stopping_margin_slowdown')
        notice=governor_protection('following',4,dict(joint_limited=True))
        self.assertEqual(notice['reason'],'joint_limit_slowdown')
        state=dict(mode='FOLLOW',held=True,scene_ready=True)
        inputs=dict(reason='FOLLOWING_LIMITED',held=True,age_s=0.)
        self.assertEqual(live_phase(state,inputs,10.,10.,10.,10.,True),'following')

    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.cache = Path(self.temp.name)
        self.addCleanup(self.temp.cleanup)

    def write(self, name, data):
        path = self.cache / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps(data))

    def test_no_feedback_is_explicit_preview(self):
        data = snapshot(self.cache, 10)
        self.assertFalse(data['arm_fresh']);self.assertEqual(data['joints'], {})
        self.assertIsNone(data['target']);self.assertEqual(data['mode'], 'preview')

    def test_joint_age_and_session_fence(self):
        self.write('telemetry.json', dict(position=[.1]*6, received_monotonic=10, mode='fake'))
        self.assertEqual(snapshot(self.cache, 10.1)['joints']['joint_1'], .1)
        self.assertFalse(snapshot(self.cache, 10.51)['arm_fresh'])
        self.assertFalse(snapshot(self.cache, 9.99)['arm_fresh'])
        self.write('scene_state.json', dict(target_session_started=11))
        self.assertFalse(snapshot(self.cache, 10.1)['arm_fresh'])

    def test_neutral_grip_is_ready_and_follow_requires_controller_confirmation(self):
        ctrl=dict(mode='IDLE',scene_ready=True,held=False)
        inputs=dict(held=False,reason='RELEASED',age_s=0.)
        def current(followed=False):
            return live_phase(ctrl,inputs,10.01,10.,10.,10.,followed)
        self.assertEqual(current(),'ready')
        inputs.update(held=True,reason='FOLLOWING')
        self.assertEqual(current(),'engaging')
        ctrl.update(mode='FOLLOW',held=True)
        self.assertEqual(current(),'following')
        inputs.update(held=False,reason='RELEASED')
        self.assertEqual(current(True),'braking')
        ctrl.update(mode='IDLE',held=False)
        self.assertEqual(current(True),'paused')
        inputs['age_s']=.08
        self.assertEqual(current(True),'tracking')
        inputs['software_stop']=True
        self.assertEqual(current(True),'software_stop')
        ctrl['mode']='FAULT'
        self.assertEqual(current(True),'fault')

    def test_headset_drops_stale_wrong_session_and_stopping_cues(self):
        session=dict(started=9.,updated=10.,stage='running',mode='fake',task='teleop',tool_id=1)
        signals=dict(session_started=9.,mode='fake',guide_phase='ready',guide_updated=10.)
        self.write('teleop_session.json',session);self.write('telemetry.json',signals)
        self.assertEqual(snapshot(self.cache,10.05)['guidance']['phase'],'ready')
        self.assertEqual(snapshot(self.cache,10.41)['guidance']['phase'],'waiting_feedback')
        self.assertEqual(snapshot(self.cache,11.6)['guidance']['phase'],'unavailable')
        for changed in (dict(mode='hardware'),dict(session_started=8.)):
            self.write('telemetry.json',dict(signals,**changed))
            self.assertEqual(snapshot(self.cache,10.05)['guidance']['phase'],'starting')
        self.write('telemetry.json',signals)
        for stage in ('stopping','ended','failed'):
            self.write('teleop_session.json',dict(session,stage=stage))
            self.assertEqual(snapshot(self.cache,10.05)['guidance']['phase'],stage)
        self.assertEqual(snapshot(self.cache,25.)['guidance']['phase'],'idle')

    def test_protection_uses_the_servo_input_pose_and_expires_with_the_session(self):
        root = Path(__file__).resolve().parents[1]
        model = TcpJacobian((root/'src/v3_moveit/description/s5.urdf').read_text())
        # Native MoveIt 2.12.4 on the recorded TCP1 pose and calibrated reference.
        field = [5.363257165038414, 1.6589529073131302, -2.121674598601867,
                 1.6004669240788003, 2.8563360406438396, -1.20658101848872]
        reference = json.loads((root/'src/v3_moveit/config/model_metadata.json').read_text())['q_reference_rad']
        measured = model.condition(field)
        self.assertAlmostEqual(measured, 30.37795771287915, places=9)
        self.assertAlmostEqual(model.condition(reference), 10.365758350619734, places=9)
        notice = protection('following', 4, measured, 30.)
        self.assertEqual(notice['reason'], 'singularity_halt')
        for condition, limit in [(model.condition(reference), 30.), (measured, 31.), (None, 30.), (measured, None)]:
            self.assertEqual(protection('following', 4, condition, limit)['reason'], 'collision_proximity')
        self.assertTrue(protection('following', 4, 30., 30.)['halt'])
        self.assertEqual(protection('following', 4, 17., 30., 17.)['reason'], 'collision_proximity')
        slower = protection('following', 4, 29.9, 30., 17.)
        self.assertEqual(slower['reason'], 'singularity_slowdown')
        self.assertFalse(slower['halt'])
        for code, reason in [(1,'singularity_approach'), (2,'singularity_halt'), (3,'singularity_leaving'),
                             (5,'collision_halt'), (6,'joint_bound')]:
            self.assertEqual(protection('following', code, measured, 30.)['reason'], reason)
        for phase in ['paused','software_stop','tracking','waiting_feedback','fault']:
            self.assertIsNone(protection(phase, 4, measured, 30.))
        session = dict(started=9., updated=10., stage='running', mode='fake', task='commission', tool_id=1)
        self.write('teleop_session.json', session)
        self.write('telemetry.json', dict(session_started=9., mode='fake', guide_phase='singularity_halt',
                   guide_updated=10., protection=notice, check_instruction='现在松开 Grip'))
        guide = snapshot(self.cache, 10.05)['guidance']
        self.assertEqual(guide['protection'], notice)
        self.assertEqual(guide['phase'], 'singularity_halt')
        self.assertFalse(guide['instruction'])
        self.assertIsNone(snapshot(self.cache, 10.41)['guidance']['protection'])
        self.write('teleop_session.json', dict(session, stage='ended'))
        self.assertIsNone(snapshot(self.cache, 10.05)['guidance']['protection'])

    def test_rolling_command_window_uses_the_start_of_the_new_interval(self):
        def point(ms):
            return SimpleNamespace(time_from_start=SimpleNamespace(sec=0, nanosec=ms*1_000_000),
                                   positions=[float(ms)]*6)
        msg = SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=10, nanosec=0)),
                              joint_names=list(JOINT_NAMES), points=[point(t) for t in (8,16,19,24)])
        now = 10_000_000_000
        self.assertEqual(command_anchor(msg, now), (now+16_000_000, [16.]*6))
        self.assertIsNone(command_anchor(msg, now+1_000_000_000))
        self.assertIsNone(command_anchor(msg, now-1_000_000_000))
        del msg.points[1]
        self.assertIsNone(command_anchor(msg, now))
        msg.points = [point(8), point(16)]
        msg.joint_names.reverse()
        self.assertIsNone(command_anchor(msg, now))

    def test_target_release_fade_and_new_session(self):
        history=TargetHistory(10, source=REQUESTED_SOURCE)
        for t in (10.,10.03):
            history.inputs(dict(held=True,age_s=0),t)
            history.pose([.2,-.1,.8],[0,0,0,1],'base_link',t,0,t)
        self.write('target_state.json',history.snapshot(10.04))
        self.assertEqual(snapshot(self.cache,10.05)['target']['position_m'],[.2,-.1,.8])
        self.assertIsNone(snapshot(self.cache,10.3)['target'])
        history.inputs(dict(held=False,age_s=0),10.05)
        self.write('target_state.json',history.snapshot(10.06))
        self.assertIsNone(snapshot(self.cache,10.07)['target'])
        self.assertEqual(len(snapshot(self.cache,14.9)['trail']),2)
        self.assertEqual(snapshot(self.cache,15.1)['trail'],[])
        self.write('scene_state.json',dict(target_session_started=11))
        self.assertEqual(snapshot(self.cache,10.07)['trail'],[])

    def test_hand_priority_and_expiry(self):
        self.write('media/status.json',dict(updated=10,devices={'hand':dict(ok=True,updated=10,joint_names=['finger11'],position=[.1])}))
        self.write('dh116_status.json',dict(ok=True,updated=10,joint_names=['finger11'],position=[.2]))
        self.write('grasp_state.json',dict(ok=True,updated=10,joint_names=['finger11'],position=[.3]))
        self.assertEqual(snapshot(self.cache,10.01)['joints']['DH_finger11'],.3)
        self.assertEqual(snapshot(self.cache,10.1)['joints']['DH_finger11'],.1)
        self.assertFalse(snapshot(self.cache,11.6)['hand_fresh'])

    def test_malformed_files_do_not_keep_live_targets(self):
        self.write('target_state.json',dict(frame='base_link',source='/v3/hand_target',session_started='bad',updated=None,active=True))
        self.write('telemetry.json',dict(position=[math.nan]*6,received_monotonic=10))
        data=snapshot(self.cache,10.01)
        self.assertFalse(data['arm_fresh']);self.assertIsNone(data['target'])
        self.assertEqual(data['trail'],[])


class Model(unittest.TestCase):
    def test_model_catalog_refreshes_tcp_version_and_keeps_failed_export_uncertified(self):
        with tempfile.TemporaryDirectory() as folder:
            root=Path(folder);urdf=root/'.cache/operator/display.urdf'
            urdf.parent.mkdir(parents=True);urdf.write_text('first TCP')
            def exported(_):return dict(model_sha256=hashlib.sha256(urdf.read_bytes()).hexdigest()),{}
            with patch.object(server,'export_model',side_effect=exported) as export:
                catalog=server.DisplayModel(root);first=catalog.refresh()['model_sha256']
                self.assertEqual(export.call_count,1)
                urdf.write_text('different TCP transform')
                second=catalog.refresh()['model_sha256'];self.assertNotEqual(first,second)
                self.assertEqual(export.call_count,2)
                urdf.write_text('bad model')
                export.side_effect=ValueError('invalid model')
                with self.assertRaises(ValueError):catalog.refresh()
                self.assertEqual(catalog.model['model_sha256'],second)

    def test_exact_asset_allowlist_and_local_vendor_integrity(self):
        model,assets=export_model()
        self.assertEqual(len(model['links']),27);self.assertEqual(len(assets),46)
        self.assertNotIn('file://',json.dumps(model));self.assertNotIn(str(server.ROOT),json.dumps(model))
        for key,path in assets.items():self.assertTrue(key.startswith(hashlib.sha256(path.read_bytes()).hexdigest()))
        vendor=server.HERE/'vendor';manifest=json.loads((vendor/'manifest.json').read_text())
        for name,entry in manifest['files'].items():self.assertEqual(hashlib.sha256((vendor/name).read_bytes()).hexdigest(),entry['sha256'])

    def test_input_program_preserved_except_declared_render_hooks(self):
        canonical=(server.ROOT/'quest/index.html').read_text().split('<script type="module">')[1].split('</script>')[0]
        actual=server.page().split('<script type="module">')[1].split('</script>')[0]
        for before,after in reversed(server.DRAW_HOOKS):
            self.assertEqual(actual.count(after),1);actual=actual.replace(after,before,1)
        self.assertEqual(actual,canonical)


class Relay(unittest.IsolatedAsyncioTestCase):
    async def test_real_http_resources_and_exclusive_input_fanout(self):
        arm=socket.socket(socket.AF_INET,socket.SOCK_DGRAM);arm.bind(('127.0.0.1',0));arm.setblocking(False)
        hand=socket.socket(socket.AF_INET,socket.SOCK_DGRAM);hand.bind(('127.0.0.1',0));hand.setblocking(False)
        self.addCleanup(arm.close);self.addCleanup(hand.close)
        async with TestClient(TestServer(server.application(arm.getsockname()[1],hand.getsockname()[1]))) as client:
            page=await client.get('/');self.assertIn('三维工作台',await page.text())
            health=await client.get('/xr/health');self.assertFalse((await health.json())['input_active'])
            desc=await (await client.get('/xr/model')).json()
            mesh=next(v['geometry']['url'] for link in desc['links'] for v in link['visuals'] if v['kind']=='mesh')
            self.assertEqual((await client.get(mesh)).status,200)
            for path in ('/xr/mesh/unknown.stl','/xr/vendor/manifest.json','/xr/.cache/quest-tls/private.key'):
                self.assertEqual((await client.get(path)).status,404)
            ws=await client.ws_connect('/input')
            with self.assertRaises(WSServerHandshakeError):await client.ws_connect('/input')
            loop=asyncio.get_running_loop()
            session=None
            for i in range(150):
                packet=json.dumps(dict(source='quest-webxr',sequence=i,right=dict(grip=0)))
                await ws.send_str(packet)
                arm_packet=json.loads((await asyncio.wait_for(loop.sock_recvfrom(arm,8192),1))[0])
                arm_relay=arm_packet.pop('_quest_relay')
                self.assertEqual(arm_packet,json.loads(packet))
                self.assertNotIn('_hand_relay',arm_packet)
                hand_packet=json.loads((await asyncio.wait_for(loop.sock_recvfrom(hand,8192),1))[0])
                relay=hand_packet.pop('_hand_relay')
                self.assertEqual(arm_relay,relay)
                self.assertEqual(hand_packet,json.loads(packet))
                self.assertGreater(relay['session'],0)
                self.assertIsInstance(relay['received_monotonic'],float)
                if session is None:session=relay['session']
                self.assertEqual(relay['session'],session)
            self.assertTrue((await (await client.get('/xr/health')).json())['input_active'])
            await ws.close();await asyncio.sleep(.01)
            ws=await client.ws_connect('/input')
            # 两路只允许服务端增加对应字段，所有操作字段保持一致。
            # 客户端提供的两种同名元数据都先清除，不能跨通道冒充连接。
            forged=dict(source='quest-webxr',sequence=0,right=dict(grip=0),
                        _hand_relay=dict(session=1,received_monotonic=0),
                        _quest_relay=dict(session=2,received_monotonic=0))
            await ws.send_json(forged)
            arm_refreshed=json.loads((await asyncio.wait_for(loop.sock_recvfrom(arm,8192),1))[0])
            refreshed=json.loads((await asyncio.wait_for(loop.sock_recvfrom(hand,8192),1))[0])
            self.assertNotIn('_hand_relay',arm_refreshed)
            self.assertNotIn('_quest_relay',refreshed)
            self.assertEqual(arm_refreshed.pop('_quest_relay'),refreshed['_hand_relay'])
            self.assertEqual(arm_refreshed,{key:value for key,value in forged.items() if key not in ('_quest_relay','_hand_relay')})
            self.assertGreater(refreshed['_hand_relay']['session'],session)
            self.assertGreater(refreshed['_hand_relay']['received_monotonic'],0)
            await ws.close()

    async def test_simultaneous_websocket_handshakes_keep_one_owner(self):
        async with TestClient(TestServer(server.relay.application(59999,None))) as client:
            # Failed preparation must release its reservation without trying to
            # close an unprepared WebSocket (which would turn HTTP 400 into 500).
            self.assertEqual((await client.get('/input')).status,400)
            attempts=await asyncio.gather(client.ws_connect('/input'),client.ws_connect('/input'),
                                          return_exceptions=True)
            connected=[result for result in attempts if not isinstance(result,Exception)]
            rejected=[result for result in attempts if isinstance(result,WSServerHandshakeError)]
            self.assertEqual(len(connected),1)
            self.assertEqual([error.status for error in rejected],[409])
            # A rejected concurrent handshake must not clear the live owner.
            with self.assertRaises(WSServerHandshakeError):await client.ws_connect('/input')
            await connected[0].close();await asyncio.sleep(.01)
            replacement=await client.ws_connect('/input');await replacement.close()

    async def test_real_relay_page_refresh_rearms_clutch_only_after_release(self):
        import numpy as np
        from verify_offline import Clutch,packet
        arm=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
        arm.bind(('127.0.0.1',0));arm.setblocking(False);self.addCleanup(arm.close)
        clutch=Clutch(np.eye(3));loop=asyncio.get_running_loop()
        async with TestClient(TestServer(server.relay.application(arm.getsockname()[1],None))) as client:
            ws=await client.ws_connect('/input')
            async def feed(seq,stamp,grip):
                data=packet(seq,stamp,grip);data['source']='quest-webxr'
                await ws.send_json(data)
                raw,source=await asyncio.wait_for(loop.sock_recvfrom(arm,8192),1)
                delivered=json.loads(raw)
                target=clutch.consume(delivered,source,time.monotonic(),[.4,.1,.3],np.eye(3))
                return target,delivered,source
            await feed(100,8.,0)
            target,old_packet,source=await feed(101,8.01,1)
            self.assertIsNotNone(target)
            await ws.close();await asyncio.sleep(.01)
            ws=await client.ws_connect('/input')
            target,new_packet,_=await feed(0,.1,1)
            self.assertIsNone(target)
            self.assertGreater(new_packet['_quest_relay']['session'],old_packet['_quest_relay']['session'])
            await feed(1,.11,0)
            self.assertIsNotNone((await feed(2,.12,1))[0])
            with self.assertRaisesRegex(ValueError,'retired relay session'):
                clutch.consume(old_packet,source,time.monotonic(),[.4,.1,.3],np.eye(3))
            self.assertFalse(clutch.held)
            await ws.close()


if __name__=='__main__':unittest.main()
