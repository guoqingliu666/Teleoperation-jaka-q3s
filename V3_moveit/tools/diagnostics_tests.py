"""Observation loss, startup unknown values and progress detection behavior."""
import json
import sys
import tempfile
import unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'src/v3_moveit'))
from v3_moveit.diagnostics import AsyncJsonl,LimitEvents,ProgressObservation


class DiagnosticsTests(unittest.TestCase):
    def test_startup_unknown_is_null_and_shutdown_drains(self):
        with tempfile.TemporaryDirectory(dir=Path(__file__).resolve().parents[1]/'.tmp') as tmp:
            writer=AsyncJsonl(tmp);writer.put(dict(feedback_age_ms=float('inf'),position=[float('nan'),1.]))
            result=writer.close();self.assertTrue(result['complete'])
            self.assertEqual(json.loads((Path(tmp)/'decisions-0.jsonl').read_text()),dict(feedback_age_ms=None,position=[None,1.]))

    def test_rotation_and_segments_report_incomplete(self):
        with tempfile.TemporaryDirectory(dir=Path(__file__).resolve().parents[1]/'.tmp') as tmp:
            writer=AsyncJsonl(tmp,segment_bytes=100)
            for i in range(20):writer.put(dict(sample=i,payload='x'*50))
            result=writer.close();self.assertFalse(result['complete']);self.assertGreater(result['overwritten_segments'],0)
            self.assertEqual(len(list(Path(tmp).glob('decisions-*.jsonl'))),2)

    def test_events_overlap_gaps_and_exit_duration(self):
        events=LimitEvents()
        data=dict(monotonic=1.,cycle=1,following_scale=.5,joint_scale=.6,smoother_called=True,
            direction_called=False,direction_scale=1.,tracking_gate=1,joint_gate=1,singularity_gate=1,
            scene_gate=1,input_fresh=True,stopping=False,reason='',servo_status=4,submitted=True)
        entries=events.observe(data);self.assertEqual(sum(x['event']=='enter' for x in entries),3)
        data=dict(data,monotonic=1.008,cycle=2);events.observe(data)
        data=dict(data,monotonic=1.016,cycle=4);events.observe(data)
        self.assertEqual(events.gaps,1)
        self.assertAlmostEqual(events.totals['following_governor']['observed_duration_s'],.008)
        exits=events.observe(dict(data,monotonic=1.024,cycle=5,following_scale=1.,joint_scale=1.,servo_status=0))
        self.assertEqual(sum(x['event']=='exit' for x in exits),3)
        self.assertEqual(events.overlap_samples,3)

    def test_no_progress_uses_actual_state_and_resets_on_gap(self):
        progress=ProgressObservation()
        data=dict(session_id='s',grip_generation=1,mapping_generation=1,valid=True,fresh=True,
            actual=dict(position_m=[0.,0.,0.],quaternion_xyzw=[0.,0.,0.,1.]),operator_error_m=.02,
            operator_error_rad=0.)
        for i in range(120):result=progress.observe(dict(data,observed_monotonic=1+i*.01))
        self.assertTrue(result['no_progress'])
        result=progress.observe(dict(data,observed_monotonic=3.));self.assertFalse(result['no_progress'])
        data['actual']['position_m'][0]=.002
        self.assertFalse(progress.observe(dict(data,observed_monotonic=3.01))['no_progress'])


if __name__=='__main__':unittest.main()
