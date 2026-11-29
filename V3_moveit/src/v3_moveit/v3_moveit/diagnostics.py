"""Bounded, observation-only diagnostics. No controller imports or command output."""
import json
import math
import queue
import threading
import numpy as np
from scipy.spatial.transform import Rotation
from pathlib import Path


SERVO_STATUS = {-1: 'INVALID', 0: 'NO_WARNING', 1: 'APPROACHING_SINGULARITY',
                2: 'HALT_SINGULARITY', 3: 'LEAVING_SINGULARITY',
                4: 'DECELERATE_COLLISION', 5: 'HALT_COLLISION', 6: 'JOINT_BOUND'}


def finite_json(value):
    """Startup unknown ages must not terminate the async writer."""
    if isinstance(value,float) and not math.isfinite(value):return None
    if isinstance(value,dict):return {key:finite_json(item) for key,item in value.items()}
    if isinstance(value,(tuple,list)):return [finite_json(item) for item in value]
    return value


class ProgressObservation:
    """Diagnostic only. Experimental criterion: <0.5 mm / 0.5 degree actual
    TCP change for 1 s while raw request error exceeds 2 mm / 1 degree.
    Never feeds a target or changes the control state.
    """
    def __init__(self):self.anchor=None;self.since=None;self.identity=None;self.previous=None

    def observe(self,data):
        now=data['observed_monotonic'];actual=data.get('actual')
        identity=tuple(data.get(k) for k in ('session_id','grip_generation','mapping_generation'))
        if not(data.get('valid') and data.get('fresh') and actual):
            self.anchor=None;self.since=None;self.previous=None;return None
        p=np.array(actual['position_m']);r=Rotation.from_quat(actual['quaternion_xyzw'])
        if (self.anchor is None or identity!=self.identity or self.previous is None or now-self.previous>.08 or
            np.linalg.norm(p-self.anchor[0])>.0005 or (r*self.anchor[1].inv()).magnitude()>math.radians(.5)):
            self.anchor=(p,r);self.since=now;self.identity=identity
        self.previous=now
        demanded=(data.get('operator_error_m',0) or 0)>.002 or (data.get('operator_error_rad',0) or 0)>math.radians(1)
        return dict(no_progress=bool(demanded and now-self.since>=1.),observed_no_motion_s=now-self.since,
            criterion='experimental: actual TCP <0.5mm/0.5deg for 1s, raw error >2mm/1deg; observation gaps reset')


class LimitEvents:
    def __init__(self):
        self.active = {}; self.totals = {}; self.previous = None
        self.overlap_samples = 0; self.gaps = 0; self.samples = 0

    def observe(self, data):
        now = data['monotonic']
        if not math.isfinite(now):
            return []
        flags = {
            'following_governor': data.get('following_evaluated',True) and data['following_scale'] < 1,
            'joint_governor': data['smoother_called'] and data['joint_scale'] < 1,
            'singularity_direction': data['direction_called'] and data['direction_scale'] < 1,
            'tracking_envelope_reject': data['tracking_gate'] == 0,
            'joint_envelope_reject': data['joint_gate'] == 0,
            'singularity_envelope_reject': data['singularity_gate'] == 0,
            'scene_validation_failed': data['scene_gate'] == 0,
            'input_not_fresh': not data['input_fresh'],
            'native_stopping': data['stopping'],
            'controller_exception': bool(data['reason']),
            # These are status observations, not a substitute for hidden factors.
            'servo_collision_status': data['servo_status'] in (4, 5),
            'servo_singularity_status': data['servo_status'] in (1, 2, 3),
            'servo_joint_status': data['servo_status'] == 6,
        }
        for key in ('upstream_collision_scale','upstream_singularity_scale','upstream_joint_velocity_scale'):
            value=data.get(key)
            flags[key]=type(value) in (int,float) and value<1
        events = []
        if self.previous and (data['cycle'] != self.previous['cycle'] + 1 or
                              not 0 <= now-self.previous['monotonic'] <= .024):
            self.gaps += 1
            events.append(dict(event='observation_gap', monotonic=now))
        for source, active in flags.items():
            if active and source not in self.active:
                self.active[source] = now
                total = self.totals.setdefault(source, dict(entries=0, observed_duration_s=0.))
                total['entries'] += 1
                events.append(dict(event='enter', source=source, monotonic=now))
            elif not active and source in self.active:
                start = self.active.pop(source)
                events.append(dict(event='exit', source=source, entered=start,
                                   monotonic=now, span_s=now-start))
            if (active and self.previous and self.active[source]<now and
                    data['cycle']==self.previous['cycle']+1 and 0<=now-self.previous['monotonic']<=.024):
                self.totals[source]['observed_duration_s'] += now-self.previous['monotonic']
        self.overlap_samples += sum(flags.values()) > 1
        if self.previous and data['servo_status'] != self.previous['servo_status']:
            events.append(dict(event='servo_transition', previous=self.previous['servo_status'],
                               current=data['servo_status'], monotonic=now,
                               submitted=data['submitted'], reason=data['reason']))
        self.previous = data; self.samples += 1
        return events


class AsyncJsonl:
    """Fixed memory queue and two bounded disk segments; loss is explicit."""
    def __init__(self, directory, capacity=4096, segment_bytes=32*1024*1024):
        self.directory=Path(directory);self.directory.mkdir(parents=True, exist_ok=True)
        self.queue=queue.Queue(capacity);self.segment_bytes=segment_bytes
        self.dropped=0;self.overwrites=0;self.error=None;self.closed=threading.Event()
        self.worker=threading.Thread(target=self._run, daemon=True);self.worker.start()

    def put(self, data):
        try:self.queue.put_nowait(data)
        except queue.Full:self.dropped += 1

    def _run(self):
        index=0;size=0;stream=None
        try:
            stream=(self.directory/'decisions-0.jsonl').open('w')
            while not self.closed.is_set() or not self.queue.empty():
                try:data=self.queue.get(timeout=.05)
                except queue.Empty:continue
                line=json.dumps(finite_json(data), allow_nan=False, separators=(',', ':'))+'\n'
                if size+len(line.encode())>self.segment_bytes:
                    stream.close();index+=1;size=0
                    if index>=2:self.overwrites+=1
                    stream=(self.directory/f'decisions-{index%2}.jsonl').open('w')
                stream.write(line);size+=len(line.encode())
        except Exception as exc:self.error=repr(exc)
        finally:
            if stream:stream.close()

    def close(self):
        self.closed.set();self.worker.join(timeout=2.)
        return dict(dropped=self.dropped, overwritten_segments=self.overwrites,
                    writer_error=self.error, drained=not self.worker.is_alive(),
                    complete=not(self.dropped or self.overwrites or self.error or self.worker.is_alive()))
