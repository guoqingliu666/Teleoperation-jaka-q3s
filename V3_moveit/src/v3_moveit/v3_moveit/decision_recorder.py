"""Separate non-control process; subscribes only, never publishes commands."""
import json
import time
from collections import OrderedDict
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from .diagnostics import AsyncJsonl, LimitEvents,ProgressObservation,finite_json


class DecisionRecorder(Node):
    def __init__(self):
        super().__init__('decision_recorder')
        path=self.declare_parameter('output', '').value
        if not path or not Path(path).is_absolute():raise ValueError('absolute diagnostic output required')
        self.writer=AsyncJsonl(path);self.events=LimitEvents();self.identities=OrderedDict()
        self.progress=ProgressObservation()
        self.summary_stats=dict(no_progress_samples=0,invalid_execution_samples=0,target_samples=0,
            operator_error_m_max=None,operator_error_rad_max=None,reference_error_m_max=None,reference_error_rad_max=None)
        self.create_subscription(String, '/v3/target_snapshot', self.target, 8)
        self.create_subscription(String, '/v3/decision_diagnostics', self.decision,
                                 QoSProfile(depth=256, reliability=ReliabilityPolicy.BEST_EFFORT))
        for topic in ('/v3/input_state','/v3/state','/v3/controller_fault','/v3/scene_ready','/v3/planning_readiness','/v3/planning_status'):
            self.create_subscription(String,topic,lambda m,t=topic:self.record(t,m),8)

    def target(self,msg):
        try:
            data=json.loads(msg.data);stamp=data.get('ros_stamp_ns')
            observation=self.progress.observe(data)
            if observation:data['progress']=observation
            self.summary_stats['target_samples']+=1
            self.summary_stats['no_progress_samples']+=bool(observation and observation['no_progress'])
            self.summary_stats['invalid_execution_samples']+=bool(data.get('execution_valid') and not(data.get('valid') and data.get('fresh')))
            for key in ('operator_error_m','operator_error_rad','reference_error_m','reference_error_rad'):
                if data.get(key) is not None:
                    name=key+'_max';previous=self.summary_stats[name]
                    self.summary_stats[name]=data[key] if previous is None else max(previous,data[key])
            if stamp:
                self.identities[stamp]=data
                while len(self.identities)>256:self.identities.popitem(last=False)
            self.writer.put(dict(topic='/v3/target_snapshot',data=data))
        except (ValueError,TypeError,KeyError):pass

    def record(self,topic,msg):
        try:data=json.loads(msg.data)
        except ValueError:data=msg.data
        self.writer.put(dict(topic=topic,received_monotonic=time.monotonic(),data=data))

    def decision(self,msg):
        try:
            data=json.loads(msg.data)
            identity=self.identities.get(data['target_stamp_ns'])
            # Cross-topic delivery can arrive out of order. No nearest-time guess.
            self.writer.put(dict(topic='/v3/decision_diagnostics',data=data,
                                 target_snapshot=identity,identity_status='matched' if identity else 'unavailable'))
            for event in self.events.observe(data):self.writer.put(event)
        except (ValueError,KeyError,TypeError) as exc:
            self.writer.put(dict(event='invalid_diagnostic',reason=str(exc)))

    def close(self):
        summary=self.writer.close()
        summary.update(samples=self.events.samples, sources=self.events.totals,
                       open_events=self.events.active,overlap_samples=self.events.overlap_samples,
                       observation_gaps=self.events.gaps,
                       upstream_collision_detail='consumed factor plus asynchronous query distance/pair; see per-frame sequence/time and dropped counters',
                       target_observations=self.summary_stats,physical_acceptance=False,
                       illegal_target_writeback_events='not measured by this recorder; tested separately',
                       error_contract={'operator':'raw request vs fresh measured TCP, base_link, m/rad',
                           'reference':'bounded execution reference vs same measured TCP, base_link, m/rad',
                           'following':'commanded q vs measured q at controller state, joint rad',
                           'stop_envelope':'predicted future command/stop q vs measured q, joint rad'})
        (self.writer.directory/'summary.json').write_text(json.dumps(finite_json(summary),indent=2))


def main():
    from .observer_runtime import run_observer
    run_observer(DecisionRecorder)
