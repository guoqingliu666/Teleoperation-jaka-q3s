"""Stage 3 preflight and immutable snapshots. No planner or motion clients."""
import copy
import math
import numpy as np


class PlanningContract:
    def __init__(self, enabled=False, search_budget=.3):
        self.enabled=enabled;self.search_budget=search_budget
        self.target=None;self.scene=None;self.q=None;self.velocity=None
        self.feedback_received=-math.inf;self.feedback_stamp_ns=None
        self.rest_since=None;self.rest_anchor=None
        self.cancel_generation=0;self.request_number=0
        self.supervisor_mode='BOOT';self.supervisor_at=-math.inf
        self.feedback_valid=False

    def update_target(self, data):
        self.target=copy.deepcopy(data) if isinstance(data,dict) else None

    def update_feedback(self,q,v,stamp_ns,now,ros_now_ns):
        q=np.asarray(q,dtype=float);v=np.asarray(v,dtype=float)
        valid=(q.shape==(6,) and v.shape==(6,) and np.isfinite(q).all() and np.isfinite(v).all()
            and 0<=(ros_now_ns-stamp_ns)*1e-9<=.024
            and (self.feedback_stamp_ns is None or stamp_ns>self.feedback_stamp_ns))
        if not valid:
            self.feedback_valid=False;self.rest_since=None;return
        continuous=0<=now-self.feedback_received<=.024
        # Keep the existing 0.002 rad/s and 80 ms rest requirements; additionally
        # reject slow drift even when a driver reports zero velocity. 0.00016 rad
        # is velocity tolerance * rest duration, not a new execution threshold.
        if np.max(np.abs(v))>=.002:
            self.rest_since=None;self.rest_anchor=None
        elif (not continuous or self.rest_since is None or
              np.max(np.abs(q-self.rest_anchor))>.002*.08):
            self.rest_since=now;self.rest_anchor=q.copy()
        self.q=q;self.velocity=v;self.feedback_stamp_ns=stamp_ns
        self.feedback_received=now;self.feedback_valid=True

    def readiness(self,now,ros_now_ns,owner_modes=('IDLE','FOLLOW')):
        target=self.target or {};scene=self.scene if isinstance(self.scene,dict) else {}
        received=target.get('received_monotonic');observed=scene.get('observed_monotonic')
        fresh=type(received) in (int,float) and 0<=now-received<=.08
        valid=target.get('valid') is True and target.get('execution_valid') is True and target.get('frame_id')=='base_link'
        valid=valid and isinstance(target.get('session_id'),str) and bool(target['session_id']) and all(
            type(target.get(key)) is int and target[key]>0 for key in ('grip_generation','mapping_generation','target_version'))
        pose=target.get('requested')
        try:
            p=np.array(pose['position_m']);q=np.array(pose['quaternion_xyzw'])
            valid=valid and p.shape==(3,) and q.shape==(4,) and np.isfinite(p).all() and np.isfinite(q).all() and abs(np.linalg.norm(q)-1)<1e-6
        except (TypeError,KeyError,ValueError):valid=False
        feedback=(self.feedback_valid and 0<=now-self.feedback_received<=.024 and
                  self.feedback_stamp_ns is not None and 0<=(ros_now_ns-self.feedback_stamp_ns)*1e-9<=.024)
        gates=dict(target_valid=bool(valid),input_fresh=bool(fresh),
            target_stable=bool(valid and fresh and target.get('stable') is True),
            feedback_valid=bool(feedback),robot_stopped=bool(feedback and self.rest_since is not None and now-self.rest_since>=.08),
            scene_qualified=scene.get('planning_qualified') is True and isinstance(scene.get('revision'),str) and bool(scene['revision']),
            scene_fresh=bool(type(observed) in (int,float) and 0<=now-observed<.8 and scene.get('fresh') is True),
            supervisor_available=bool(self.supervisor_mode in owner_modes and 0<=now-self.supervisor_at<.08))
        return dict(schema=1,enabled=self.enabled,status='DISABLED' if not self.enabled else
            ('INTERFACE_READY' if all(gates.values()) else 'NOT_READY'),gates=gates,
            missing=[key for key,value in gates.items() if not value],
            planner='RRTConnectkConfigDefault',pipeline='ompl',search_budget_s=self.search_budget,
            search_budget_is_end_to_end_deadline=False,stable_window_s=.25,
            cancel_generation=self.cancel_generation,motion_implemented=False,command_owner='supervisor/Servo',
            stages='stable target -> controlled stop -> measured rest -> consistent snapshot -> plan -> validate -> joint execution')

    def preview(self,now,ros_now_ns):
        state=self.readiness(now,ros_now_ns)
        if not self.enabled or state['missing']:
            return dict(status='NOT_READY',readiness=state,snapshot=None)
        snapshot=self.snapshot(now)
        return dict(status='PREVIEW',readiness=state,snapshot=snapshot,
            reason='Read-only preview; execution requires an accepted /v3/planning_request')

    def snapshot(self,now):
        """Caller must first pass readiness under its current exclusive owner."""
        self.request_number+=1;target=self.target
        snapshot={key:copy.deepcopy(target[key]) for key in ('session_id','grip_generation','mapping_generation','target_version','frame_id')}
        snapshot.update(target=copy.deepcopy(target['requested']),scene_revision=self.scene['revision'],
            start_joint_state=dict(names=[f'joint_{i}' for i in range(1,7)],position_rad=self.q.tolist(),
                velocity_rad_s=self.velocity.tolist(),ros_stamp_ns=self.feedback_stamp_ns,received_monotonic=self.feedback_received),
            request_id=self.request_number,cancel_generation=self.cancel_generation,created_monotonic=now)
        return snapshot

    def cancel(self,reason):
        self.cancel_generation+=1
        return dict(status='CANCELED',cancel_generation=self.cancel_generation,reason=reason,motion_issued=False)

    def result_rejection_reasons(self,snapshot,now,ros_now_ns,*,owner_modes=('IDLE','FOLLOW'),
                                 executing=False,max_age=None):
        """Pure gate for future integration; never accepts/executes a trajectory."""
        reasons=list(self.readiness(now,ros_now_ns,owner_modes)['missing'])
        if executing:reasons=[x for x in reasons if x!='robot_stopped']
        if not self.enabled:reasons.append('mode_disabled')
        if snapshot.get('cancel_generation')!=self.cancel_generation:reasons.append('canceled')
        for key in ('session_id','grip_generation','mapping_generation','target_version'):
            if snapshot.get(key)!=(self.target or {}).get(key):reasons.append(key+'_changed')
        if snapshot.get('scene_revision')!=(self.scene or {}).get('revision'):reasons.append('scene_changed')
        # Reuse Epoch's existing 0.01 rad start-state divergence criterion.
        try:
            start=np.asarray(snapshot['start_joint_state']['position_rad'])
            if self.q is None or start.shape!=(6,) or not np.isfinite(start).all() or (not executing and np.max(np.abs(start-self.q))>.01):
                reasons.append('start_state_changed')
        except (KeyError,TypeError,ValueError):reasons.append('invalid_start_state')
        if max_age is not None:
            created=snapshot.get('created_monotonic')
            if type(created) not in (int,float) or not 0<=now-created<=max_age:reasons.append('result_expired')
        return reasons
