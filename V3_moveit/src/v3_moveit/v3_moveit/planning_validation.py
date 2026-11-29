"""Independent structural/dynamic check of the final retimed joint message.

MoveGroup's native response adapter checks the path and cancellation states in
its locked scene. The owner additionally verifies the actual 8 ms command grid
before sending the action; the controller and final Guard remain independent.
"""
import math
import numpy as np
from .follow_speed import joint_speed_limits


def validate_trajectory(trajectory,start,speed=100):
    names=[f'joint_{i}' for i in range(1,7)];reasons=[]
    if len(trajectory.joint_names)!=6 or set(trajectory.joint_names)!=set(names):return ['joint_names']
    indices=[trajectory.joint_names.index(n) for n in names]
    points=trajectory.points
    if not 2<=len(points)<=20000:return ['trajectory_size']
    times=[p.time_from_start.sec*10**9+p.time_from_start.nanosec for p in points]
    if times[0]!=0 or times[-1]>30_000_000_000 or any(b<=a for a,b in zip(times,times[1:])):
        return ['trajectory_times']
    if times[-1]%8_000_000:return ['terminal_off_grid']
    values=[]
    for p in points:
        if any(len(x)!=6 or not np.isfinite(x).all() for x in (p.positions,p.velocities,p.accelerations)):
            return ['nonfinite_or_incomplete_state']
        values.append([np.asarray(x)[indices] for x in (p.positions,p.velocities,p.accelerations)])
    states=np.asarray(values)
    if np.max(np.abs(states[0,0]-start))>1e-10:reasons.append('command_start_changed')
    if max(np.max(np.abs(states[0,1:])),np.max(np.abs(states[-1,1:])))>1e-8:reasons.append('nonstationary_endpoint')
    velocity,acceleration,jerk=joint_speed_limits(speed)
    if np.max(np.abs(states[:,1]))>velocity+1e-8:reasons.append('velocity_limit')
    if np.max(np.abs(states[:,2]))>acceleration+1e-8:reasons.append('acceleration_limit')
    grid=[i for i,t in enumerate(times) if t%8_000_000==0]
    if [times[i] for i in grid]!=list(range(0,times[-1]+1,8_000_000)):return reasons+['missing_command_tick']
    # Same finite-difference quantities checked by the final native Guard.
    q=states[grid,0];v=np.vstack((np.zeros(6),np.diff(q,axis=0)/.008))
    a=np.vstack((np.zeros(6),np.diff(v,axis=0)/.008));j=np.diff(a,axis=0)/.008
    if np.max(np.abs(v))>velocity+1e-8:reasons.append('command_velocity_limit')
    if np.max(np.abs(a))>acceleration+1e-8:reasons.append('command_acceleration_limit')
    if np.max(np.abs(j))>jerk+1e-7:reasons.append('command_jerk_limit')
    return reasons
