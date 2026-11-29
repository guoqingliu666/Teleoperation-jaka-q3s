#!/usr/bin/env python3
"""Explicitly scoped fake planning: complete, invalidate a moving goal, cancel.

Uses real MoveGroup/OMPL/retiming/controller and the unchanged final Guard.
The declared synthetic scene is not a qualified physical workcell.
"""
import argparse
import copy
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
import time
import numpy as np
from fixed_servo_ros_test import IndependentSender
from verify_offline import source_digest

ROOT=Path(__file__).resolve().parents[1]


def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--output',required=True)
    parser.add_argument('--singularity-method',choices=('legacy','partitioned','partitioned_tr'),default='legacy')
    args=parser.parse_args();out=Path(args.output).resolve();out.mkdir(parents=True,exist_ok=False)
    os.environ.update(ROS_DOMAIN_ID='191',ROS_LOCALHOST_ONLY='1',ROS_HOME=str(ROOT/'.ros'),
        ROS_LOG_DIR=str(ROOT/'log/ros'),TMPDIR=str(ROOT/'.tmp'))
    with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as reserve:
        reserve.bind(('127.0.0.1',0));port=reserve.getsockname()[1]
    config=out/'runtime.yaml'
    config.write_text(f'quest_bind: 127.0.0.1\nquest_port: {port}\nauto_replan: false\n'
        'planning_interface_enabled: true\nplanning_scene_scope: declared_simulation\n')
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile,DurabilityPolicy
    from action_msgs.msg import GoalStatusArray
    from std_msgs.msg import String
    from trajectory_msgs.msg import JointTrajectory
    from sensor_msgs.msg import JointState
    from std_srvs.srv import Trigger,SetBool
    from tf2_ros import Buffer,TransformListener
    from ros_smoke import guard_audit_summary
    rclpy.init();node=Node('stage3_fake_probe');tf=Buffer();listener=TransformListener(tf,node)
    state={};planning={};target={};scene={};actions={};q=None;velocity=None
    states=[];plans=[];commands=[];action_events=[];sender=IndependentSender(port)
    def state_cb(m):
        state.update(json.loads(m.data))
        if not states or states[-1]['mode']!=state['mode']:states.append(dict(at=time.monotonic(),**state))
    def plan_cb(m):
        planning.update(json.loads(m.data))
        if not plans or (plans[-1]['status'],plans[-1]['request_id'])!=(planning['status'],planning['request_id']):
            plans.append(dict(at=time.monotonic(),**copy.deepcopy(planning)))
    def action_cb(m):
        for status in m.status_list:
            key=bytes(status.goal_info.goal_id.uuid).hex()
            if actions.get(key)!=status.status:
                actions[key]=status.status;action_events.append(dict(at=time.monotonic(),uuid=key,status=status.status))
    def joint_cb(m):
        nonlocal q,velocity
        try:
            order=[m.name.index(f'joint_{i}') for i in range(1,7)]
            q=np.array([m.position[i] for i in order]);velocity=np.array([m.velocity[i] for i in order])
        except (ValueError,IndexError):pass
    node.create_subscription(String,'/v3/state',state_cb,8)
    node.create_subscription(String,'/v3/planning_status',plan_cb,8)
    node.create_subscription(String,'/v3/target_snapshot',lambda m:target.update(json.loads(m.data)),8)
    node.create_subscription(String,'/v3/scene_audit',lambda m:scene.update(json.loads(m.data)),
        QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
    node.create_subscription(JointState,'/joint_states',joint_cb,8)
    node.create_subscription(JointTrajectory,'/arm_controller/joint_trajectory',lambda m:commands.append(time.monotonic()),64)
    node.create_subscription(GoalStatusArray,'/arm_controller/follow_joint_trajectory/_action/status',action_cb,8)
    request=node.create_client(Trigger,'/v3/planning_request');cancel=node.create_client(Trigger,'/v3/planning_cancel')
    enable=node.create_client(SetBool,'/v3/planning_interface_enabled')
    log=(out/'ros.log').open('w')
    command=['ros2','launch','--noninteractive','v3_moveit','bringup.launch.py','mode:=fake','rviz:=false',
        f'singularity_method:={args.singularity_method}',
        'guarded_fake:=true','guard_strict:=true',f'guard_audit_path:={out/"guard.jsonl"}',
        f'runtime_config:={config}','fake_self_collision_proximity_threshold:=0.03',
        f'diagnostic_output:={out/"decisions"}']
    process=subprocess.Popen(command,cwd=ROOT,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
    report=dict(passed=False,physical_acceptance=False,mode='fake',planning_scope='declared_simulation',
        singularity_method=args.singularity_method,
        package_sha256=source_digest(),command=command,checks=[],cases=[])
    failure=None
    def pump(seconds):
        deadline=time.monotonic()+seconds
        while time.monotonic()<deadline:
            if process.poll() is not None:raise RuntimeError('fake stack exited')
            rclpy.spin_once(node,timeout_sec=.002)
            if state.get('mode')=='FAULT':raise RuntimeError('FAULT '+str(planning))
    def wait(predicate,label,timeout=8.):
        end=time.monotonic()+timeout
        while not predicate() and time.monotonic()<end:pump(.005)
        if not predicate():raise RuntimeError('timeout '+label+' state='+str(state)+' planning='+str(planning))
    def hold(grip,distance):sender.command(dict(op='hold',grip=grip,distance=distance))
    def ramp(start,end,seconds):
        sender.command(dict(op='ramp',grip=1.,start=start,end=end,duration=seconds));pump(seconds)
    def call(client,message):
        wait(client.service_is_ready,'service ready');future=client.call_async(message);wait(future.done,'service reply')
        return future.result()
    def check(value,label):
        if not value:raise AssertionError(label)
        report['checks'].append(label)
    def rest(distance):
        hold(0.,distance);wait(lambda:state.get('mode')=='IDLE' and velocity is not None and np.max(np.abs(velocity))<1e-4,'stationary idle',3.)
        initial=q.copy();pump(.12);check(np.max(abs(q-initial))<1e-8,'stationary actual feedback')
    def start_request(distance):
        wait(lambda:target.get('stable') is True and target.get('execution_valid') is True,'fresh stable raw target')
        raw=copy.deepcopy(target);reply=call(request,Trigger.Request())
        check(reply.success,'explicit planning request accepted')
        wait(lambda:state.get('mode')=='EXECUTING','joint execution',8.)
        check(planning['snapshot']['target_version']==raw['target_version'],'raw target version bound to request')
        check(np.linalg.norm(np.array(planning['snapshot']['target']['position_m'])-raw['requested']['position_m'])<1e-10,
              'planner uses full raw request')
        return dict(request=json.loads(reply.message),raw=raw,snapshot=copy.deepcopy(planning['snapshot']),started=time.monotonic())
    try:
        hold(0.,0.);wait(lambda:state.get('mode')=='IDLE' and scene.get('planning_qualified') is True and q is not None,'ready synthetic scene',60.)
        check(scene['planning_scope']=='declared_simulation' and not scene['physical_scene_qualified'],
            'synthetic scope qualified while physical workcell remains blocked')
        check(not state['auto_replan'],'manual mode leaves automatic planning disabled')
        hold(1.,0.);pump(.05)
        # Moving input is rejected before taking control away from Servo.
        sender.command(dict(op='ramp',grip=1.,start=0.,end=.012,duration=.35));pump(.15)
        rejected=call(request,Trigger.Request());check(not rejected.success,'unstable raw goal rejected')
        pump(.25);hold(1.,.012);pump(.3)
        case=start_request(.012)
        wait(lambda:any(event['status']==4 and event['at']>=case['started'] for event in action_events),'successful action result',12.)
        completed=time.monotonic();wait(lambda:state.get('mode')=='FOLLOW','fresh Servo resume',3.)
        actual=tf.lookup_transform('base_link','tcp',rclpy.time.Time()).transform.translation
        residual=float(np.linalg.norm(np.array([actual.x,actual.y,actual.z])-case['snapshot']['target']['position_m']))
        check(residual<.002,'completed raw goal within 2 mm')
        check(not any(case['started']+.05<t<completed-.05 for t in commands),'Servo topic silent during action ownership')
        case.update(result='SUCCEEDED',residual_m=residual);report['cases'].append(case);rest(.012)
        # A new material raw goal invalidates an executing plan, even if the
        # bounded reference near the obstacle moves by much less.
        hold(1.,.012);pump(.05);ramp(.012,.024,.35);hold(1.,.024);pump(.3)
        case=start_request(.024);before=set(actions);ramp(.024,.028,.12)
        wait(lambda:any(event['status']==5 and event['at']>=case['started'] for event in action_events),'raw-change cancellation',3.)
        check(any('target_version_changed' in p.get('rejection_reasons',[]) for p in plans if p['at']>=case['started']),
            'material raw change invalidates executing snapshot')
        case['result']='CANCELED_TARGET_CHANGED';report['cases'].append(case);rest(.028)
        # Explicit cancellation is distinct from releasing Grip or changing a goal.
        hold(1.,.028);pump(.05);ramp(.028,.040,.35);hold(1.,.040);pump(.3)
        case=start_request(.040);reply=call(cancel,Trigger.Request());check(reply.success,'explicit cancel acknowledged')
        wait(lambda:any(event['status']==5 and event['at']>=case['started'] for event in action_events),'explicit action cancellation',3.)
        case['result']='CANCELED_EXPLICIT';report['cases'].append(case);rest(.040)
        reply=call(enable,SetBool.Request(data=False));check(reply.success,'planning mode disabled')
        rejected=call(request,Trigger.Request());check(not rejected.success,'disabled mode cannot submit motion')
        publishers=node.get_publishers_info_by_topic('/arm_controller/joint_trajectory')
        check(len(publishers)==1 and publishers[0].node_name=='v3_supervisor','sole Servo trajectory publisher')
        report['passed']=True
    except Exception as exc:failure=exc;report['failure']=repr(exc)
    finally:
        try:report['sender']=sender.close();report['sender'].pop('frames',None)
        except Exception as exc:report['sender_failure']=repr(exc);report['passed']=False
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
            try:process.wait(timeout=15.)
            except subprocess.TimeoutExpired:os.killpg(process.pid,signal.SIGKILL);process.wait();report['forced_cleanup']=True
        log.close();node.destroy_node();rclpy.try_shutdown()
        report.update(mode_history=states,planning_history=plans,action_history=action_events,last_state=state,last_planning=planning)
        text=(out/'ros.log').read_text(errors='replace')
        report['fully_clean_passed']=process.returncode==0 and not any(x in text for x in
            ('process has died','Traceback','Exception in publisher thread','SEVERE WARNING')) and not report.get('forced_cleanup')
        try:report['final_write_guard']=guard_audit_summary(out/'guard.jsonl')
        except Exception as exc:report['guard_failure']=repr(exc);report['passed']=False
        report['source_sha256_after']=source_digest()
        if report['source_sha256_after']!=report['package_sha256']:report['passed']=False;report['failure']='source changed during test'
        (out/'result.json').write_text(json.dumps(report,indent=2)+'\n');print(json.dumps(report,indent=2))
    if failure or not report['passed']:raise SystemExit(1)


if __name__=='__main__':main()
