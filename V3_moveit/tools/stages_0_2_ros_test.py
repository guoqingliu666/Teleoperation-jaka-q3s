#!/usr/bin/env python3
"""Bounded fake-only planner readback and no-motion-interface integration test."""
import argparse
import copy
import hashlib
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
import time


def main():
    from verify_offline import source_digest
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',required=True);args=parser.parse_args()
    root=Path(__file__).resolve().parents[1];output=Path(args.output).resolve();output.mkdir(parents=True,exist_ok=False)
    os.environ.update(ROS_DOMAIN_ID='181',ROS_LOCALHOST_ONLY='1',ROS_HOME=str(root/'.ros'),
        ROS_LOG_DIR=str(root/'log/ros'),TMPDIR=str(root/'.tmp'))
    with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as reserve:
        reserve.bind(('127.0.0.1',0));port=reserve.getsockname()[1]
    config=output/'runtime.yaml';config.write_text(f'quest_bind: 127.0.0.1\nquest_port: {port}\nauto_replan: false\n')
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile,DurabilityPolicy
    from std_msgs.msg import String
    from std_srvs.srv import Trigger,SetBool
    from moveit_msgs.msg import PlanningScene,PlanningSceneComponents
    from moveit_msgs.srv import GetPlanningScene,ApplyPlanningScene
    from rcl_interfaces.srv import GetParameters
    from rosidl_runtime_py.convert import message_to_ordereddict
    rclpy.init();node=Node('stage2_readonly_probe');audit={};readiness={}
    node.create_subscription(String,'/v3/scene_audit',lambda m:audit.update(json.loads(m.data)),QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
    node.create_subscription(String,'/v3/planning_readiness',lambda m:readiness.update(json.loads(m.data)),1)
    log=(output/'ros.log').open('w')
    command=['ros2','launch','--noninteractive','v3_moveit','bringup.launch.py','mode:=fake','rviz:=false',
        'guarded_fake:=true','guard_strict:=true',f'guard_audit_path:={output/"guard.jsonl"}',
        f'runtime_config:={config}',f'diagnostic_output:={output/"decisions"}']
    process=subprocess.Popen(command,cwd=root,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
    report=dict(passed=False,mode='fake',command=command,physical_acceptance=False,checks=[],package_sha256=source_digest())

    def wait(predicate,label,timeout=20.):
        deadline=time.monotonic()+timeout
        while not predicate() and time.monotonic()<deadline:
            if process.poll() is not None:raise RuntimeError('fake launch exited: '+label)
            rclpy.spin_once(node,timeout_sec=.01)
        if not predicate():raise RuntimeError('timeout: '+label)

    def call(typ,name,request):
        client=node.create_client(typ,name);wait(client.service_is_ready,name)
        future=client.call_async(request);wait(future.done,name+' response')
        result=future.result();node.destroy_client(client);return result

    def check(ok,label):
        if not ok:raise AssertionError(label)
        report['checks'].append(label)

    try:
        wait(lambda:bool(audit) and audit.get('fresh') and audit.get('robot_model',{}).get('parameter_match'),'planner scene audit')
        (output/'scene_audit.json').write_text(json.dumps(audit,indent=2))
        check(audit['consistent'],'planner expanded world geometry/pose/ACM consistent')
        check(audit['world_ids']==['cabinet_floor_proxy'],'default has exactly one world object')
        check(audit['completeness']=='incomplete' and not audit['planning_qualified'],'consistency cannot qualify incomplete experiment scene')
        wait(lambda:bool(readiness),'readiness report')
        check(not readiness['enabled'] and readiness['status']=='DISABLED','new mode defaults disabled')
        reply=call(Trigger,'/v3/planning_preview',Trigger.Request());data=json.loads(reply.message)
        check(not reply.success and data['status']=='NOT_READY' and data['snapshot'] is None,'disabled preview returns no fake success')
        call(SetBool,'/v3/planning_interface_enabled',SetBool.Request(data=True))
        reply=call(Trigger,'/v3/planning_preview',Trigger.Request());data=json.loads(reply.message)
        check(not reply.success and data['status']=='NOT_READY' and 'scene_qualified' in data['readiness']['missing'],'incomplete scene blocks enabled interface')
        published=node.get_publisher_names_and_types_by_node('planning_readiness','/')
        check(set(name for name,_ in published)<= {'/v3/planning_readiness','/parameter_events','/rosout'},'planning interface has no motion publisher')
        report['interface_publishers']=published
        names=['robot_description_kinematics.arm.kinematics_solver','robot_description_kinematics.arm.kinematics_solver_timeout']
        report['ik']={}
        for owner in ('move_group','servo_node'):
            values=call(GetParameters,'/'+owner+'/get_parameters',GetParameters.Request(names=names)).values
            solver=values[0].string_value;timeout=values[1].double_value
            check(solver=='kdl_kinematics_plugin/KDLKinematicsPlugin' and timeout==.005,owner+' retains separately scoped KDL 5ms')
            report['ik'][owner]=dict(solver=solver,timeout_s=timeout)
        # Only this task's fake process tree is inspected; no hardware sessions.
        maps={}
        for entry in Path('/proc').iterdir():
            if not entry.name.isdigit():continue
            try:
                if os.getpgid(int(entry.name))!=process.pid:continue
                cmd=(entry/'cmdline').read_bytes().replace(b'\0',b' ').decode()
                if 'move_group --ros-args' not in cmd and 'v3_fixed_servo_node --ros-args' not in cmd:continue
                key='move_group' if 'move_group --ros-args' in cmd else 'servo_node'
                lines=(entry/'maps').read_text().splitlines()
                maps[key]=dict(pid=int(entry.name),command=cmd,libraries=sorted({line.split()[-1] for line in lines if
                    any(name in line for name in ('libmoveit_kdl','libmoveit_servo','libompl','libruckig','v3_path_ruckig'))}))
            except (ProcessLookupError,PermissionError,FileNotFoundError):pass
        report['process_loads']=maps
        check(set(maps)=={'move_group','servo_node'} and maps['move_group']['pid']!=maps['servo_node']['pid'],'planning and Servo use separate processes')
        check(all(any('libmoveit_kdl' in lib for lib in data['libraries']) for data in maps.values()),'both actual processes load KDL library')
        request=GetPlanningScene.Request();request.components.components=1023
        scene=call(GetPlanningScene,'/get_planning_scene',request).scene
        (output/'planner_scene.json').write_text(json.dumps(message_to_ordereddict(scene),indent=2))
        revision=audit['revision']
        change=PlanningScene();change.is_diff=True
        obj=copy.deepcopy(scene.world.collision_objects[0]);obj.primitives[0].dimensions[0]+=.05
        change.world.collision_objects=[obj]
        reply=call(ApplyPlanningScene,'/apply_planning_scene',ApplyPlanningScene.Request(scene=change))
        check(reply.success,'fake-only same-ID geometry mutation applied')
        wait(lambda:audit.get('revision')!=revision and audit.get('consistent') is False,'audit detects planner geometry mutation',5.)
        check(any(item['status']=='mismatch' and item.get('object')=='cabinet_floor_proxy' for item in audit['findings']),
              'same ID cannot hide wrong planner geometry')
        (output/'scene_mismatch.json').write_text(json.dumps(audit,indent=2))
        report['passed']=True
    except Exception as exc:
        report['failure']=repr(exc)
        (output/'last_audit.json').write_text(json.dumps(audit,indent=2))
        raise
    finally:
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
            try:process.wait(timeout=10.)
            except subprocess.TimeoutExpired:os.killpg(process.pid,signal.SIGKILL);process.wait();report['forced_cleanup']=True
        log.close();node.destroy_node();rclpy.try_shutdown()
        text=(output/'ros.log').read_text(errors='replace')
        report['fully_clean_passed']=(process.returncode==0 and 'process has died' not in text
            and 'Traceback' not in text and 'Exception in publisher thread' not in text and 'forced_cleanup' not in report)
        report['source_sha256_after']=source_digest()
        if report['source_sha256_after']!=report['package_sha256']:
            report['passed']=False;report['failure']='source changed during verification'
        (output/'result.json').write_text(json.dumps(report,indent=2))
        print(json.dumps(report,indent=2))


if __name__=='__main__':main()
