"""Ubuntu 24.04 / Jazzy。默认 fake；hardware 必须显式选取，不修改柜端工具或负载。"""
import json
import copy
import os
from pathlib import Path
import xml.etree.ElementTree as ET
import yaml
from scipy.spatial.transform import Rotation
from v3_moveit.launch_policy import servo_config, tracking_config
from v3_moveit.follow_speed import MIN_TCP_MM_S, joint_speed_limits, validate_follow_speed
from v3_moveit.tool_config import apply_tool, tool_values
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler, EmitEvent, LogInfo
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def setup(context):
    root=Path(get_package_share_directory('v3_moveit'))
    mode=LaunchConfiguration('mode').perform(context)
    if mode not in ('fake','hardware'):raise ValueError('mode must be fake or hardware')
    singularity_method=LaunchConfiguration('singularity_method',default='legacy').perform(context)
    if singularity_method not in ('legacy','partitioned','partitioned_tr'):
        raise ValueError('unknown singularity method')
    if singularity_method!='legacy' and mode!='fake':
        raise ValueError('partitioned singularity handling is a fake-only experiment')
    task_config_path=LaunchConfiguration('singularity_config',default='').perform(context)
    task_config=yaml.safe_load((Path(task_config_path) if task_config_path else root/'config/partitioned_singularity.yaml').read_text())
    strict=LaunchConfiguration('strict_orientation',default='false').perform(context)
    if strict not in ('true','false'):raise ValueError('strict_orientation must be true or false')
    if strict=='true':task_config['allow_relaxation']=False
    fake_tracking=LaunchConfiguration('fake_velocity_tracking',default='false').perform(context)=='true'
    servo_parameters=servo_config(yaml.safe_load((root/'config/servo.yaml').read_text()), mode,
        LaunchConfiguration('fake_self_collision_proximity_threshold',default='').perform(context))
    guarded=LaunchConfiguration('guarded_fake').perform(context)=='true'
    lag=float(LaunchConfiguration('fake_feedback_lag_s',default='0.0').perform(context))
    if not 0.<=lag<=.5 or (lag and (not guarded or mode!='fake')):
        raise ValueError('feedback lag 0..0.5 s is only available in guarded fake mode')
    if guarded and mode!='fake':raise ValueError('guarded_fake is available in mode=fake only')
    audit=LaunchConfiguration('guard_audit_path').perform(context)
    if guarded and not Path(audit).is_absolute():raise ValueError('guard_audit_path must be absolute')
    cfg=yaml.safe_load((root/'config/runtime.yaml').read_text())
    local=LaunchConfiguration('runtime_config').perform(context)
    if local:cfg.update(yaml.safe_load(Path(local).read_text()))
    velocity_tracking=tracking_config(cfg,mode,fake_tracking)
    speed=validate_follow_speed(int(LaunchConfiguration('follow_tcp_mm_s',default=str(MIN_TCP_MM_S)).perform(context)))
    faster=speed>MIN_TCP_MM_S
    if faster and (cfg['auto_replan'] is not False or not velocity_tracking):
        raise ValueError('可调速度用于连续 Servo 遥操作，需要 velocity_tracking=true 和 auto_replan=false')
    if faster and cfg.get('planning_interface_enabled',False):
        raise ValueError('Stage 3 currently requires the baseline 100 mm/s profile')
    velocity,acceleration,jerk=joint_speed_limits(speed)
    meta=json.loads((root/'config/model_metadata.json').read_text())
    # Some diagnostics call setup() directly, before DeclareLaunchArgument runs.
    payload_path=LaunchConfiguration('payload_config',default=os.environ.get('V3_PAYLOAD_CONFIG','')).perform(context)
    payload=json.loads((Path(payload_path) if payload_path else root/'config/payload.json').read_text())
    urdf=ET.parse(root/'description/s5.urdf').getroot()
    urdf,meta=apply_tool(urdf,meta,payload)
    joint_config=yaml.safe_load((root/'config/joint_limits.yaml').read_text())
    if faster:
        servo_parameters['scale']['linear']=speed/1000.
        servo_parameters['scale']['joint']=velocity
        for i in range(1,7):
            name=f'joint_{i}'
            urdf.find(f"joint[@name='{name}']/limit").set('velocity',str(velocity))
            joint_config['joint_limits'][name].update(max_velocity=velocity,max_acceleration=acceleration,max_jerk=jerk)
    tool_id,tcp=tool_values(payload)
    control=ET.SubElement(urdf,'ros2_control',name='JakaS5',type='system')
    hw=ET.SubElement(control,'hardware')
    # 上位机的日常仿真显式选择 guarded_fake：检查与真机相同的最终发送约束。
    # 原生 GenericSystem 仅留作显式诊断入口；它不会模拟 JAKA 的最终 Guard。
    ET.SubElement(hw,'plugin').text=('v3_moveit/GuardedGenericSystem' if guarded else 'mock_components/GenericSystem') if mode=='fake' else 'v3_moveit/JakaSystem'
    params={'calculate_dynamics':'true','allow_hardware':str(mode=='hardware').lower(),
        'robot_ip':cfg['robot_ip'],'edg_client_ip':cfg['edg_client_ip'],'edg_port':str(cfg['edg_port']),
        'payload_kg':str(payload['payload_kg']),'tool_id':str(tool_id),'follow_tcp_mm_s':str(speed)}
    for i in range(6):params[f'tool_tcp_{i}']=str(tcp[i])
    if guarded:params.update(audit_path=audit,strict=LaunchConfiguration('guard_strict').perform(context),feedback_lag_s=str(lag))
    for i in range(3):params[f'cog_{i}']=str(payload['cog_mm'][i])
    for i in range(6):
        params[f'lower_{i}']=str(meta['joint_lower'][i]);params[f'upper_{i}']=str(meta['joint_upper'][i])
        params[f'fk_q_{i}']=str(meta['q_reference_rad'][i])
    tcp_home=meta['tcp_home']
    expected=[tcp_home[i][3]*1000 for i in range(3)]+Rotation.from_matrix([r[:3] for r in tcp_home[:3]]).as_euler('xyz').tolist()
    for i in range(6):params[f'fk_tcp_{i}']=str(expected[i])
    for key,value in params.items():ET.SubElement(hw,'param',name=key).text=value
    for i in range(6):
        joint=ET.SubElement(control,'joint',name=f'joint_{i+1}')
        ET.SubElement(joint,'command_interface',name='position')
        pos=ET.SubElement(joint,'state_interface',name='position')
        ET.SubElement(pos,'param',name='initial_value').text=str(meta['q_reference_rad'][i])
        vel=ET.SubElement(joint,'state_interface',name='velocity')
        ET.SubElement(vel,'param',name='initial_value').text='0.0'
    description={'robot_description':ET.tostring(urdf,encoding='unicode')}
    semantic={'robot_description_semantic':(root/'description/s5.srdf').read_text()}
    servo_kinematics={'robot_description_kinematics':{'arm':{'kinematics_solver':'kdl_kinematics_plugin/KDLKinematicsPlugin',
        'kinematics_solver_timeout':.005,'kinematics_solver_search_resolution':.005}}}
    # These belong to different processes/RobotModelLoader instances. Future
    # planning IK experiments may change only move_group's dictionary. KDL and
    # the current 5 ms IK timeout stay in Servo's existing 6 ms total budget.
    planning_kinematics=copy.deepcopy(servo_kinematics)
    limits={'robot_description_planning':joint_config}
    common=[description,semantic,limits]
    pipeline={'planning_pipelines':['ompl'],'default_planning_pipeline':'ompl',
        'ompl':{'planning_plugins':['ompl_interface/OMPLPlanner'],
            'request_adapters':['default_planning_request_adapters/ResolveConstraintFrames',
                'default_planning_request_adapters/ValidateWorkspaceBounds',
                'default_planning_request_adapters/CheckStartStateBounds',
                'default_planning_request_adapters/CheckStartStateCollision'],
            'response_adapters':['v3_moveit/PathRuckigRetiming',
                'default_planning_response_adapters/ValidateSolution'],
            'planner_configs':{'RRTConnectkConfigDefault':{'type':'geometric::RRTConnect','range':0.0}},
            'arm':{'planner_configs':['RRTConnectkConfigDefault'],'longest_valid_segment_fraction':.005}}}
    nodes=[Node(package='robot_state_publisher',executable='robot_state_publisher',parameters=[description,{'publish_frequency':125.0}],output='screen')]
    manager=Node(package='controller_manager',executable='ros2_control_node',
        parameters=[str(root/'config/controllers.yaml')],remappings=[('robot_description','/robot_description')],output='screen')
    nodes.append(manager)
    for name in ('joint_state_broadcaster','arm_controller'):
        args=[name,'--controller-manager-timeout','60']
        if faster and name=='arm_controller':
            overrides=[f'follow_tcp_mm_s:={speed}']
            for field,value in [('max_velocity',velocity),('max_acceleration',acceleration),('max_jerk',jerk)]:
                six=','.join([str(value)]*6)
                overrides.append(f'smooth_stop.{field}:=[{six}]')
            overrides.extend(f'constraints.joint_{i}.max_deceleration_on_cancel:={acceleration}' for i in range(1,7))
            args.append('--controller-ros-args=--ros-args -p '+' -p '.join(overrides))
        nodes.append(Node(package='controller_manager',executable='spawner',arguments=args,output='screen'))
    move_group=Node(package='v3_moveit',executable='v3_move_group',name='move_group',additional_env={'DEBUGINFOD_URLS':''},parameters=common+[planning_kinematics,pipeline,
        {'allow_trajectory_execution':False,'publish_robot_description_semantic':True,'follow_tcp_mm_s':speed,
         'disable_capabilities':'move_group/MoveGroupMoveAction move_group/MoveGroupExecuteTrajectoryAction',
         'publish_planning_scene':True,'publish_geometry_updates':True,'publish_state_updates':True,
         'publish_transforms_updates':True}],output='screen')
    # Upstream emits singularity warnings every Servo tick. Synchronous log sinks
    # can block the command loop; status codes/messages still publish at 125 Hz.
    # Keep errors from that logger and all adapter/controller fault reporting.
    servo=Node(package='v3_moveit',executable='v3_fixed_servo_node',name='servo_node',
        arguments=['--ros-args','--log-level','servo_node.moveit.ros.servo:=error',
                    '--log-level','moveit.ros.servo:=error'],
        parameters=common+[servo_kinematics,{'moveit_servo':servo_parameters,
            'singularity_method':singularity_method,'partitioned':task_config,
            'planning_group_name':'arm','update_period':.008,'runtime_mode':mode,
            'decision_diagnostics':bool(cfg.get('decision_diagnostics',True)),
            'velocity_tracking':velocity_tracking,'follow_tcp_mm_s':speed}],output='screen')
    supervisor=Node(package='v3_moveit',executable='supervisor',parameters=[{
        'auto_replan':bool(cfg['auto_replan']),'planning_interface_enabled':bool(cfg.get('planning_interface_enabled',False)),'follow_tcp_mm_s':speed,'planning_time':float(cfg['planning_time_s']),'mode':mode}],output='screen')
    nodes.extend([move_group,servo,supervisor,
        Node(package='v3_moveit',executable='scene_loader',parameters=[description,semantic,{'scene':cfg['scene'],'runtime_mode':mode,
            'planning_scene_scope':str(cfg.get('planning_scene_scope','physical_workcell'))}],output='screen'),
        Node(package='v3_moveit',executable='planning_readiness',parameters=[{
            'enabled':bool(cfg.get('planning_interface_enabled',False)),
            'search_budget_s':float(cfg['planning_time_s'])}],output='screen'),
        Node(package='v3_moveit',executable='quest_bridge',parameters=[{'bind':cfg['quest_bind'],
            'port':int(cfg['quest_port']),'basis':[float(x) for row in cfg['tracking_to_robot_basis'] for x in row]}],output='screen')])
    diagnostic_output=LaunchConfiguration('diagnostic_output',default='').perform(context)
    if diagnostic_output:
        nodes.append(Node(package='v3_moveit',executable='decision_recorder',parameters=[{'output':diagnostic_output}],output='screen'))
    if LaunchConfiguration('rviz').perform(context)=='true':
        nodes.append(Node(package='rviz2',executable='rviz2',arguments=['-d',str(root/'config/view.rviz')],parameters=common+[planning_kinematics],output='screen'))
    # 核心进程退出即退出整套控制；不留下一个继续执行旧计划的孤立控制器。
    for process in (manager,move_group,servo,supervisor):
        nodes.append(RegisterEventHandler(OnProcessExit(target_action=process,
            on_exit=[EmitEvent(event=Shutdown(reason='V3 core process exited'))])))
    nodes.append(LogInfo(msg=f"Servo collision checks ON; self proximity={servo_parameters['self_collision_proximity_threshold']} m, scene proximity={servo_parameters['scene_collision_proximity_threshold']} m, mode={mode}"))
    return nodes


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('mode',default_value='fake'),
        DeclareLaunchArgument('singularity_method',default_value='legacy'),
        DeclareLaunchArgument('singularity_config',default_value=''),
        DeclareLaunchArgument('strict_orientation',default_value='false'),
        DeclareLaunchArgument('follow_tcp_mm_s',default_value=str(MIN_TCP_MM_S)),
        DeclareLaunchArgument('payload_config',default_value=os.environ.get('V3_PAYLOAD_CONFIG','')),
        DeclareLaunchArgument('fake_self_collision_proximity_threshold',default_value=''),
        DeclareLaunchArgument('fake_velocity_tracking',default_value='false'),
        DeclareLaunchArgument('guarded_fake',default_value='false'),
        DeclareLaunchArgument('fake_feedback_lag_s',default_value='0.0'),
        DeclareLaunchArgument('guard_audit_path',default_value=''),DeclareLaunchArgument('guard_strict',default_value='true'),
        DeclareLaunchArgument('diagnostic_output',default_value=''),DeclareLaunchArgument('rviz',default_value='true'),DeclareLaunchArgument('runtime_config',default_value=''),OpaqueFunction(function=setup)])
