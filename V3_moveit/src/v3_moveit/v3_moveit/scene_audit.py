"""Audit planner readback, not the loader's cached object names.

Readback contains expanded mesh vertices/triangles, not resource URI or scale.
The source manifest supplies those separately. Numeric tolerances here cover
serialization (1 micrometre / 1 microradian), never physical calibration.
"""
import hashlib
import json
import xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from rosidl_runtime_py.convert import message_to_ordereddict

GEOMETRY_TOLERANCE=1e-6
POSE_TOLERANCE=1e-6


def digest(value):
    return hashlib.sha256(json.dumps(value,sort_keys=True,separators=(',',':'),allow_nan=False).encode()).hexdigest()


def pose_matrix(pose):
    p=pose.position;q=pose.orientation
    translation=np.array([p.x,p.y,p.z]);quat=np.array([q.x,q.y,q.z,q.w])
    if not np.isfinite(translation).all() or not np.isfinite(quat).all() or abs(np.linalg.norm(quat)-1)>1e-6:
        raise ValueError('nonfinite pose or non-unit quaternion')
    matrix=np.eye(4);matrix[:3,3]=translation;matrix[:3,:3]=Rotation.from_quat(quat).as_matrix()
    return matrix


def same_pose(a,b):
    return (np.linalg.norm(a[:3,3]-b[:3,3])<=POSE_TOLERANCE and
            Rotation.from_matrix(a[:3,:3] @ b[:3,:3].T).magnitude()<=POSE_TOLERANCE)


def scene_transforms(scene):
    """MoveIt fixed transforms map header source -> child model frame."""
    result={'world':np.eye(4)}
    pending=list(scene.fixed_frame_transforms)
    for _ in range(len(pending)+1):
        rest=[]
        for item in pending:
            if item.child_frame_id not in result:rest.append(item);continue
            t=item.transform
            from geometry_msgs.msg import Pose
            from geometry_msgs.msg import Point
            p=Pose(position=Point(x=t.translation.x,y=t.translation.y,z=t.translation.z),orientation=t.rotation)
            result[item.header.frame_id]=result[item.child_frame_id] @ pose_matrix(p)
        if len(rest)==len(pending):break
        pending=rest
    return result


def object_data(obj,transforms):
    if obj.header.frame_id not in transforms:raise LookupError('TF unavailable: '+obj.header.frame_id)
    base=transforms[obj.header.frame_id] @ pose_matrix(obj.pose)
    shapes=[]
    for geometries,poses,kind in ((obj.primitives,obj.primitive_poses,'primitive'),
            (obj.meshes,obj.mesh_poses,'mesh'),(obj.planes,obj.plane_poses,'plane')):
        if len(geometries)!=len(poses):raise ValueError('geometry/pose count differs')
        for geom,pose in zip(geometries,poses):
            shapes.append(dict(kind=kind,geometry=message_to_ordereddict(geom),pose=(base @ pose_matrix(pose)).tolist()))
    if not shapes:raise ValueError('no expanded collision geometry')
    if len(obj.subframe_names)!=len(obj.subframe_poses):raise ValueError('subframe count differs')
    return dict(shapes=shapes,subframes={name:(base @ pose_matrix(p)).tolist()
        for name,p in zip(obj.subframe_names,obj.subframe_poses)})


def numeric_equal(a,b):
    if isinstance(a,dict):return isinstance(b,dict) and a.keys()==b.keys() and all(numeric_equal(v,b[k]) for k,v in a.items())
    if isinstance(a,(tuple,list)):
        return isinstance(b,(tuple,list)) and len(a)==len(b) and all(numeric_equal(x,y) for x,y in zip(a,b))
    if isinstance(a,float) or isinstance(b,float):
        return bool(np.isfinite(a) and np.isfinite(b) and abs(a-b)<=GEOMETRY_TOLERANCE)
    return a==b


def compare_object(expected,actual,transforms):
    a=object_data(expected,transforms);b=object_data(actual,transforms)
    if len(a['shapes'])!=len(b['shapes']):return 'geometry count'
    for x,y in zip(a['shapes'],b['shapes']):
        if x['kind']!=y['kind'] or not numeric_equal(x['geometry'],y['geometry']):return 'expanded geometry'
        if not same_pose(np.array(x['pose']),np.array(y['pose'])):return 'shape pose'
    if a['subframes'].keys()!=b['subframes'].keys():return 'subframe names'
    if any(not same_pose(np.array(v),np.array(b['subframes'][k])) for k,v in a['subframes'].items()):return 'subframe pose'
    return None


def model_sources(urdf,srdf,root):
    robot=ET.fromstring(urdf);semantic=ET.fromstring(srdf)
    links={x.get('name'):len(x.findall('collision')) for x in robot.findall('link')}
    resources=[]
    for mesh in robot.findall('.//collision/geometry/mesh'):
        uri=mesh.get('filename');path=Path(root)/uri.removeprefix('package://v3_moveit/')
        resources.append(dict(uri=uri,scale=mesh.get('scale','1 1 1'),
            sha256=hashlib.sha256(path.read_bytes()).hexdigest() if path.is_file() else None))
    return dict(name=robot.get('name'),urdf_sha256=hashlib.sha256(urdf.encode()).hexdigest(),
        srdf_sha256=hashlib.sha256(srdf.encode()).hexdigest(),collision_counts=links,resources=resources,
        disabled_pairs=sorted(sorted((x.get('link1'),x.get('link2'))) for x in semantic.findall('disable_collisions')))


def audit_scene(expected,actual,model,coverage,*,model_parameters_match=False):
    findings=[]
    def issue(status,obj,detail):findings.append(dict(status=status,object=obj,detail=detail))
    try:transforms=scene_transforms(actual)
    except (ValueError,TypeError) as exc:
        transforms={'world':np.eye(4)};issue('unverifiable','TF',str(exc))
    world={x.id:x for x in actual.world.collision_objects}
    attached={x.object.id:x for x in actual.robot_state.attached_collision_objects}
    if len(world)!=len(actual.world.collision_objects) or len(attached)!=len(actual.robot_state.attached_collision_objects):
        issue('mismatch','ownership','duplicate object IDs')
    robot_links=model['collision_counts']
    expected_world={x.id:x for x in expected.world.collision_objects}
    expected_attached={x.object.id:x for x in expected.robot_state.attached_collision_objects}
    for name,obj in expected_world.items():
        if name in attached or name in robot_links:issue('mismatch',name,'expected world ownership')
        if name not in world:issue('missing',name,'world object absent');continue
        try:
            reason=compare_object(obj,world[name],transforms)
            if reason:issue('mismatch',name,reason)
        except LookupError as exc:issue('unverifiable',name,str(exc))
        except (ValueError,TypeError) as exc:issue('mismatch',name,str(exc))
    for name,item in expected_attached.items():
        other=attached.get(name)
        if other is None:issue('missing',name,'attached object absent');continue
        if name in world or item.link_name!=other.link_name or set(item.touch_links)!=set(other.touch_links):
            issue('mismatch',name,'attachment link, ownership or touch_links')
        # Attached shapes are compared in their shared link frame. No invented
        # world pose from an unverified or missing joint/TF observation.
        try:
            reason=compare_object(item.object,other.object,{item.link_name:np.eye(4),**transforms})
            if reason:issue('mismatch',name,reason)
        except (LookupError,ValueError,TypeError) as exc:issue('unverifiable',name,str(exc))
    for name,item in attached.items():
        if name in world or name in robot_links:issue('mismatch',name,'duplicate world/attached/robot ownership')
        if item.link_name not in robot_links or any(n not in robot_links for n in item.touch_links):
            issue('mismatch',name,'unknown attachment/touch link')
        if name not in expected_attached:issue('unverifiable',name,'unconfigured attached object')
    acm=actual.allowed_collision_matrix;names=list(acm.entry_names)
    disabled={tuple(x) for x in model['disabled_pairs']};allowed=[]
    if len(names)!=len(set(names)) or len(acm.entry_values)!=len(names) or any(len(x.enabled)!=len(names) for x in acm.entry_values):
        issue('mismatch','ACM','malformed matrix')
    else:
        for i,a in enumerate(names):
            for j,b in enumerate(names):
                value=acm.entry_values[i].enabled[j]
                if value!=acm.entry_values[j].enabled[i]:issue('mismatch','ACM','asymmetric matrix')
                if i>=j:continue
                pair=tuple(sorted((a,b)))
                if value:
                    allowed.append(pair)
                    # MoveIt may disable links without collision geometry.
                    automatic=(a in robot_links and robot_links[a]==0) or (b in robot_links and robot_links[b]==0)
                    if pair not in disabled and not automatic:issue('mismatch','ACM',f'unconfigured allowed pair {pair}')
                elif pair in disabled:issue('mismatch','ACM',f'SRDF allowed pair was changed {pair}')
        for pair in disabled-set(allowed):
            if all(name in robot_links and robot_links[name]>0 for name in pair):
                issue('mismatch','ACM',f'SRDF pair absent from planner matrix {pair}')
    if len(acm.default_entry_names)!=len(acm.default_entry_values):issue('mismatch','ACM','default entry size')
    for name,enabled in zip(acm.default_entry_names,acm.default_entry_values):
        if enabled:issue('mismatch','ACM',f'unconfigured default allow {name}')
    for item in actual.link_padding:
        if abs(item.padding)>GEOMETRY_TOLERANCE:issue('mismatch',item.link_name,'unconfigured collision padding')
    for item in actual.link_scale:
        if abs(item.scale-1)>GEOMETRY_TOLERANCE:issue('mismatch',item.link_name,'unconfigured collision scale')
    if actual.robot_model_name!=model['name']:issue('mismatch','robot_model','planner robot model name differs')
    # Hash canonical expanded geometry and rotation matrices, not header stamps,
    # joint samples or quaternion signs. Separate state freshness below.
    canonical_world={}
    for name,obj in world.items():
        try:canonical_world[name]=object_data(obj,transforms)
        except (LookupError,ValueError):canonical_world[name]={'unverifiable':True}
    canonical_attached={}
    for name,item in attached.items():
        try:data=object_data(item.object,{item.link_name:np.eye(4),**transforms})
        except (LookupError,ValueError):data={'unverifiable':True}
        canonical_attached[name]=dict(link=item.link_name,touch_links=sorted(item.touch_links),object=data)
    structural=dict(world=canonical_world,attached=canonical_attached,allowed=sorted(allowed),
        defaults=sorted(zip(acm.default_entry_names,acm.default_entry_values)),
        padding=sorted((x.link_name,x.padding) for x in actual.link_padding),
        scale=sorted((x.link_name,x.scale) for x in actual.link_scale),model=model['urdf_sha256'],
        octomap=message_to_ordereddict(actual.world.octomap.octomap))
    # Configuration round-trip consistency and experimental completeness are
    # independent. A floor-only scene is never promoted to a complete workcell.
    complete=bool(coverage) and all(x.get('status')=='verified' for x in coverage.values())
    consistent=not findings
    return dict(schema=1,source='/get_planning_scene (move_group)',consistency='consistent' if consistent else 'failed',
        consistent=consistent,findings=findings,completeness='complete' if complete else 'incomplete',coverage=coverage,
        revision=digest(structural),world_ids=sorted(world),attached_ids=sorted(attached),
        unexpected_world=sorted(set(world)-set(expected_world)),allowed_pairs=sorted(allowed),
        geometry_tolerance_m=GEOMETRY_TOLERANCE,pose_tolerance_rad=POSE_TOLERANCE,
        tolerance_basis='serialization only; not physical calibration',
        robot_model=dict(parameter_match=model_parameters_match,source=model,
            expanded_readback='unavailable: GetPlanningScene does not serialize RobotModel link geometry'),
        planning_qualified=consistent and complete and model_parameters_match,
        physical_acceptance=False)
