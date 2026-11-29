"""将资产中的场景送入 MoveIt，并通过读回核对实际已加载的对象。"""
import json
import time
import hashlib
import math
import xml.etree.ElementTree as ET
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile, DurabilityPolicy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Pose, Point
from shape_msgs.msg import SolidPrimitive, Mesh, MeshTriangle
from moveit_msgs.msg import CollisionObject, PlanningScene, PlanningSceneComponents
from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene
from std_msgs.msg import String
from rcl_interfaces.srv import GetParameters
from .scene_audit import audit_scene, model_sources


def mesh_message(path):
    # 场景障碍的源格式为 OBJ；URDF 连杆网格由 MoveIt/Assimp 读取。
    vertices=[]; triangles=[]
    for line in Path(path).read_text('utf8').splitlines():
        parts=line.split()
        if not parts: continue
        if parts[0]=='v': vertices.append(Point(x=float(parts[1]),y=float(parts[2]),z=float(parts[3])))
        elif parts[0]=='f':
            ids=[int(x.split('/')[0])-1 for x in parts[1:]]
            for i in range(1,len(ids)-1): triangles.append(MeshTriangle(vertex_indices=[ids[0],ids[i],ids[i+1]]))
    if not vertices or not triangles: raise ValueError('empty/unsupported scene mesh '+str(path))
    return Mesh(vertices=vertices,triangles=triangles)


class SceneLoader(Node):
    def __init__(self):
        super().__init__('scene_loader'); self.declare_parameter('scene','s5_only')
        self.root=Path(get_package_share_directory('v3_moveit'))
        self.scene_id=self.get_parameter('scene').value
        self.runtime_mode=self.declare_parameter('runtime_mode','fake').value
        self.planning_scope=self.declare_parameter('planning_scene_scope','physical_workcell').value
        if self.planning_scope not in ('physical_workcell','declared_simulation'):
            raise ValueError('unknown planning scene scope')
        if self.planning_scope=='declared_simulation' and self.runtime_mode!='fake':
            raise ValueError('declared simulation scope is never permitted on hardware')
        self.objects=json.loads((self.root/'config/scenes.json').read_text())[self.scene_id]
        self.coverage=json.loads((self.root/'config/scene_coverage.json').read_text()).get(self.scene_id,{})
        self.urdf=self.declare_parameter('robot_description','').value
        self.srdf=self.declare_parameter('robot_description_semantic','').value
        self.model=model_sources(self.urdf,self.srdf,self.root)
        self.model_match=False;self.model_pending=None;self.model_request_at=-math.inf
        self.parameters=self.create_client(GetParameters,'/move_group/get_parameters')
        self.apply=self.create_client(ApplyPlanningScene,'/apply_planning_scene')
        self.get=self.create_client(GetPlanningScene,'/get_planning_scene')
        self.ready=self.create_publisher(String,'/v3/scene_ready',QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.audit=self.create_publisher(String,'/v3/scene_audit',QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.pending=None; self.applied=False; self.confirmed=False
        self.requested_at=-float('inf');self.observed_at=-float('inf');self.report=None
        self.expected=self.scene()
        self.provenance=self.resource_provenance()
        self.create_timer(.2,self.tick)

    def scene(self):
        scene=PlanningScene(); scene.is_diff=True
        for obj in self.objects:
            co=CollisionObject(); co.header.frame_id='world'; co.id=obj['id']; co.operation=CollisionObject.ADD
            co.pose.orientation.w=1.
            pose=Pose(); pose.position.x,pose.position.y,pose.position.z=obj['xyz']
            pose.orientation.x,pose.orientation.y,pose.orientation.z,pose.orientation.w=obj['xyzw']
            geom=ET.fromstring(obj['geometry'])[0]
            if geom.tag=='mesh':
                rel=geom.get('filename').replace('package://v3_moveit/','')
                mesh=mesh_message(self.root/rel)
                scale=list(map(float,geom.get('scale','1 1 1').split()))
                if len(scale)!=3 or any(not math.isfinite(s) or s<=0 for s in scale):
                    raise ValueError('invalid source mesh scale')
                for vertex in mesh.vertices:
                    vertex.x*=scale[0];vertex.y*=scale[1];vertex.z*=scale[2]
                co.meshes=[mesh]; co.mesh_poses=[pose]
            else:
                p=SolidPrimitive()
                if geom.tag=='box': p.type=p.BOX; p.dimensions=list(map(float,geom.get('size').split()))
                elif geom.tag=='sphere': p.type=p.SPHERE; p.dimensions=[float(geom.get('radius'))]
                elif geom.tag=='cylinder': p.type=p.CYLINDER; p.dimensions=[float(geom.get('length')),float(geom.get('radius'))]
                else: raise ValueError('unsupported primitive')
                co.primitives=[p];co.primitive_poses=[pose]
            scene.world.collision_objects.append(co)
        return scene

    def tick(self):
        now=time.monotonic()
        if self.model_pending is not None and self.model_pending.done():
            try:
                values=self.model_pending.result().values
                self.model_match=(len(values)==2 and values[0].string_value==self.urdf and values[1].string_value==self.srdf)
            except Exception:self.model_match=False
            self.model_pending=None
        if self.model_pending is not None and now-self.model_request_at>2.:
            self.model_pending.cancel();self.model_pending=None;self.model_match=False
        if self.model_pending is None and now-self.model_request_at>5. and self.parameters.service_is_ready():
            self.model_pending=self.parameters.call_async(GetParameters.Request(names=['robot_description','robot_description_semantic']))
            self.model_request_at=now
        if self.pending is not None:
            if not self.pending.done() and now-self.requested_at>.8:
                self.pending.cancel();self.pending=None;self.confirmed=False
                self.report=dict(consistency='unverifiable',consistent=False,planning_qualified=False,
                    completeness='incomplete',coverage=self.coverage,findings=[dict(status='stale',detail='planner readback timeout')])
            elif self.pending.done():
                try:
                    reply=self.pending.result()
                    if not self.applied:self.applied=bool(reply.success)
                    else:
                        self.report=audit_scene(self.expected,reply.scene,self.model,self.coverage,
                            model_parameters_match=self.model_match)
                        from .supervisor import SceneEnvironment
                        environment=SceneEnvironment();environment.update(reply.scene)
                        self.report['environment_signature']=environment.signature
                        self.report['physical_scene_qualified']=self.report['planning_qualified']
                        self.report['planning_scope']=self.planning_scope
                        # This explicitly describes a synthetic, closed-world
                        # experiment. It is not evidence of workcell coverage.
                        if self.planning_scope=='declared_simulation':
                            self.report['planning_qualified']=(self.report['consistent'] and self.model_match
                                and not self.report['unexpected_world'] and not reply.scene.world.octomap.octomap.data)
                            self.report['simulation_scope']={
                                'world_objects':sorted(obj['id'] for obj in self.objects),
                                'robot':'configured URDF/SRDF including fixed tool geometry',
                                'absent':'unmodeled table, second arm and finger articulation are not part of this synthetic test',
                                'hardware_allowed':False}
                        self.report['resource_provenance']=self.provenance
                        # Request-start age bounds service transit/queue delay; a
                        # late response cannot make old state look freshly sampled.
                        self.observed_at=self.requested_at
                        self.confirmed=self.report['consistent'] and now-self.observed_at<.8
                except Exception as exc:
                    self.confirmed=False
                    self.report=dict(consistency='unverifiable',consistent=False,planning_qualified=False,
                        completeness='incomplete',coverage=self.coverage,findings=[dict(status='unverifiable',detail='readback failed: '+str(exc))])
                self.pending=None
        fresh=0<=now-self.observed_at<.8
        if not fresh:self.confirmed=False
        if self.report is not None:
            self.report.update(observed_monotonic=self.observed_at if self.observed_at>0 else None,
                fresh=fresh,freshness='fresh' if fresh else 'stale',
                dynamic_state='checked separately by planning readiness from joint feedback')
            self.audit.publish(String(data=json.dumps(self.report,allow_nan=False)))
        self.ready.publish(String(data=json.dumps(dict(ready=self.confirmed,scene=self.scene_id,
            objects=len(self.objects),consistency_only=True,planning_qualified=bool(self.report and fresh and self.report.get('planning_qualified'))))))
        if self.pending is not None:return
        if not self.apply.service_is_ready() or not self.get.service_is_ready(): return
        if not self.applied:
            request=ApplyPlanningScene.Request();request.scene=self.expected;self.pending=self.apply.call_async(request)
        else:
            request=GetPlanningScene.Request();request.components.components=(PlanningSceneComponents.SCENE_SETTINGS |
                PlanningSceneComponents.ROBOT_STATE | PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS |
                PlanningSceneComponents.WORLD_OBJECT_GEOMETRY | PlanningSceneComponents.TRANSFORMS |
                PlanningSceneComponents.ALLOWED_COLLISION_MATRIX | PlanningSceneComponents.LINK_PADDING_AND_SCALING |
                PlanningSceneComponents.OCTOMAP)
            self.pending=self.get.call_async(request)
        self.requested_at=now

    def resource_provenance(self):
        records=[]
        for obj in self.objects:
            geom=ET.fromstring(obj['geometry'])[0]
            record=dict(id=obj['id'],owner='world',geometry_xml=obj['geometry'])
            if geom.tag=='mesh':
                path=self.root/geom.get('filename').replace('package://v3_moveit/','')
                record.update(resource_uri=geom.get('filename'),source_sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
                    source_scale=geom.get('scale','1 1 1'),readback='expanded vertices and triangles')
            records.append(record)
        return records


def main():
    from .observer_runtime import run_observer
    run_observer(SceneLoader)
