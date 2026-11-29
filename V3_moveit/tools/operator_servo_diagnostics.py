"""Read-only evidence for MoveIt Servo protection in the operator workbench."""
import math
import xml.etree.ElementTree as ET

import numpy as np
try:
    import PyKDL as kdl
except ImportError:
    kdl = None

from operator_target import finite_vector
from operator_xr.model import origin, vector


JOINT_NAMES = tuple(f'joint_{i}' for i in range(1, 7))
SERVO_PROTECTIONS = {
    1: ('singularity_approach', '接近奇异位形减速', '接近奇异位形，Servo 正在限制速度。'),
    2: ('singularity_halt', '奇异保护停机', 'Servo 已将笛卡尔跟随速度降为零。'),
    3: ('singularity_leaving', '离开奇异区减速', '正在离开奇异区域，Servo 仍限制速度。'),
    4: ('collision_proximity', '碰撞接近减速', 'Servo 报告模型间距进入碰撞减速范围。'),
    5: ('collision_halt', '碰撞保护停机', 'Servo 已停止跟随。请检查机械臂与场景的间距。'),
    6: ('joint_bound', '关节限位停机', 'Servo 检测到关节位置达到保护边界。'),
}


class TcpJacobian:
    """The running URDF includes the cabinet tool transform used by Servo."""

    def __init__(self, description):
        if kdl is None:
            raise ValueError('python3-pykdl is unavailable')
        robot = ET.fromstring(description)
        parents = {j.find('child').attrib['link']: j for j in robot.findall('joint')}
        path = []
        link = 'tcp'
        while link != 'base_link':
            joint = parents.get(link)
            if joint is None or joint in path:
                raise ValueError('TCP chain does not reach base_link')
            path.append(joint)
            link = joint.find('parent').attrib['link']

        self.chain = kdl.Chain()
        names = []
        for joint in reversed(path):
            name = joint.attrib['name']
            offset = origin(joint.find('origin'))
            frame = kdl.Frame(kdl.Rotation.RPY(*offset['rpy']), kdl.Vector(*offset['xyz']))
            if joint.get('type') == 'fixed':
                axis_joint = kdl.Joint(name, kdl.Joint.Fixed)
            elif joint.get('type') == 'revolute':
                axis_element = joint.find('axis')
                axis = kdl.Vector(*vector(axis_element.get('xyz') if axis_element is not None else None, 3, [1, 0, 0]))
                if axis.Norm() == 0:
                    raise ValueError('Invalid revolute joint axis')
                axis_joint = kdl.Joint(name, frame.p, frame.M * axis, kdl.Joint.RotAxis)
                names.append(name)
            else:
                raise ValueError('Unsupported TCP chain joint')
            self.chain.addSegment(kdl.Segment(joint.find('child').attrib['link'], axis_joint, frame))
        if tuple(names) != JOINT_NAMES:
            raise ValueError('TCP chain does not match the six Servo joints')
        self.solver = kdl.ChainJntToJacSolver(self.chain)

    def condition(self, positions):
        q = kdl.JntArray(6)
        for i, value in enumerate(positions):
            q[i] = value
        jac = kdl.Jacobian(6)
        if self.solver.JntToJac(q, jac) < 0:
            return None
        matrix = [[jac[row, col] for col in range(6)] for row in range(6)]
        singular = np.linalg.svd(matrix, compute_uv=False)
        return float(singular[0] / singular[-1]) if singular[-1] > 0 else math.inf


def command_anchor(msg, now_ns):
    """Recover the exact q at entry to the last fixed Servo interval, before Ruckig."""
    if not msg.points or tuple(msg.joint_names) != JOINT_NAMES:
        return None
    def ns(stamp):
        return stamp.sec * 1_000_000_000 + stamp.nanosec
    # The adapter appends one 8 ms interval to its immutable rolling window.
    # Interior braking knots mean the penultimate point need not be its start.
    start = ns(msg.points[-1].time_from_start) - 8_000_000
    stamp = ns(msg.header.stamp) + start
    if not -80_000_000 < now_ns - stamp < 80_000_000:
        return None
    for point in reversed(msg.points):
        if ns(point.time_from_start) == start:
            positions = list(point.positions)
            if finite_vector(positions, 6):
                return stamp, positions
            break
    return None


def protection(phase, code, condition, hard_stop, slowdown=None):
    if phase != 'following' or code not in SERVO_PROTECTIONS:
        return None
    reason, title, detail = SERVO_PROTECTIONS[code]
    # In MoveIt 2.12.4 collision proximity can overwrite the singularity status
    # after its zero multiplier was applied. Never replace another hard stop.
    if code == 4 and condition is not None and hard_stop is not None:
        if condition >= hard_stop:
            reason, title, detail = 'singularity_halt', '奇异保护停机', 'Servo 同时报碰撞接近减速。'
        elif slowdown is not None and condition > slowdown:
            reason, title = 'singularity_slowdown', '奇异区跟随减速'
            detail = f'减速线 {slowdown:g}。Servo 同时报碰撞接近减速。'
    if reason.startswith('singularity') and condition is not None and hard_stop is not None:
        value = f'{condition:.2f}' if math.isfinite(condition) else '∞'
        detail = f'指令姿态条件数 {value}，硬停线 {hard_stop:g}。' + detail
    return dict(reason=reason, title=title, detail=detail,
                halt=reason in ('singularity_halt', 'collision_halt', 'joint_bound'))


def governor_protection(phase, code, data):
    """Interpret fresh governor evidence without masking collision/limit faults."""
    if phase!='following' or code in (-1,2,5,6) or not isinstance(data,dict):return None
    if data.get('singularity_method') in ('partitioned','partitioned_tr'):
        state=data.get('task_state')
        messages={
            'task_infeasible': ('partitioned_infeasible','需要调整构型或规划' if data.get('needs_configuration_or_planning') else '任务暂不可执行',
                str(data.get('task_reason','未知任务限制')),True),
            'orientation_limited': ('partitioned_orientation','姿态受限，优先跟随位置',
                '仅放宽有效旋转雅可比的低优先级方向；黄色球仍是原始请求。',False),
            'recovering': ('partitioned_recovering','正在平滑恢复姿态',
                '在原始目标的姿态容差内限速恢复；松开 Grip 即制动。',False),
        }
        if state in messages:
            reason,title,detail,halt=messages[state]
            return dict(reason=reason,title=title,detail=detail,halt=halt)
        # Do not reinterpret full condition numbers as a singular halt in the
        # five-dimensional mode. Collision/limit status remains independent.
        if state=='normal_tracking' and code==4:
            return protection(phase,code,None,None)
        if state=='normal_tracking' and code==0 and not data.get('limited'):
            return dict(reason='partitioned_normal',title='正常完整位姿跟随',
                        detail='位置、两个旋转分量及低优先级旋转均可跟随。',halt=False)
    if data.get('recovering') is True:
        return dict(reason='singularity_recovery',title='奇异区低速脱离',
                    detail='仅跟随改善姿态的手柄方向；松开 Grip 即制动。',halt=False)
    if data.get('singular_limited') is True:
        return dict(reason='singularity_slowdown',title='奇异区提前减速',
                    detail='已限制目标积累，请将手柄移向能够脱离的方向。',halt=False)
    if data.get('joint_limited') is True:
        return dict(reason='joint_limit_slowdown',title='关节行程提前减速',
                    detail='已保留停车距离，请向相反方向移动手柄。',halt=False)
    scale=data.get('scale')
    if type(scale) in (int,float) and math.isfinite(scale) and 0<=scale<.95:
        error=data.get('tracking_error_rad')
        if type(error) not in (int,float) or not math.isfinite(error):return None
        if error<math.radians(1.5):
            return dict(reason='stopping_margin_slowdown',title='制动余量减速',
                        detail='正在为指令延迟和停车保留余量，当前跟随误差 '+str(round(math.degrees(error),2))+'°。',halt=False)
        return dict(reason='following_error_slowdown',title='跟随误差提前减速',
                    detail='正在等待实际关节跟上，目标推进比例 '+str(round(scale*100))+'%。',halt=False)
    return None
