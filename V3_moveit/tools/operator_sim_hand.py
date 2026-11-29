"""DH116 的空载位置仿真，供桌面和头显共用。

这里复用实机的动作时间轴和配置速度，不模拟接触、触觉、电流或电机动力学。
因此输出明确标记 simulation；它不能作为实机反馈或实机验收证据。
"""
import math
from grasp_profiles import MAX_SPEED, action_settings, targets
from operator_hand import display_joint_positions

JOINT_NAMES = tuple(display_joint_positions([0]*6)['joint_names'])
FRESH = .08


class SimulatedHand:
    def __init__(self):
        self.session = None
        self.phase = 0.
        self.previous = None
        self.values = [0]*6
        self.positions = [0.]*6

    def update(self, policy, profile, now, session):
        if session != self.session:
            self.session = session
            self.phase = 0.
            self.previous = None
            self.values = [0]*6
            self.positions = [0.]*6
        # 实机 Trigger 必须能够完全张开到 0。仿真保留同一条件，避免
        # 编辑器中一个实机不允许的方案在虚拟手上看起来仍能正常工作。
        profile_error = '抓握方案的六轴展开下限必须均为 0' if any(profile['open']) else ''
        valid = policy.valid(now) and not profile_error
        requested = targets(profile, self.phase)
        if valid:
            action = action_settings(profile)
            # 扳机决定时间轴的终点；猛扣也要走过各手指设置的开始时间。
            # 完全松开时立即请求张开，但显示姿态仍按开手速度逐步移动。
            elapsed = max(0., min(.08, now-self.previous)) if self.previous is not None else 0.
            step = elapsed * 1000 / action['duration_ms']
            self.phase = 0. if policy.trigger == 0 else self.phase + max(-step, min(policy.trigger-self.phase, step))
            requested = targets(profile, self.phase)
            for axis, target in enumerate(requested):
                position = self.positions[axis]
                percent = action['close_percent'] if target >= position else action['open_percent']
                distance = elapsed * MAX_SPEED * percent / 100
                self.positions[axis] += max(-distance, min(target-position, distance))
            # 浮点累计实际步长，最后才转为编码器当量；低速不会被逐帧取整卡住。
            self.values = [math.floor(value+.5) for value in self.positions]
            self.previous = now
        else:
            # 失鲜保持最后姿态，恢复仍由 TriggerInput 要求先松扳机。
            self.previous = None
        return dict(schema=1, source='simulation', mode='fake', session_started=session,
                    updated=now, input_received=policy.received, active=bool(valid),
                    detail=profile_error or policy.detail(now), trigger=policy.trigger,
                    input_sequence=policy.sequence, input_session=policy.relay_session,
                    phase=self.phase, target_values=requested, values=list(self.values),
                    **display_joint_positions(self.values))


def current_simulated_hand(data, scene, now):
    """Both display consumers require the current explicit fake session."""
    if not isinstance(data, dict) or scene.get('mode') != 'fake':
        return None
    def fresh(key, limit):
        stamp = data.get(key)
        return type(stamp) in (int, float) and math.isfinite(stamp) and 0 <= now-stamp < limit
    session = data.get('session_started')
    if (data.get('source') != 'simulation' or data.get('mode') != 'fake' or data.get('active') is not True or
            type(session) not in (int, float) or not math.isfinite(session) or session <= 0 or
            session != scene.get('target_session_started') or not fresh('updated', .15) or not fresh('input_received', FRESH) or
            data.get('joint_names') != list(JOINT_NAMES)):
        return None
    positions = data.get('position')
    if not isinstance(positions, list) or len(positions) != len(JOINT_NAMES) or any(
            type(v) not in (int, float) or not math.isfinite(v) for v in positions):
        return None
    return data
