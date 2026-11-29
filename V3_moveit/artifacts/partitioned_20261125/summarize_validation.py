#!/usr/bin/env python3
"""Summarize already recorded native evidence; does not run or authorize motion."""
import csv
import json
import math
from collections import Counter
from pathlib import Path

ROOT = Path(__file__).resolve().parent
RUN = ROOT / 'native_final_verified'


def rows(path):
    with path.open() as stream:
        return list(csv.DictReader(stream))


def percentile(values, fraction):
    values = sorted(values)
    return values[min(len(values) - 1, int(fraction * (len(values) - 1)))]


summary = {
    'production_scope': 'fake opt-in; default legacy; hardware forbidden for new methods',
    'offline_passed': True,
    'release_build_passed': True,
    'full_ros_integration_passed': False,
    'hardware_tested': False,
    'blocking_evidence': ['verify_ros_attempt.json', 'ros_partitioned_attempt.log'],
    'comparison_scope': 'Native MoveIt/FCL, Ruckig, governors and Guard. A_policy uses legacy direction/stop policy with differential SVD IK; it is NOT full legacy KDL/Servo/DDS.',
    'native_scope_limits': [
        'Synthetic signals except separately identified recorded target/q snapshots.',
        'Queue delay is 32 ms; not a model of cabinet filtering, physical inertia or friction.',
        'Native cycle timing is not ROS callback timing; the native loop records, but does not abort on, a 6 ms overrun.',
        'Demand pause/resume is not a ROS Grip, stale-input or planning handoff acceptance test.',
        'Timing is evaluated separately from functional completion, including expected infeasible tasks.',
    ],
    'fixed_acceptance': json.loads((ROOT / 'extended_cases_contract.json').read_text())['acceptance'],
    'metric_definitions': {
        'longest_stall_s': 'Position-only: commanded TCP translation per tick <0.5 micrometers while measured position error >2 mm; does not measure pure orientation stalls.',
        'recovery_duration_s': 'First recovering flag to subsequent inactive flag while following the declared moving input; not recovery time after a stationary step.',
        'dynamics': 'Command nodes including retained sub-cycle knots; Guard also independently checks fixed-grid divided differences. Not a physical measurement.',
    },
    'methods': {},
    'cases': [],
}
cycles = {}
comparison = rows(RUN / 'comparison.csv')
assert len(comparison) == 42, 'Incomplete 14-case three-method comparison'
for row in comparison:
    result = {}
    for key, value in row.items():
        if key in ('case', 'method', 'failure'):
            result[key] = value
        else:
            result[key] = float(value)
    trace = rows(RUN / f"{row['case']}_{row['method']}.csv")
    cycles.setdefault(row['method'], []).extend(float(r['cycle_us']) for r in trace)
    result['max_weak_error_rad'] = max(abs(float(r['weak_error'])) for r in trace)
    result['max_full_condition'] = max(float(r['condition']) for r in trace)
    result['recovery_started_s'] = None
    result['recovery_ended_s'] = None
    result['recovery_duration_s'] = None
    for item in trace:
        if result['recovery_started_s'] is None and item['recovering'] == '1':
            result['recovery_started_s'] = float(item['t'])
        if result['recovery_started_s'] is not None and item['active'] == '0':
            result['recovery_ended_s'] = float(item['t'])
            result['recovery_duration_s'] = float(item['t']) - result['recovery_started_s']
            break
    result['final_active'] = trace[-1]['active'] == '1'
    result['final_recovering'] = trace[-1]['recovering'] == '1'
    summary['cases'].append(result)
for method, times in cycles.items():
    cases = [case for case in summary['cases'] if case['method'] == method]
    summary['methods'][method] = {
        'tasks_completed': sum(bool(case['complete']) for case in cases),
        'tasks_total_including_infeasible_inputs': len(cases),
        'native_exceptions': [case['failure'] for case in cases if case['failure']],
        'native_loop_p95_ms': percentile(times, .95) / 1000,
        'native_loop_p99_ms': percentile(times, .99) / 1000,
        'native_loop_max_ms': max(times) / 1000,
        'over_6ms': sum(time > 6000 for time in times),
        'max_velocity_rad_s': max(case['max_velocity'] for case in cases),
        'max_acceleration_rad_s2': max(case['max_acceleration'] for case in cases),
        'max_jerk_rad_s3': max(case['max_jerk'] for case in cases),
        'max_q_continuity_rad': max(case['max_q_continuity_rad'] for case in cases),
        'max_v_continuity_rad_s': max(case['max_v_continuity_rad_s'] for case in cases),
        'max_a_continuity_rad_s2': max(case['max_a_continuity_rad_s2'] for case in cases),
    }
snapshots = rows(ROOT / 'native_final/snapshot_probe.csv')
source = json.loads((ROOT / 'recorded_snapshots.json').read_text())
stamps = [row['monotonic'] for row in source['rows']]
gaps = [b - a for a, b in zip(stamps, stamps[1:])]
summary['recorded_snapshots'] = {
    'scope': source['source_kind'],
    'source': source['source'],
    'count': len(source['rows']),
    'record_gap_median_s': percentile(gaps, .5),
    'record_gap_max_s': max(gaps),
    'static_outcomes': {
        method: dict(Counter(row['static_reason'] for row in snapshots if row['method'] == method))
        for method in ('B', 'C')
    },
    'last_snapshot': snapshots[-1],
    'meaning': 'A static admission is not final-motion acceptance; velocities, identities and missing frames are not reconstructed.',
}
parts = dict(part.split('=') for part in (RUN / 'tr_ablation.txt').read_text().split())
summary['tr_directional_ablation'] = {key: float(value) for key, value in parts.items()}
summary['tr_directional_ablation']['inward_reduction_fraction'] = 1 - float(parts['C_dm']) / float(parts['B_dm'])
summary['production_source_binding'] = json.loads((ROOT / 'verified_source_binding.json').read_text())
(ROOT / 'validation_summary.json').write_text(json.dumps(summary, indent=2, ensure_ascii=False) + '\n')

lines = ['# 原生仿真定量对照', '',
         '完整范围与限制见 `validation_summary.json` 和工程交接。A_policy 不是完整旧版 ROS/KDL 基线。', '',
         '| 场景 | A_policy 完成 / 末端位置误差 mm | B 完成 / 末端位置误差 mm | C 完成 / 末端位置误差 mm | C 最大姿态误差 ° | C 最大弱轴误差 ° | C 最长位置停滞 s |',
         '|---|---|---|---|---:|---:|---:|']
for name in dict.fromkeys(row['case'] for row in summary['cases']):
    found = {r['method']: r for r in summary['cases'] if r['case'] == name}
    cells = []
    for method in ('A_policy', 'B', 'C'):
        item = found[method]
        error = 1000 * item['final_position_m']
        cells.append(('是' if item['complete'] else '否') + ' / ' + ('<0.001' if error < .001 else f'{error:.3f}'))
    item = found['C']
    lines.append('| ' + ' | '.join([name, *cells, f"{math.degrees(item['max_orientation_rad']):.4f}",
                                    f"{math.degrees(item['max_weak_error_rad']):.4f}", f"{item['longest_stall_s']:.3f}"]) + ' |')
lines += ['', '小于 0.001 mm 仅代表确定性模型计算结果，不代表实体精度。位置停滞定义为单周期 TCP 平移小于 0.5 μm 且位置误差大于 2 mm；不统计纯姿态停滞，弱方向负例应结合姿态误差和拒绝原因判断。负例目标可在停车后继续远离实际姿态，因此姿态上限耗尽并拒绝运动后，原始目标误差仍可能继续增大。', '',
          '| 方法 | 功能完成（含不可行输入） | 原生 P95 ms | 原生 P99 ms | 最大 ms | 超过 6 ms 次数 |', '|---|---:|---:|---:|---:|---:|']
for method, result in summary['methods'].items():
    lines.append(f"| {method} | {result['tasks_completed']}/{result['tasks_total_including_infeasible_inputs']} | {result['native_loop_p95_ms']:.3f} | {result['native_loop_p99_ms']:.3f} | {result['native_loop_max_ms']:.3f} | {result['over_6ms']} |")
lines += ['', '该时间包括原生模型、求解、Ruckig、FCL/停车验证和指标计算，不包括 ROS/DDS/真实控制器回调。', '']
(ROOT / 'comparison_report.md').write_text('\n'.join(lines))
print(json.dumps({'methods': summary['methods'], 'recovery': [r for r in summary['cases'] if r['case'] == 'exit_recovery_low_bandwidth']}, ensure_ascii=False))
