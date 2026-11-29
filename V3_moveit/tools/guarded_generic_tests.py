#!/usr/bin/env python3
"""验证生产仿真写入接口及环形诊断记录；无 ROS 节点、网络或机器人连接。"""
import json
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]


def run():
    # 每轮使用独立目录，避免旧 session_start / session_end 混入新证据。
    output = Path(tempfile.mkdtemp(prefix='guarded_generic_', dir=ROOT/'artifacts'))
    completed = subprocess.run([str(ROOT/'build/v3_moveit/v3_guarded_generic_tests'), str(output)],
                               text=True, capture_output=True, timeout=30)
    (output/'native.log').write_text(completed.stdout+completed.stderr)
    if completed.returncode:
        raise RuntimeError('Native Guard regression failed: '+completed.stdout+completed.stderr)
    cases = []
    for name, strict, before, after in [('strict', True, 30020, 30020), ('audit_only', False, 5, 30020)]:
        rows = [json.loads(line) for line in (output/(name+'.jsonl')).read_text().splitlines()]
        start, end = rows[0], rows[-1]
        records = [row for row in rows if row['event']=='write']
        total = before+1+after
        assert start['event']=='session_start' and start['sdk_calls']==0 and start['strict']==strict
        assert start['audit_storage']=='bounded_preallocated_ring' and start['audit_capacity']==30000
        assert end['event']=='session_end' and end['writes']==total and end['startup_writes']==0
        assert end['rejections']==(after+1 if strict else 1)
        assert not end['audit_overflow'] and not end['audit_complete']
        assert end['recorded_writes']==30001 and end['overwritten_writes']==total-30000
        assert end['unrecorded_write_attempts']==0
        # 首个拒绝原样保留一次，随后为最近 30000 个连续样本。缺口不能冒充完整记录。
        assert records[0]['index']==before and records[0]['first_rejection']
        assert records[0]['reason']=='following error' and end['first_rejection']=='following error'
        assert [r['index'] for r in records[1:]]==list(range(total-30000,total))
        assert all(r['result']==('rejected' if strict else 'accepted') for r in records[1:])
        assert sum(bool(r['first_rejection']) for r in records)==1
        cases.append(dict(name=name, writes=total, retained_records=len(records),
                          first_rejection_index=before, final_guard_continued_after_wrap=True))
    report=dict(passed=True,scope='Production GuardedGenericSystem and GenericSystem in-memory interfaces',
                cases=cases,output=str(output),sdk_calls=0,ros_nodes_started=0,physical_acceptance=False)
    (ROOT/'artifacts/guarded_generic_tests.json').write_text(json.dumps(report,indent=2)+'\n')
    print(completed.stdout.strip())
    print('PASS: first rejection, chronological retained window and incomplete-audit counters verified')
    return report


if __name__=='__main__':run()
