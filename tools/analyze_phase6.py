#!/usr/bin/env python3
"""审计双臂 CSV 的候选接受、类别和 14D 状态，并导出紧凑验收证据。"""
import collections
import csv
import json
import math
import sys
from pathlib import Path

root = Path(sys.argv[1]).resolve()
cache = root / '.cache/phase6'
out = root / 'docs/phase6_logs'
out.mkdir(parents=True, exist_ok=True)
with (cache / 'monte_carlo.csv').open() as stream:
    cases = list(csv.DictReader(stream))
if len(cases) != 100 or any(c['seed'] != '20260911' for c in cases):
    raise ValueError('Expected all 100 seed=20260911 cases')
source_counts = collections.Counter()
stop_reasons = collections.Counter()
stop_cases = []
events = []
max_cbf = max_joint = max_slack = 0.0
min_slack = 0.0
retry = retry_success = accepted = 0
for case in cases:
    index = case['sample_index']
    with (cache / f'monte_carlo_{index}_filtered.csv').open() as stream:
        rows = list(csv.DictReader(stream))
    for row in rows:
        for prefix in ('q', 'dq_nominal', 'dq_safe'):
            suffix = '_rad' if prefix == 'q' else '_rad_s'
            values = [float(row[f'{prefix}{j}{suffix}']) for j in range(1, 15)]
            if not all(math.isfinite(x) for x in values):
                raise ValueError('Nonfinite 14D state/command')
        if sum(int(row['active_' + k]) for k in ('SELF_LEFT', 'SELF_RIGHT', 'INTER_ARM', 'ROBOT_ENVIRONMENT', 'SELF')) != int(row['active_constraint_count']):
            raise ValueError('Category accounting mismatch')
        if row['active_pair_categories']:
            if len(row['active_pair_categories'].split(';')) != int(row['active_constraint_count']):
                raise ValueError('Per-pair category missing')
        for tip in (0, 1):
            for axis in 'xyz':
                if not math.isfinite(float(row[f'tip{tip}_{axis}_m'])):
                    raise ValueError('Missing global tip position')
        used = row['retry_used'] == '1'
        retry += used
        retry_success += used and row['safety_status'] != 'STOP'
        source_counts[row['accepted_from']] += 1
        if row['safety_status'] != 'STOP':
            accepted += 1
            v = [float(row[k]) for k in ('max_cbf_violation', 'max_joint_violation', 'min_slack', 'max_slack')]
            if row['candidate_verified'] != '1' or row['accepted_from'] == 'NONE' or not all(math.isfinite(x) for x in v) or v[0] > 1e-5+1e-15 or v[1] > 1e-5+1e-15 or v[2] < -1e-5 or v[3] > .02:
                raise ValueError('Accepted candidate violates gate')
            max_cbf, max_joint = max(max_cbf, v[0]), max(max_joint, v[1])
            min_slack, max_slack = min(min_slack, v[2]), max(max_slack, v[3])
        if row['accepted_from'] != 'PRIMARY_OPTIMAL':
            # 全部 pair 标签、actual/q_next 仍保留在原始逐步 CSV；版本化事件表保留可重建状态和验证证据。
            compact = {k: v for k, v in row.items() if not k.startswith(('q_next', 'dq_actual')) and k != 'active_pair_categories'}
            events.append({'sample_index': index, **compact})
    if case['filtered_termination'] == 'SAFETY_STOP':
        stop_cases.append({'sample_index': index, 'reason': rows[-1]['reason'] if rows else 'Initial penetration'})
        stop_reasons[stop_cases[-1]['reason']] += 1
summary = {
    'seed': 20260911, 'samples': len(cases),
    'termination': dict(collections.Counter(c['filtered_termination'] for c in cases)),
    'unfiltered_any_collision': sum(int(c['unfiltered_any_collision']) for c in cases),
    'filtered_any_collision': sum(int(c['filtered_any_collision']) for c in cases),
    'physical_violations': sum(int(c['physical_violations']) for c in cases),
    'accepted_sources': dict(source_counts), 'accepted_verified': accepted,
    'verified_suboptimal': source_counts['PRIMARY_VERIFIED_SUBOPTIMAL'] + source_counts['RETRY_VERIFIED_SUBOPTIMAL'],
    'retry': retry, 'retry_success': retry_success, 'retry_failure': retry-retry_success,
    'accepted_max_cbf_violation': max_cbf, 'accepted_max_joint_violation': max_joint,
    'accepted_min_slack': min_slack, 'accepted_max_slack': max_slack,
    'stop_reasons': dict(stop_reasons), 'stop_cases': stop_cases,
}
(out / 'monte_carlo_audit.json').write_text(json.dumps(summary, indent=2) + '\n')
if events:
    with (out / 'numerical_events.csv').open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(events[0]), lineterminator='\n')
        writer.writeheader()
        writer.writerows(events)
print(json.dumps(summary, indent=2))
if summary['filtered_any_collision'] or summary['physical_violations']:
    raise ValueError('Monte Carlo safety hard gate failed')
