#!/usr/bin/env python3
"""Compare matched JSON outputs from pinned reference and revised continuous-controller builds."""
import argparse
import csv
import json
from pathlib import Path
from statistics import mean

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('reference', type=Path)
parser.add_argument('updated', type=Path)
parser.add_argument('--csv', type=Path, required=True)
args = parser.parse_args()
reference = json.loads(args.reference.read_text())
updated = json.loads(args.updated.read_text())
for key in ('seeds', 'durationS', 'physicsStepS', 'broad'):
    if reference[key] != updated[key]:
        raise SystemExit(f'Experiment mismatch: {key}')
key_of = lambda r: (r['scenario'], r['mode'], r['seed'])
a = {key_of(r): r for r in reference['runs']}
b = {key_of(r): r for r in updated['runs']}
if len(a) != len(reference['runs']) or set(a) != set(b):
    raise SystemExit('Missing, duplicate or unmatched trajectories')
unchanged = 0
metrics = ['rmsM', 'lateRmsM', 'biasM', 'variationM', 'p95M', 'peakM', 'steerTravelDegrees']
for key, old in a.items():
    new = b[key]
    if old['setup'] != new['setup']:
        raise SystemExit(f'Inputs changed: {key}')
    if not old['safe'] or not new['safe']:
        raise SystemExit(f'Model domain failed: {key}; retain original reports')
    if old['mode'] != 'Continuous':
        if any(abs(old[k] - new[k]) > 1e-12 for k in metrics):
            raise SystemExit(f'Unintended legacy/plant change: {key}')
        unchanged += 1
rows = []
for scenario in dict.fromkeys(r['scenario'] for r in reference['runs']):
    old = [r for r in reference['runs'] if r['scenario'] == scenario and r['mode'] == 'Continuous']
    new = [b[key_of(r)] for r in old]
    row = {'scenario': scenario, 'seeds': len(old)}
    for name in metrics:
        row['reference_' + name] = mean(r[name] for r in old)
        row['updated_' + name] = mean(r[name] for r in new)
    row['rms_change_percent'] = 100 * (row['updated_rmsM'] / row['reference_rmsM'] - 1)
    row['seeds_with_lower_rms'] = sum(b[key_of(r)]['rmsM'] < r['rmsM'] for r in old)
    rows.append(row)
args.csv.parent.mkdir(parents=True, exist_ok=True)
with args.csv.open('w', newline='') as stream:
    writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
    writer.writeheader()
    writer.writerows(rows)
print(f'{len(a)} matched trajectories; {unchanged} OFF/legacy trajectories numerically unchanged.')
print('| Scenario | Reference RMS cm | Revised RMS cm | Reference SD cm | Revised SD cm | Seeds with lower RMS |')
print('|---|---:|---:|---:|---:|---:|')
for r in rows:
    print(f"| {r['scenario']} | {100*r['reference_rmsM']:.2f} | {100*r['updated_rmsM']:.2f} | "
          f"{100*r['reference_variationM']:.2f} | {100*r['updated_variationM']:.2f} | {r['seeds_with_lower_rms']}/{r['seeds']} |")
