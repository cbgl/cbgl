#!/usr/bin/env python3
"""
Evaluate the answers of csal_demo.py or csal_ros1.py against Table I.

Usage: csal_eval.py answers.csv

The criterion was fixed before the first run: PASS needs at least 98.1 % of the
answers within 0.5 m (paper: 99.1 %) and, over those answers, a mean position
error of 0.021 to 0.061 m (paper: 0.041) and a mean orientation error of 0.0055
to 0.0165 rad (paper: 0.011). A missing answer counts as a failure.
"""

import csv
import sys

import numpy as np

SHARE = 0.981
POSITION = (0.021, 0.061)
ORIENTATION = (0.0055, 0.0165)
INLIER_M = 0.5


def line(name, values):
    print(f'[csal] {name}: mean {values.mean():.4f}, sd {values.std():.4f}, '
          f'median {np.median(values):.4f}, 95th percentile '
          f'{np.percentile(values, 95):.4f}, max {values.max():.4f}')


def main():
    with open(sys.argv[1], newline='') as stream:
        rows = list(csv.DictReader(stream))
    table = {key: np.array([float(row[key]) for row in rows]) for key in rows[0]}
    position, orientation = table['pos_err_m'], table['orient_err_rad']
    answered = np.isfinite(position)
    inside = position < INLIER_M
    print(f'[csal] {len(rows)} scans, {int((~answered).sum())} without an answer')
    print(f'[csal] within 0.5 m: {int(inside.sum())}/{len(rows)} = '
          f'{inside.mean():.4f} (paper 0.991)')
    print(f'[csal] orientation within 2 pi/100: '
          f'{(orientation < 2 * np.pi / 100).mean():.4f} (Fig. 7: 0.944)')
    line('position error [m], answers within 0.5 m (Table I: 0.041 +- 0.045)',
         position[inside])
    line('orientation error [rad], answers within 0.5 m (Table I: 0.011 +- 0.019)',
         orientation[inside])
    line('position error [m], all answers', position[answered])
    line('orientation error [rad], all answers', orientation[answered])
    line('time per call [s] (Table I: 1.61 +- 0.06)', table['call_s'])
    if table['survivors'].sum() > 0:
        print(f'[csal] survivors of the sift within 0.5 m: '
              f'{table["survivors_within_0.5m"].sum() / table["survivors"].sum():.4f}'
              f' (Fig. 7: 0.772)')
    print('[csal] failures, as runs of neighbouring scans:')
    failed = np.flatnonzero(~inside)
    groups = np.split(failed, np.flatnonzero(np.diff(failed) > 3) + 1)
    for group in groups if len(failed) else []:
        first, last = group[0], group[-1]
        print(f'[csal]   scans {int(table["scan"][first])}-'
              f'{int(table["scan"][last])}: {len(group)} failures near '
              f'({table["x"][group].mean():.1f}, {table["y"][group].mean():.1f}), '
              f'median error {np.median(position[group]):.2f} m')
    checks = (inside.mean() >= SHARE,
              POSITION[0] <= position[inside].mean() <= POSITION[1],
              ORIENTATION[0] <= orientation[inside].mean() <= ORIENTATION[1])
    verdict = 'PASS' if all(checks) else 'FAIL'
    print(f'[csal] RESULT: {verdict} (share {checks[0]}, position {checks[1]}, '
          f'orientation {checks[2]})')
    if len(rows) < 1000:
        print('[csal] with so few scans the verdict only shows that the test runs')
    return 0 if verdict == 'PASS' else 1


if __name__ == '__main__':
    sys.exit(main())
