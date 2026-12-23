#!/usr/bin/env python3
"""
CBGL at the 16 sensor poses of the paper's Sec. V-B (IROS 2024).

The maps and poses are the ones the author shared (WILLOWGARAGE: 0.05 m cells,
10 poses; WAREHOUSE: 0.01 m cells, 6 poses). For every pose one clean 360-ray
scan is cast on the map, and every attempt adds fresh N(0, 0.05^2) range noise
to it, publishes it and calls the ``global_localisation`` service once. As in
the paper the locational density is 3e4 divided by the free area of the map,
the maximum range is 10 m and an answer within 0.5 m counts as an inlier.

The share of inliers is compared with the CBGL bars of Fig. 8b, whose heights
were read from the vector graphics of the paper's PDF. The bars carry letters
and the pose files carry numbers; they are paired in the order they are listed,
which is an assumption. ``[paper] RESULT: PASS`` needs, in each environment, a
share over all poses within ``MARGIN`` of the paper's, above or below.

Noise is added to every ray and the sum clipped to [0, range max]; set
NOISE_ON_MISSES=0 to leave rays that meet nothing within 10 m at exactly 10 m.

Environment variables: PAPER_DATA, ENVIRONMENTS, ATTEMPTS (100), SEED,
MARGIN (0.05), NOISE_ON_MISSES, OUTPUT_DIR, and those of willow_demo.py for the
sensor (NOISE_STD, RANGE_MAX, NUM_RAYS, NUM_THREADS).
"""

import csv
import math
import os
import pathlib
import signal
import subprocess
import sys
import tempfile
import time

import numpy as np
import rclpy
from std_srvs.srv import Trigger
import willow_demo as demo

PAPER_DATA = pathlib.Path(os.environ.get('PAPER_DATA',
                                         '/opt/cbgl_demo/paper_data'))
ENVIRONMENTS = os.environ.get('ENVIRONMENTS', 'willowgarage,warehouse')
ATTEMPTS = int(os.environ.get('ATTEMPTS', '100'))
SEED = int(os.environ.get('SEED', '1'))
MARGIN = float(os.environ.get('MARGIN', '0.05'))
NOISE_ON_MISSES = os.environ.get('NOISE_ON_MISSES', '1') != '0'

# CBGL (green) bars of Fig. 8b, percent, in the order of the figure.
FIGURE_8B = {
    'willowgarage': {'a': 100, 'b': 96, 'c': 100, 'd': 100, 'e': 100,
                     'f': 79, 'g': 100, 'h': 61, 'i': 70, 'j': 100},
    'warehouse': {'a': 100, 'b': 98, 'c': 100, 'd': 100, 'f': 90, 'g': 100},
}
HEADER = ['environment', 'pose', 'attempt', 'x', 'y', 'theta', 'est_x',
          'est_y', 'est_theta', 'pos_err_m', 'orient_err_rad', 'call_s']


def start_node(map_yaml, dl, output_dir, name):
    """Start the localisation node on one map; return (process, log file)."""
    params = output_dir / f'{name}_params.yaml'
    params.write_text(
        '/**:\n  ros__parameters:\n'
        '    map_topic: ""\n'
        f'    map_file: "{map_yaml}"\n'
        '    tf_broadcast: false\n'
        f'    dl: {dl:.6f}\n'
        f'    num_threads: {demo.NUM_THREADS}\n')
    shipped = subprocess.run(
        ['ros2', 'pkg', 'prefix', '--share', 'cbgl_global_localisation'],
        check=True, capture_output=True, text=True).stdout.strip()
    log = (output_dir / f'{name}_node.log').open('w')
    process = subprocess.Popen(
        ['ros2', 'run', 'cbgl_global_localisation', 'cbgl_interface_node',
         '--ros-args', '-r', f'__node:={demo.NODE}',
         '--params-file', f'{shipped}/config/params.yaml',
         '--params-file', str(params)],
        stdout=log, stderr=subprocess.STDOUT)
    return process, log


def localise(driver, ranges):
    """Publish one scan, call the service; return (x, y, theta, seconds)."""
    elapsed = math.nan
    message = 'no answer'
    for _ in range(3):
        stamp = driver.get_clock().now().to_msg()
        driver.last_pose = None
        driver.publish_scan(ranges, stamp)
        driver.spin_for(0.1)
        started = time.monotonic()
        future = driver.client.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(driver, future,
                                         timeout_sec=demo.SERVICE_TIMEOUT)
        elapsed = time.monotonic() - started
        response = future.result()
        message = response.message if response else 'timeout'
        if response is not None and response.success:
            deadline = time.monotonic() + 2.0
            while driver.last_pose is None and time.monotonic() < deadline:
                rclpy.spin_once(driver, timeout_sec=0.05)
            pose = driver.last_pose
            if pose is not None and pose.header.stamp == stamp:
                q = pose.pose.pose.orientation
                return (pose.pose.pose.position.x, pose.pose.pose.position.y,
                        demo.wrap(2.0 * math.atan2(q.z, q.w)), elapsed)
            message = 'the answer is not for the scan just sent'
        print(f'[paper] retry: {message}', flush=True)
    return math.nan, math.nan, math.nan, elapsed


def summary(rows):
    """Return a line of error and time statistics over rows of attempts."""
    table = np.array([row[9:12] for row in rows], dtype=float)
    texts = []
    for column, name in enumerate(('pos', 'orient', 'time')):
        values = table[:, column]
        values = values[np.isfinite(values)]
        if len(values):
            q1, median, q3 = np.percentile(values, [25, 50, 75])
            texts.append(f'{name} mean {values.mean():.4f} median {median:.4f}'
                         f' q1-q3 {q1:.4f}-{q3:.4f} max {values.max():.4f}')
    return ' | '.join(texts)


def run_environment(name, rng, writer, stream, output_dir):
    """Run all poses of one environment; return its rows."""
    folder = PAPER_DATA / name
    map_yaml = folder / f'{name}.yaml'
    grid, resolution, origin = demo.read_map(map_yaml)
    if any(abs(v) > 1e-9 for v in origin):
        sys.exit('this demo expects a map whose origin is [0, 0, 0]')
    free_area = float((grid == 0).sum()) * resolution ** 2
    dl = demo.HYPOTHESES_TOTAL / free_area
    print(f'[paper] {name}: {grid.shape[1]}x{grid.shape[0]} cells at '
          f'{resolution} m, free area {free_area:.1f} m^2, dl = {dl:.3f} '
          'per m^2', flush=True)
    poses = np.loadtxt(folder / 'poses.csv', delimiter=',', skiprows=1)
    letters = list(FIGURE_8B[name])
    angles = -math.pi + np.arange(demo.NUM_RAYS) * 2.0 * math.pi / demo.NUM_RAYS
    blocked = grid != 0
    node, log = start_node(map_yaml, dl, output_dir, name)
    rows = []
    driver = demo.Driver()
    try:
        if not driver.client.wait_for_service(timeout_sec=120.0):
            sys.exit('[paper] the cbgl service never appeared')
        driver.publish_placement()
        driver.spin_for(1.0)
        for (number, x, y, theta), letter in zip(poses, letters, strict=True):
            clean = demo.cast(blocked, resolution, x, y, theta, angles,
                              demo.RANGE_MAX)
            misses = clean >= demo.RANGE_MAX
            of_pose = []
            for attempt in range(ATTEMPTS):
                noisy = clean + rng.normal(0.0, demo.NOISE_STD, clean.shape)
                if not NOISE_ON_MISSES:
                    noisy[misses] = demo.RANGE_MAX
                noisy = np.clip(noisy, 0.0, demo.RANGE_MAX)
                ex, ey, et, seconds = localise(driver, noisy)
                answered = math.isfinite(ex)
                position = math.hypot(ex - x, ey - y) if answered else math.inf
                orientation = abs(demo.wrap(et - theta)) if answered else math.inf
                row = [name, int(number), attempt, x, y, theta, ex, ey, et,
                       position, orientation, seconds]
                writer.writerow(row)
                of_pose.append(row)
            stream.flush()
            rows += of_pose
            inliers = sum(row[9] < demo.INLIER_M for row in of_pose)
            print(f'[paper] {name} pose {int(number):2d} ({letter}): inliers '
                  f'{inliers}/{len(of_pose)}, Fig. 8b '
                  f'{FIGURE_8B[name][letter]} %, rays without a return '
                  f'{int(misses.sum())} | {summary(of_pose)}', flush=True)
    finally:
        driver.destroy_node()
        node.send_signal(signal.SIGINT)
        try:
            node.wait(timeout=10)
        except subprocess.TimeoutExpired:
            node.kill()
        log.close()
    return rows


def main():
    output_dir = pathlib.Path(os.environ.get('OUTPUT_DIR') or
                              tempfile.mkdtemp(prefix='cbgl_paper_'))
    output_dir.mkdir(parents=True, exist_ok=True)
    names = [name for name in ENVIRONMENTS.split(',') if name]
    if not names or any(name not in FIGURE_8B for name in names):
        sys.exit(f'ENVIRONMENTS must name some of {sorted(FIGURE_8B)}')
    rng = np.random.default_rng(SEED)
    rclpy.init()
    verdicts = []
    with (output_dir / 'attempts.csv').open('w', newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow(HEADER)
        for name in names:
            rows = run_environment(name, rng, writer, stream, output_dir)
            share = sum(row[9] < demo.INLIER_M for row in rows) / len(rows)
            paper = sum(FIGURE_8B[name].values()) / len(FIGURE_8B[name]) / 100.0
            verdicts.append(abs(share - paper) <= MARGIN)
            print(f'[paper] {name}: {len(rows)} attempts | {summary(rows)}')
            print(f'[paper] {name}: inlier share {share:.4f}, Fig. 8b '
                  f'{paper:.4f}, difference {share - paper:+.4f} '
                  f'({"within" if verdicts[-1] else "outside"} '
                  f'+-{MARGIN})', flush=True)
    rclpy.shutdown()
    verdict = 'PASS' if all(verdicts) else 'FAIL'
    print(f'[paper] {ATTEMPTS} attempts per pose, seed {SEED}, noise on rays '
          f'without a return: {NOISE_ON_MISSES}; results in {output_dir}')
    print(f'[paper] RESULT: {verdict} (inlier share within +-{MARGIN} of '
          f'Fig. 8b in each of: {", ".join(names)})', flush=True)
    return 0 if verdict == 'PASS' else 1


if __name__ == '__main__':
    sys.exit(main())
