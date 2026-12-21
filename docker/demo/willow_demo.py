#!/usr/bin/env python3
"""
Headless CBGL demo on the Willow Garage occupancy grid.

The paper (IROS 2024, Sec. V-B) tests CBGL in WILLOWGARAGE with a panoramic
sensor of 360 rays, a maximum range of 10 m, range noise N(0, 0.05^2) and a
locational density of 3e4 divided by the free area. This script reproduces that
set-up as far as public material allows:

* the map is the Willow Garage grid of the ROS navigation_stage package
  (willow-full-0.05.pgm), read by the node itself through ``map_file``;
* the sensor poses are drawn at random from free space (the paper's 16 poses
  are not published), with a fixed seed;
* each scan is cast here, independently of the node's own ray caster, with
  rays stopping at occupied and unknown cells, then corrupted by noise;
* the node is started once, then for every pose one scan is published and the
  ``global_localisation`` service is called once.

It prints the position and orientation error of every answer and ends with
``[demo] RESULT: PASS`` when at least ``PASS_FRACTION`` of the answers lie
within ``INLIER_M`` metres of the truth (the paper's threshold delta_l = 0.5 m).

Environment variables: MAP_YAML, NUM_POSES, SEED, NOISE_STD, RANGE_MAX,
NUM_RAYS, NUM_THREADS, PASS_FRACTION, OUTPUT_DIR.
"""

import math
import os
import pathlib
import signal
import subprocess
import sys
import tempfile
import time

from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Trigger
from tf2_msgs.msg import TFMessage

MAP_YAML = os.environ.get('MAP_YAML', '/opt/cbgl_demo/willow-full-0.05.yaml')
NUM_POSES = int(os.environ.get('NUM_POSES', '30'))
SEED = int(os.environ.get('SEED', '1'))
NOISE_STD = float(os.environ.get('NOISE_STD', '0.05'))
RANGE_MAX = float(os.environ.get('RANGE_MAX', '10.0'))
NUM_RAYS = int(os.environ.get('NUM_RAYS', '360'))
NUM_THREADS = int(os.environ.get('NUM_THREADS', '3'))
PASS_FRACTION = float(os.environ.get('PASS_FRACTION', '0.90'))
INLIER_M = 0.5
CLEARANCE_M = 0.30
HYPOTHESES_TOTAL = 3.0e4
SERVICE_TIMEOUT = 600.0
NODE = 'cbgl'


def read_map(yaml_path):
    """Return (grid, resolution, origin) with grid[gy, gx] in {0, 100, -1}."""
    keys = {}
    for line in pathlib.Path(yaml_path).read_text().splitlines():
        if ':' in line and not line.lstrip().startswith('#'):
            key, value = line.split(':', 1)
            keys[key.strip()] = value.strip()
    image = pathlib.Path(yaml_path).parent / keys['image']
    resolution = float(keys['resolution'])
    origin = [float(v) for v in keys['origin'].strip('[]').split(',')]
    occupied = float(keys.get('occupied_thresh', 0.65))
    free = float(keys.get('free_thresh', 0.196))
    data = image.read_bytes()
    tokens = []
    position = 0
    while len(tokens) < 4:
        while data[position:position + 1].isspace():
            position += 1
        if data[position:position + 1] == b'#':
            position = data.index(b'\n', position) + 1
            continue
        end = position
        while not data[end:end + 1].isspace():
            end += 1
        tokens.append(data[position:end])
        position = end
    if tokens[0] != b'P5':
        sys.exit('only binary PGM maps are supported by this demo')
    width, height, maxval = int(tokens[1]), int(tokens[2]), int(tokens[3])
    pixels = np.frombuffer(data[position + 1:position + 1 + width * height],
                           dtype=np.uint8).reshape(height, width)
    probability = (maxval - pixels.astype(float)) / maxval
    grid = np.full((height, width), -1, dtype=np.int8)
    grid[probability > occupied] = 100
    grid[probability < free] = 0
    return grid[::-1, :].copy(), resolution, origin


def cast(blocked, resolution, x, y, theta, angles, range_max):
    """Return the range of every ray, stopping at the first blocked cell."""
    step = resolution / 4.0
    distances = np.arange(step, range_max + step, step)
    headings = theta + angles
    xs = x + np.outer(np.cos(headings), distances)
    ys = y + np.outer(np.sin(headings), distances)
    gx = np.floor(xs / resolution).astype(int)
    gy = np.floor(ys / resolution).astype(int)
    outside = ((gx < 0) | (gy < 0) | (gx >= blocked.shape[1]) |
               (gy >= blocked.shape[0]))
    hit = outside.copy()
    inside = ~outside
    hit[inside] = blocked[gy[inside], gx[inside]]
    first = np.where(hit.any(axis=1), hit.argmax(axis=1), len(distances))
    ranges = np.where(first < len(distances),
                      distances[np.minimum(first, len(distances) - 1)],
                      range_max)
    return np.minimum(ranges, range_max)


def clear_cells(grid, resolution, clearance):
    """Return (gy, gx) of free cells at least `clearance` from any non-free cell."""
    free = grid == 0
    radius = int(math.ceil(clearance / resolution))
    ok = free.copy()
    padded = np.pad(free, radius, constant_values=False)
    height, width = free.shape
    for dy in range(-radius, radius + 1):
        for dx in range(-radius, radius + 1):
            if dx * dx + dy * dy <= radius * radius:
                ok &= padded[radius + dy:radius + dy + height,
                             radius + dx:radius + dx + width]
    return np.argwhere(ok)


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class Driver(Node):

    def __init__(self):
        super().__init__('cbgl_demo_driver')
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.tf_static = self.create_publisher(TFMessage, '/tf_static', latched)
        self.scan_pub = self.create_publisher(LaserScan, '/scan', 10)
        self.create_subscription(PoseWithCovarianceStamped, '/initialpose',
                                 self.on_pose, 10)
        self.client = self.create_client(Trigger, f'/{NODE}/global_localisation')
        self.last_pose = None

    def on_pose(self, message):
        self.last_pose = message

    def publish_placement(self):
        transform = TransformStamped()
        transform.header.stamp = self.get_clock().now().to_msg()
        transform.header.frame_id = 'base_footprint'
        transform.child_frame_id = 'laser'
        transform.transform.rotation.w = 1.0
        self.tf_static.publish(TFMessage(transforms=[transform]))

    def publish_scan(self, ranges, stamp):
        scan = LaserScan()
        scan.header.stamp = stamp
        scan.header.frame_id = 'laser'
        scan.angle_increment = 2.0 * math.pi / len(ranges)
        scan.angle_min = -math.pi
        scan.angle_max = -math.pi + (len(ranges) - 1) * scan.angle_increment
        scan.range_min = 0.0
        scan.range_max = RANGE_MAX
        scan.scan_time = 0.1
        scan.ranges = [float(r) for r in ranges]
        self.scan_pub.publish(scan)

    def spin_for(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)


def main():
    output_dir = pathlib.Path(os.environ.get('OUTPUT_DIR') or
                              tempfile.mkdtemp(prefix='cbgl_demo_'))
    output_dir.mkdir(parents=True, exist_ok=True)
    grid, resolution, origin = read_map(MAP_YAML)
    if any(abs(v) > 1e-9 for v in origin):
        sys.exit('this demo expects a map whose origin is [0, 0, 0]')
    free_area = float((grid == 0).sum()) * resolution ** 2
    dl = HYPOTHESES_TOTAL / free_area
    print(f'[demo] map {MAP_YAML}: {grid.shape[1]}x{grid.shape[0]} cells at '
          f'{resolution} m, free area {free_area:.1f} m^2, dl = 3e4 / area = '
          f'{dl:.3f} per m^2', flush=True)

    params = output_dir / 'demo_params.yaml'
    params.write_text(
        '/**:\n  ros__parameters:\n'
        '    map_topic: ""\n'
        f'    map_file: "{MAP_YAML}"\n'
        '    tf_broadcast: false\n'
        f'    dl: {dl:.6f}\n'
        f'    num_threads: {NUM_THREADS}\n')
    shipped = subprocess.run(
        ['ros2', 'pkg', 'prefix', '--share', 'cbgl_global_localisation'],
        check=True, capture_output=True, text=True).stdout.strip()
    node_log = (output_dir / 'cbgl_node.log').open('w')
    node = subprocess.Popen(
        ['ros2', 'run', 'cbgl_global_localisation', 'cbgl_interface_node',
         '--ros-args', '-r', f'__node:={NODE}',
         '--params-file', f'{shipped}/config/params.yaml',
         '--params-file', str(params)],
        stdout=node_log, stderr=subprocess.STDOUT)

    rclpy.init()
    driver = Driver()
    rng = np.random.default_rng(SEED)
    blocked = grid != 0
    candidates = clear_cells(grid, resolution, CLEARANCE_M)
    angles = -math.pi + np.arange(NUM_RAYS) * 2.0 * math.pi / NUM_RAYS
    results = []
    try:
        if not driver.client.wait_for_service(timeout_sec=60.0):
            sys.exit('[demo] the cbgl service never appeared')
        driver.publish_placement()
        driver.spin_for(1.0)
        for index in range(NUM_POSES):
            gy, gx = candidates[rng.integers(len(candidates))]
            x = (gx + rng.random()) * resolution
            y = (gy + rng.random()) * resolution
            theta = rng.uniform(-math.pi, math.pi)
            ranges = cast(blocked, resolution, x, y, theta, angles, RANGE_MAX)
            noisy = ranges + rng.normal(0.0, NOISE_STD, ranges.shape)
            noisy = np.clip(noisy, 0.0, RANGE_MAX)
            stamp = driver.get_clock().now().to_msg()
            driver.last_pose = None
            driver.publish_scan(noisy, stamp)
            driver.spin_for(0.5)
            started = time.monotonic()
            future = driver.client.call_async(Trigger.Request())
            rclpy.spin_until_future_complete(driver, future,
                                             timeout_sec=SERVICE_TIMEOUT)
            elapsed = time.monotonic() - started
            response = future.result()
            driver.spin_for(0.5)
            pose = driver.last_pose
            if (response is None or not response.success or pose is None or
                    pose.header.stamp != stamp):
                message = response.message if response else 'timeout'
                print(f'[demo] pose {index:3d}: no answer ({message})', flush=True)
                results.append((x, y, theta, math.nan, math.nan, math.nan,
                                math.inf, math.pi, elapsed))
                continue
            ex = pose.pose.pose.position.x
            ey = pose.pose.pose.position.y
            q = pose.pose.pose.orientation
            et = 2.0 * math.atan2(q.z, q.w)
            position_error = math.hypot(ex - x, ey - y)
            orientation_error = abs(wrap(et - theta))
            results.append((x, y, theta, ex, ey, wrap(et), position_error,
                            orientation_error, elapsed))
            print(f'[demo] pose {index:3d}: truth ({x:7.3f}, {y:7.3f}, '
                  f'{theta:+.3f})  estimate ({ex:7.3f}, {ey:7.3f}, {wrap(et):+.3f})'
                  f'  err {position_error:.3f} m {orientation_error:.4f} rad  '
                  f'{elapsed:.2f} s  | {response.message}', flush=True)
    finally:
        driver.destroy_node()
        rclpy.shutdown()
        node.send_signal(signal.SIGINT)
        try:
            node.wait(timeout=10)
        except subprocess.TimeoutExpired:
            node.kill()
        node_log.close()

    table = np.array(results, dtype=float)
    np.savetxt(output_dir / 'results.csv', table, delimiter=',',
               header='x,y,theta,est_x,est_y,est_theta,pos_err_m,'
                      'orient_err_rad,call_s', comments='')
    position = table[:, 6]
    orientation = table[:, 7]
    calls = table[:, 8]
    inliers = position < INLIER_M
    fraction = float(inliers.mean()) if len(table) else 0.0
    good_p = position[inliers]
    good_o = orientation[inliers]
    print(f'[demo] {len(table)} poses, seed {SEED}, {NUM_RAYS} rays, rmax '
          f'{RANGE_MAX} m, noise sd {NOISE_STD} m; results in {output_dir}')
    print(f'[demo] inliers (position error < {INLIER_M} m): {int(inliers.sum())}'
          f'/{len(table)} = {fraction:.3f}')
    if len(good_p):
        print(f'[demo] inlier position error mean {good_p.mean():.3f} m, '
              f'median {np.median(good_p):.3f} m; orientation error mean '
              f'{good_o.mean():.4f} rad, median {np.median(good_o):.4f} rad')
    finite = np.isfinite(position)
    if finite.any():
        print(f'[demo] all answers: position error mean '
              f'{position[finite].mean():.3f} m; orientation error mean '
              f'{orientation[finite].mean():.4f} rad')
    print(f'[demo] service call time mean {calls.mean():.2f} s, median '
          f'{np.median(calls):.2f} s, max {calls.max():.2f} s')
    verdict = 'PASS' if fraction >= PASS_FRACTION else 'FAIL'
    print(f'[demo] RESULT: {verdict} (inlier fraction {fraction:.3f}, '
          f'criterion >= {PASS_FRACTION})', flush=True)
    return 0 if verdict == 'PASS' else 1


if __name__ == '__main__':
    sys.exit(main())
