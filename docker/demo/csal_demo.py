#!/usr/bin/env python3
"""
CBGL on the real scans of the CSAL experiment (IROS 2024, Sec. V-A, Table I).

Needs csal_pairs.npz from csal_data.py. The node of this repository (the ROS 2
rewrite, which refines with FSM; the paper used the ROS 1 code with PLICP) runs
with its shipped parameters except the map, dl = 40 as in the paper, no TF
broadcast and the number of threads. Every scan is published once, with the
sensor's recorded place on the robot in /tf_static, and localised once.
The answers go to answers_ros2.csv, which csal_eval.py evaluates.

Environment variables: DATA_DIR, OUTPUT_DIR, EVERY (1: all scans; n: every
n-th scan), NUM_THREADS (3), DL (40), CSAL_MAP.
"""

import csv
import math
import os
import pathlib
import signal
import subprocess
import sys
import time

from geometry_msgs.msg import PoseArray, TransformStamped
import numpy as np
import rclpy
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Trigger
from tf2_msgs.msg import TFMessage

from willow_demo import Driver, NODE, NUM_THREADS, SERVICE_TIMEOUT, wrap

MAP = os.environ.get('CSAL_MAP', '/opt/cbgl_demo/paper_data/csal/csal.yaml')
EVERY = int(os.environ.get('EVERY', '1'))
DL = float(os.environ.get('DL', '40'))
FRAME = 'front_laser_link'
INLIER_M = 0.5
HEADER = ['scan', 'x', 'y', 'theta', 'est_x', 'est_y', 'est_theta', 'pos_err_m',
          'orient_err_rad', 'call_s', 'survivors_within_0.5m', 'survivors']


class CsalDriver(Driver):

    def __init__(self, data):
        super().__init__()
        self.data = data
        self.top = None
        self.create_subscription(PoseArray, '/cbgl_top', self.on_top, 10)

    def on_top(self, message):
        self.top = message

    def publish_placement(self):
        placement = self.data['placement']
        transform = TransformStamped()
        transform.header.stamp = self.get_clock().now().to_msg()
        transform.header.frame_id = 'base_footprint'
        transform.child_frame_id = FRAME
        transform.transform.translation.x = float(placement[0, 3])
        transform.transform.translation.y = float(placement[1, 3])
        transform.transform.translation.z = float(placement[2, 3])
        # The sensor is upside down: half a turn about x (checked in main).
        transform.transform.rotation.x = 1.0
        transform.transform.rotation.w = 0.0
        self.tf_static.publish(TFMessage(transforms=[transform]))

    def publish_recorded(self, index):
        scan = LaserScan()
        scan.header.stamp = self.get_clock().now().to_msg()
        scan.header.frame_id = FRAME
        ranges = self.data['ranges'][index]
        scan.angle_increment = float(self.data['angle_increment'])
        scan.angle_min = float(self.data['angle_min'])
        scan.angle_max = scan.angle_min + (len(ranges) - 1) * scan.angle_increment
        scan.range_min = float(self.data['range_min'])
        scan.range_max = float(self.data['range_max'])
        scan.ranges = ranges.tolist()
        self.scan_pub.publish(scan)
        return scan.header.stamp

    def localise(self, index):
        """Return (pose or None, seconds, message) for one recorded scan."""
        message = 'no answer'
        elapsed = math.nan
        for _ in range(3):
            self.last_pose = self.top = None
            stamp = self.publish_recorded(index)
            self.spin_for(0.05)
            started = time.monotonic()
            future = self.client.call_async(Trigger.Request())
            rclpy.spin_until_future_complete(self, future,
                                             timeout_sec=SERVICE_TIMEOUT)
            elapsed = time.monotonic() - started
            response = future.result()
            if response is None or not response.success:
                message = response.message if response else 'timeout'
                return None, elapsed, message
            end = time.monotonic() + 2.0
            while time.monotonic() < end and (self.last_pose is None or
                                              self.top is None):
                rclpy.spin_once(self, timeout_sec=0.05)
            if self.last_pose and self.last_pose.header.stamp == stamp:
                return self.last_pose.pose.pose, elapsed, response.message
            message = 'the answer belongs to another scan'
        return None, elapsed, message


def main():
    output_dir = pathlib.Path(os.environ['OUTPUT_DIR'])
    data = dict(np.load(pathlib.Path(os.environ['DATA_DIR']) / 'csal_pairs.npz'))
    if not np.allclose(data['placement'][:3, :3], np.diag([1, -1, -1]), atol=1e-6):
        sys.exit('[csal] the sensor is expected upside down and facing forward')
    truth = data['truth']
    forward = float(data['placement'][0, 3])
    params = output_dir / 'csal_params.yaml'
    params.write_text(
        '/**:\n  ros__parameters:\n'
        '    map_topic: ""\n'
        f'    map_file: "{MAP}"\n'
        '    tf_broadcast: false\n'
        '    top_hypotheses_topic: "/cbgl_top"\n'
        f'    dl: {DL}\n'
        f'    num_threads: {NUM_THREADS}\n')
    shipped = subprocess.run(
        ['ros2', 'pkg', 'prefix', '--share', 'cbgl_global_localisation'],
        check=True, capture_output=True, text=True).stdout.strip()
    node_log = (output_dir / 'cbgl_node_csal.log').open('w')
    node = subprocess.Popen(
        ['ros2', 'run', 'cbgl_global_localisation', 'cbgl_interface_node',
         '--ros-args', '-r', f'__node:={NODE}',
         '--params-file', f'{shipped}/config/params.yaml',
         '--params-file', str(params)],
        stdout=node_log, stderr=subprocess.STDOUT)
    rclpy.init()
    driver = CsalDriver(data)
    indices = range(0, len(truth), EVERY)
    print(f'[csal] {len(indices)} of {len(truth)} scans, dl {DL}, da 32, k 10, '
          f'{data["ranges"].shape[1]} rays, {NUM_THREADS} threads', flush=True)
    started = time.monotonic()
    try:
        if not driver.client.wait_for_service(timeout_sec=60.0):
            sys.exit('[csal] the cbgl service never appeared')
        driver.publish_placement()
        driver.spin_for(1.0)
        with (output_dir / 'answers_ros2.csv').open('w', newline='') as stream:
            writer = csv.writer(stream)
            writer.writerow(HEADER)
            for count, index in enumerate(indices):
                x, y, theta = (float(v) for v in truth[index])
                pose, seconds, message = driver.localise(index)
                if pose is None:
                    print(f'[csal] scan {index}: no answer ({message})', flush=True)
                    writer.writerow([index, x, y, theta] + [math.nan] * 3 +
                                    [math.inf, math.pi, f'{seconds:.4f}', 0, 0])
                    continue
                ex, ey = pose.position.x, pose.position.y
                et = wrap(2.0 * math.atan2(pose.orientation.z, pose.orientation.w))
                # The survivors of the sift are sensor poses.
                sx = x + forward * math.cos(theta)
                sy = y + forward * math.sin(theta)
                top = driver.top.poses if driver.top else []
                near = sum(math.hypot(p.position.x - sx, p.position.y - sy) <
                           INLIER_M for p in top)
                error = math.hypot(ex - x, ey - y)
                writer.writerow([index, x, y, theta, f'{ex:.5f}', f'{ey:.5f}',
                                 f'{et:.6f}', f'{error:.5f}',
                                 f'{abs(wrap(et - theta)):.6f}', f'{seconds:.4f}',
                                 near, len(top)])
                if count % 100 == 0:
                    stream.flush()
                    print(f'[csal] {count + 1}/{len(indices)} after '
                          f'{time.monotonic() - started:.0f} s: scan {index}, '
                          f'{error:.3f} m, {seconds:.2f} s | {message}', flush=True)
    finally:
        driver.destroy_node()
        rclpy.shutdown()
        node.send_signal(signal.SIGINT)
        try:
            node.wait(timeout=10)
        except subprocess.TimeoutExpired:
            node.kill()
        node_log.close()


if __name__ == '__main__':
    main()
