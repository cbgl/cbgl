#!/usr/bin/env python
"""
CSAL experiment (IROS 2024, Table I) with the ROS 1 code of CBGL and PLICP.

Runs under Python 2.7 and ROS Kinetic. Needs csal_pairs.npz from csal_data.py.
One worker serves every WORKERS-th scan with a node of its own (the code is
single threaded). Shipped parameters, except: dl 40 as in the paper, and
laser_z_orientation "downwards", which the source prescribes for the RB-1.
The rays are already thinned out by four, so undersample_rate stays 1.

Every answer is written at once. A run that finds answers_ros1_<worker>.csv in
OUTPUT_DIR continues it; use the same EVERY and WORKERS.

The time in the call_s column is the node's own /execution_time (from the
ray-caster set-up to the answer, without drawing the hypotheses); wall_s is
the time from the service call to the answer.

Environment variables: DATA_DIR, OUTPUT_DIR, EVERY, WORKERS, WORKER, DL.
"""

from __future__ import division, print_function

import csv
import math
import os
import subprocess
import sys
import time

import numpy as np
from PIL import Image
import rospy
from geometry_msgs.msg import PoseArray, PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Duration
from std_srvs.srv import Empty
from tf2_msgs.msg import TFMessage

MAP_PGM = '/opt/cbgl_demo/paper_data/csal/csal.pgm'
OUTPUT = os.environ['OUTPUT_DIR']
EVERY = int(os.environ.get('EVERY', '1'))
WORKERS = int(os.environ.get('WORKERS', '3'))
WORKER = int(os.environ.get('WORKER', '0'))
DL = int(os.environ.get('DL', '40'))
FRAME = 'front_laser_link'
RESTART_KB = 3000000
HEADER = ['scan', 'x', 'y', 'theta', 'est_x', 'est_y', 'est_theta', 'pos_err_m',
          'orient_err_rad', 'call_s', 'survivors_within_0.5m', 'survivors',
          'wall_s']


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def finished(path):
    """Return the scans answered by an earlier run, which is then resumed."""
    if not os.path.exists(path):
        return set()
    with open(path, 'rb') as stream:
        rows = [row for row in csv.reader(stream) if len(row) == len(HEADER)]
    with open(path, 'wb') as stream:
        csv.writer(stream).writerows(rows)
    return set(int(row[0]) for row in rows[1:])


def static(parent, child, xyz, rotation):
    item = TransformStamped()
    item.header.stamp = rospy.Time.now()
    item.header.frame_id, item.child_frame_id = parent, child
    (item.transform.translation.x, item.transform.translation.y,
     item.transform.translation.z) = xyz
    item.transform.rotation.x, item.transform.rotation.w = rotation
    return item


class Runner(object):

    def __init__(self, data):
        self.data = data
        self.answer = self.top = self.duration = None
        self.node = None
        self.log = open(os.path.join(OUTPUT, 'cbgl_node_ros1_%d.log' % WORKER), 'w')
        self.map_pub = rospy.Publisher('/map', OccupancyGrid, queue_size=1, latch=True)
        self.tf_pub = rospy.Publisher('/tf_static', TFMessage, queue_size=1, latch=True)
        self.scan_pub = rospy.Publisher('/scan', LaserScan, queue_size=1)
        rospy.Subscriber('/initialpose', PoseWithCovarianceStamped, self.on_answer)
        rospy.Subscriber('/cbgl_node/particlecloud_top_k_caers', PoseArray, self.on_top)
        rospy.Subscriber('/cbgl_node/execution_time', Duration, self.on_duration)

    def on_answer(self, message):
        self.answer = message

    def on_top(self, message):
        self.top = message

    def on_duration(self, message):
        self.duration = message

    def publish_world(self):
        image = np.array(Image.open(MAP_PGM))
        shade = (255.0 - image) / 255.0
        grid = np.full(image.shape, -1, dtype=np.int8)
        grid[shade > 0.65] = 100
        grid[shade < 0.196] = 0
        message = OccupancyGrid()
        message.header.frame_id = 'map'
        message.info.resolution = 0.01
        message.info.height, message.info.width = image.shape
        message.info.origin.orientation.w = 1.0
        message.data = grid[::-1].ravel().tolist()
        self.map_pub.publish(message)
        place = self.data['placement']
        # The sensor is upside down: half a turn about x.
        self.tf_pub.publish(TFMessage([
            static('base_footprint', FRAME, place[:3, 3].tolist(), (1.0, 0.0)),
            static('odom', 'base_footprint', (0.0, 0.0, 0.0), (0.0, 1.0))]))

    def start_node(self):
        self.node = subprocess.Popen(
            ['rosrun', 'cbgl', 'cbgl_node', '__name:=cbgl_node'],
            stdout=self.log, stderr=subprocess.STDOUT)
        rospy.wait_for_service('/global_localization', 60)
        self.service = rospy.ServiceProxy('/global_localization', Empty)
        time.sleep(5.0)
        self.publish_scan(0)
        time.sleep(2.0)

    def stop_node(self):
        subprocess.call(['rosnode', 'kill', '/cbgl_node'], stdout=self.log,
                        stderr=subprocess.STDOUT)
        self.node.wait()

    def memory_kb(self):
        """Resident memory of the localiser (a child of rosrun or rosrun itself)."""
        text = subprocess.check_output(['ps', '-u', str(os.getuid()), '-o',
                                        'rss=,pid=,ppid=,comm='])
        fields = [row.split() for row in text.splitlines()]
        return sum(int(row[0]) for row in fields
                   if row[3] == 'cbgl_node' and self.node.pid in
                   (int(row[1]), int(row[2])))

    def publish_scan(self, index):
        scan = LaserScan()
        scan.header.stamp = rospy.Time.now()
        scan.header.frame_id = FRAME
        ranges = self.data['ranges'][index]
        scan.angle_min = float(self.data['angle_min'])
        scan.angle_increment = float(self.data['angle_increment'])
        scan.angle_max = scan.angle_min + (len(ranges) - 1) * scan.angle_increment
        scan.range_min = float(self.data['range_min'])
        scan.range_max = float(self.data['range_max'])
        scan.ranges = ranges.tolist()
        self.scan_pub.publish(scan)

    def localise(self, index):
        self.answer = self.top = self.duration = None
        started = time.time()
        self.service()
        for _ in range(2):
            self.publish_scan(index)
            limit = time.time() + 120.0
            while time.time() < limit and self.node.poll() is None:
                if self.answer and self.top and self.duration:
                    return self.answer.pose.pose, time.time() - started
                time.sleep(0.005)
        return None, time.time() - started


def main():
    rospy.init_node('csal_driver')
    data = dict(np.load(os.path.join(os.environ.get('DATA_DIR', OUTPUT),
                                     'csal_pairs.npz')))
    truth = data['truth']
    forward = float(data['placement'][0, 3])
    png = os.path.join(OUTPUT, 'csal_%d.png' % WORKER)
    Image.open(MAP_PGM).save(png)
    share = '/opt/cbgl_ws/src/cbgl/configuration_files/'
    for name in ('params_cbgl', 'params_csm', 'params_fsm'):
        subprocess.check_call(['rosparam', 'load', share + name + '.yaml', '/cbgl_node'])
    rospy.set_param('/cbgl_node/map_png_file', png)
    rospy.set_param('/cbgl_node/dl', DL)
    rospy.set_param('/cbgl_node/laser_z_orientation', 'downwards')
    runner = Runner(data)
    runner.publish_world()
    runner.start_node()
    indices = list(range(0, len(truth), EVERY))[WORKER::WORKERS]
    path = os.path.join(OUTPUT, 'answers_ros1_%d.csv' % WORKER)
    done = finished(path)
    indices = [index for index in indices if index not in done]
    print('[csal] worker %d: %d scans done before, %d to do' % (
        WORKER, len(done), len(indices)))
    begin = time.time()
    with open(path, 'ab' if done else 'wb', 1) as stream:
        writer = csv.writer(stream)
        if not done:
            writer.writerow(HEADER)
        for count, index in enumerate(indices):
            x, y, theta = [float(v) for v in truth[index]]
            pose, wall = runner.localise(index)
            if pose is None:
                print('[csal] scan %d: no answer' % index)
                writer.writerow([index, x, y, theta] + [float('nan')] * 3 +
                                [float('inf'), math.pi, '%.4f' % wall, 0, 0,
                                 '%.4f' % wall])
                runner.stop_node()
                runner.start_node()
                continue
            ex, ey = pose.position.x, pose.position.y
            et = wrap(2.0 * math.atan2(pose.orientation.z, pose.orientation.w))
            # The survivors of the sift are sensor poses.
            sx = x + forward * math.cos(theta)
            sy = y + forward * math.sin(theta)
            near = sum(math.hypot(p.position.x - sx, p.position.y - sy) < 0.5
                       for p in runner.top.poses)
            error = math.hypot(ex - x, ey - y)
            seconds = runner.duration.data.to_sec()
            writer.writerow([index, x, y, theta, '%.5f' % ex, '%.5f' % ey,
                             '%.6f' % et, '%.5f' % error,
                             '%.6f' % abs(wrap(et - theta)), '%.4f' % seconds,
                             near, len(runner.top.poses), '%.4f' % wall])
            if count % 50 == 0:
                stream.flush()
                memory = runner.memory_kb()
                print('[csal] worker %d: %d/%d after %.0f s: scan %d, %.3f m, '
                      '%.4f rad, %.2f s, node %d MB' % (
                          WORKER, count + 1, len(indices), time.time() - begin,
                          index, error, abs(wrap(et - theta)), seconds,
                          memory // 1000))
                if memory > RESTART_KB:
                    print('[csal] worker %d: restarting the node' % WORKER)
                    runner.stop_node()
                    runner.start_node()
    runner.stop_node()
    os.remove(png)
    return 0


if __name__ == '__main__':
    sys.exit(main())
