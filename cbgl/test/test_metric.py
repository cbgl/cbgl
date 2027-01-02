# Copyright 2026 Alexandros Filotheou
#
# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:
#
# The above copyright notice and this permission notice shall be included in all
# copies or substantial portions of the Software.
#
# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
# AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
# SOFTWARE.

"""
The metric that the node is launched with is the metric that it uses.

Two nodes on the same map, scan and seed, one with each metric and neither with
a refinement. Part of the scan ends on a box that the map lacks. The box leads
caer to a pose far from the true one, and truncated_squares still finds it.
"""

import math
import unittest

from cbgl_test_support import (
    Harness,
    keep_alive,
    node_parameters,
    read_grid,
    read_scans,
    read_truth,
    robot_from_sensor,
    world_from_room,
)
import launch
import launch_ros.actions
import launch_testing
import launch_testing.actions
import launch_testing.asserts
import pytest
import rclpy

METRICS = ('caer', 'truncated_squares')

SCAN = 1
FIRST_BOX_RAY = 60
BOX_RAYS = 120
BOX_RANGE = 1.0

FOUND_WITHIN = 0.5

MAP_SETTLE = 1.0
SCAN_SETTLE = 0.5
ANSWER_SETTLE = 1.0

PROCESSES = {}


def node_name(metric):
    """Return the name of the node that is launched with a metric."""
    return 'cbgl_' + metric


def pose_topic(metric):
    """Return the topic that the node with a metric answers on."""
    return '/%s/pose' % node_name(metric)


@pytest.mark.launch_test
def generate_test_description():
    """Launch one node for each metric, on one map and scan."""
    PROCESSES.update({
        metric: launch_ros.actions.Node(
            package='cbgl_global_localisation',
            executable='cbgl_interface_node',
            name=node_name(metric),
            output='screen',
            parameters=[node_parameters(
                metric=metric,
                refinement_method='none',
                output_pose_topic=pose_topic(metric))],
        )
        for metric in METRICS
    })

    return (
        launch.LaunchDescription(
            list(PROCESSES.values())
            + [keep_alive(), launch_testing.actions.ReadyToTest()]),
        PROCESSES,
    )


class TestMetric(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()

        grid = read_grid()
        scan = read_scans()[SCAN]
        scan[FIRST_BOX_RAY:FIRST_BOX_RAY + BOX_RAYS] = [BOX_RANGE] * BOX_RAYS

        cls.truth = robot_from_sensor(
            world_from_room(grid, read_truth()[SCAN]))
        cls.harnesses = {
            metric: Harness(node_name=node_name(metric),
                            output_pose_topic=pose_topic(metric))
            for metric in METRICS}

        driver = cls.harnesses[METRICS[0]]
        driver.wait_for_connection(subscribers=len(METRICS))
        driver.publish_sensor_placement()
        driver.publish_map(grid)
        driver.spin(MAP_SETTLE)
        driver.publish_scan(scan)
        driver.spin(SCAN_SETTLE)

        cls.responses = {}
        cls.poses = {}

        for metric, harness in cls.harnesses.items():
            cls.responses[metric] = harness.call()
            harness.spin(ANSWER_SETTLE)
            cls.poses[metric] = list(harness.poses)

    @classmethod
    def tearDownClass(cls):
        for harness in cls.harnesses.values():
            harness.destroy_node()
        rclpy.shutdown()

    def error_of(self, metric):
        """Return how far the answer of a node lies from the truth."""
        self.assertTrue(self.responses[metric].success,
                        '%s: %s' % (metric, self.responses[metric].message))
        self.assertEqual(len(self.poses[metric]), 1)

        position = self.poses[metric][0].pose.pose.position
        return math.hypot(position.x - self.truth[0],
                          position.y - self.truth[1])

    def test_each_metric_gives_its_own_answer(self):
        """Find the pose with truncated_squares, and lose it with caer."""
        self.assertLess(self.error_of('truncated_squares'), FOUND_WITHIN)
        self.assertGreater(self.error_of('caer'), FOUND_WITHIN)


@launch_testing.post_shutdown_test()
class TestNodeShutdown(unittest.TestCase):

    def test_the_nodes_exited_cleanly(self, proc_info):
        for process in PROCESSES.values():
            launch_testing.asserts.assertExitCodes(proc_info, process=process)
