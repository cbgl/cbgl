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
Where the covariance of the published answer comes from.

covariance_source chooses between the node's own estimate, which is the
default, and the three configured numbers. This file launches six nodes on the
same map, scan and seed, each answering on a topic of its own.

One node takes the fixed source and one is given no source, so that it takes
the estimate by default and the two answers can be compared. One more takes
the estimate with its sensor at the robot's origin, so that the covariance of
the sensor pose can be read, and one takes the estimate without refinement.
The last two refine a single survivor, one at the map covariance scale and one
at twice it. With one survivor there is no spread, so the estimate is the
curvature alone and scales with the setting.

The covariance is a 6 by 6 array over x, y, z, roll, pitch and yaw, laid out
row by row. The node estimates the block over x, y and yaw.
"""

import math
import unittest

from cbgl_test_support import (
    compose,
    Harness,
    invert,
    keep_alive,
    node_parameters,
    read_grid,
    read_scans,
    SENSOR_FRAME,
    SENSOR_ON_ROBOT,
    wrap,
    yaw_of,
)
import launch
import launch_ros.actions
import launch_testing
import launch_testing.actions
import launch_testing.asserts
import pytest
import rclpy

COVARIANCE_XX = 0.11
COVARIANCE_YY = 0.22
COVARIANCE_AA = 0.33

BASE_MAP_COVARIANCE_SCALE = 1.0
MAP_COVARIANCE_SCALE_RATIO = 2.0
SINGLE_SURVIVOR = 1

COVARIANCE_SIZE = 6
PLANAR_AXES = (0, 1, 5)

ROUNDING_TOLERANCE = 1e-9
SENSOR_POSE_ROUNDING = 1e-9

MAP_SETTLE = 1.0
SCAN_SETTLE = 0.5
ANSWER_SETTLE = 1.0

FIXED = 'cbgl_fixed'
ESTIMATE = 'cbgl_estimate'
CENTRED = 'cbgl_centred'
UNREFINED = 'cbgl_unrefined'
SINGLE = 'cbgl_single'
SINGLE_DOUBLED = 'cbgl_single_doubled'

CONFIGURED = {
    'initial_cov_xx': COVARIANCE_XX,
    'initial_cov_yy': COVARIANCE_YY,
    'initial_cov_aa': COVARIANCE_AA,
}

ESTIMATING = dict(CONFIGURED, covariance_source='estimate')

NODES = {
    FIXED: dict(CONFIGURED, covariance_source='fixed'),
    ESTIMATE: CONFIGURED,
    CENTRED: dict(ESTIMATING, base_frame_id=SENSOR_FRAME),
    UNREFINED: dict(ESTIMATING, refinement_method='none'),
    SINGLE: dict(ESTIMATING, top_k_caers=SINGLE_SURVIVOR,
                 map_covariance_scale=BASE_MAP_COVARIANCE_SCALE),
    SINGLE_DOUBLED: dict(
        ESTIMATING, top_k_caers=SINGLE_SURVIVOR,
        map_covariance_scale=(MAP_COVARIANCE_SCALE_RATIO
                              * BASE_MAP_COVARIANCE_SCALE)),
}

PROCESSES = {}


def pose_topic(node_name):
    """Return the topic the named node publishes its answer on."""
    return '/%s/pose' % node_name


def planar_block(covariance):
    """Return the x, y and yaw block of a 6 by 6 covariance, as rows."""
    return [[covariance[row * COVARIANCE_SIZE + column]
             for column in PLANAR_AXES]
            for row in PLANAR_AXES]


def outside_planar_block(covariance):
    """Return every entry of a 6 by 6 covariance outside x, y and yaw."""
    inside = {row * COVARIANCE_SIZE + column
              for row in PLANAR_AXES for column in PLANAR_AXES}
    return [value for index, value in enumerate(covariance)
            if index not in inside]


def product(a, b):
    """Return the matrix product of two 3 by 3 matrices."""
    return [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)]
            for i in range(3)]


def transposed(a):
    """Return the transpose of a 3 by 3 matrix."""
    return [[a[j][i] for j in range(3)] for i in range(3)]


def sandwiched(jacobian, block):
    """Return jacobian times block times the transpose of jacobian."""
    return product(product(jacobian, block), transposed(jacobian))


def scaled(block, factor):
    """Return a 3 by 3 matrix with every entry multiplied by factor."""
    return [[factor * value for value in row] for row in block]


def size_of(block):
    """Return the largest diagonal entry, the scale a tolerance is set by."""
    return max(abs(block[i][i]) for i in range(3))


def blocks_agree(a, b):
    """Return whether two 3 by 3 matrices agree up to rounding."""
    tolerance = ROUNDING_TOLERANCE * max(size_of(a), size_of(b))
    return all(abs(a[i][j] - b[i][j]) <= tolerance
               for i in range(3) for j in range(3))


def principal_minors(a):
    """Return every principal minor of a 3 by 3 matrix, with its order."""
    minors = [(1, a[i][i]) for i in range(3)]
    for i, j in ((0, 1), (0, 2), (1, 2)):
        minors.append((2, a[i][i] * a[j][j] - a[i][j] * a[j][i]))
    minors.append((3, a[0][0] * (a[1][1] * a[2][2] - a[1][2] * a[2][1])
                   - a[0][1] * (a[1][0] * a[2][2] - a[1][2] * a[2][0])
                   + a[0][2] * (a[1][0] * a[2][1] - a[1][1] * a[2][0])))
    return minors


def negative_minors(block):
    """
    Return the principal minors of a symmetric matrix that are negative.

    A symmetric matrix has no negative direction exactly when none of them
    is. A minor of order k counts as negative only below rounding, which
    scales with the matrix's size to the power k.
    """
    scale = size_of(block)
    return [(order, minor) for order, minor in principal_minors(block)
            if minor < -ROUNDING_TOLERANCE * scale ** order]


def configured_block():
    """Return the x, y and yaw block the three configured numbers make."""
    return [[COVARIANCE_XX, 0.0, 0.0],
            [0.0, COVARIANCE_YY, 0.0],
            [0.0, 0.0, COVARIANCE_AA]]


def pose_of(message):
    """Return the x, y and heading of a published answer."""
    pose = message.pose.pose
    return (pose.position.x, pose.position.y, yaw_of(pose.orientation))


def raw_pose_of(message):
    """Return every number of a published answer's pose, as published."""
    pose = message.pose.pose
    return (pose.position.x, pose.position.y, pose.position.z,
            pose.orientation.x, pose.orientation.y, pose.orientation.z,
            pose.orientation.w)


@pytest.mark.launch_test
def generate_test_description():
    """Launch one node per source of the covariance, on one map and scan."""
    PROCESSES.update({
        name: launch_ros.actions.Node(
            package='cbgl_global_localisation',
            executable='cbgl_interface_node',
            name=name,
            output='screen',
            parameters=[node_parameters(output_pose_topic=pose_topic(name),
                                        **overrides)],
        )
        for name, overrides in NODES.items()
    })

    return (
        launch.LaunchDescription(
            list(PROCESSES.values())
            + [keep_alive(), launch_testing.actions.ReadyToTest()]),
        PROCESSES,
    )


class TestPublishedCovariance(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()

        grid = read_grid()
        scan = read_scans()[0]

        cls.harnesses = {
            name: Harness(node_name=name, output_pose_topic=pose_topic(name))
            for name in NODES}

        driver = cls.harnesses[FIXED]
        driver.wait_for_connection(subscribers=len(NODES))
        driver.publish_sensor_placement()
        driver.publish_map(grid)
        driver.spin(MAP_SETTLE)
        driver.publish_scan(scan)
        driver.spin(SCAN_SETTLE)

        cls.responses = {}
        cls.poses = {}

        for name, harness in cls.harnesses.items():
            cls.responses[name] = harness.call()
            harness.spin(ANSWER_SETTLE)
            cls.poses[name] = list(harness.poses)

    @classmethod
    def tearDownClass(cls):
        for harness in cls.harnesses.values():
            harness.destroy_node()
        rclpy.shutdown()

    def answer(self, name):
        """Return the one answer the named node published."""
        self.assertTrue(self.responses[name].success,
                        '%s: %s' % (name, self.responses[name].message))
        self.assertEqual(len(self.poses[name]), 1,
                         '%s published %d answers where one was asked for'
                         % (name, len(self.poses[name])))
        return self.poses[name][0]

    def assert_an_estimate(self, name):
        """Assert that the named node published an estimated covariance."""
        covariance = self.answer(name).pose.covariance
        block = planar_block(covariance)

        self.assertFalse(blocks_agree(block, configured_block()),
                         '%s published the configured numbers: %r'
                         % (name, block))
        for axis in range(len(block)):
            self.assertGreater(block[axis][axis], 0.0,
                               '%s, axis %d' % (name, axis))
        self.assertTrue(blocks_agree(block, transposed(block)),
                        '%s published a block that is not symmetric: %r'
                        % (name, block))
        self.assertEqual(negative_minors(block), [],
                         '%s published a block with a negative direction: '
                         '%r' % (name, block))
        self.assertEqual(outside_planar_block(covariance),
                         [0.0] * len(outside_planar_block(covariance)))

    def test_the_fixed_source_publishes_the_configured_numbers(self):
        """
        Publish the three configured numbers under the fixed source.

        The numbers are the ones the node was launched with.
        """
        covariance = self.answer(FIXED).pose.covariance

        self.assertAlmostEqual(covariance[0], COVARIANCE_XX)
        self.assertAlmostEqual(covariance[7], COVARIANCE_YY)
        self.assertAlmostEqual(covariance[35], COVARIANCE_AA)

    def test_the_default_source_publishes_an_estimate(self):
        """
        Publish a symmetric covariance with no negative direction by default.

        It is not the three configured numbers, which the node also holds.
        """
        self.assert_an_estimate(ESTIMATE)

    def test_the_source_of_the_covariance_leaves_the_pose_unchanged(self):
        """
        Publish the same pose, to the last bit, under either source.

        The pose under the fixed source is the one this work started from.
        """
        self.assertEqual(raw_pose_of(self.answer(ESTIMATE)),
                         raw_pose_of(self.answer(FIXED)))

    def test_without_refinement_the_answer_still_carries_an_estimate(self):
        """
        Publish an estimate when no survivor is refined.

        The estimate is then made at the best candidate of the sift.
        """
        self.assert_an_estimate(UNREFINED)

    def test_the_estimated_covariance_is_carried_from_sensor_to_base(self):
        """
        Publish J C J^T on the base, C being the covariance of the sensor pose.

        C is what the node whose robot frame is the sensor's frame publishes,
        and J is the Jacobian of compose(A, B) with respect to A, written out
        at A the sensor pose and B the inverse of the mounting.
        """
        centred = self.answer(CENTRED)
        mounted = self.answer(ESTIMATE)

        sensor = pose_of(centred)
        mounted_sensor = compose(pose_of(mounted), SENSOR_ON_ROBOT)
        pose_gap = max(abs(sensor[0] - mounted_sensor[0]),
                       abs(sensor[1] - mounted_sensor[1]),
                       abs(wrap(sensor[2] - mounted_sensor[2])))
        self.assertLessEqual(
            pose_gap, SENSOR_POSE_ROUNDING,
            'the two sensor poses differ: %r and %r'
            % (sensor, mounted_sensor))

        inverse_mounting = invert(SENSOR_ON_ROBOT)
        x_b, y_b = inverse_mounting[0], inverse_mounting[1]
        t_a = sensor[2]
        jacobian = [
            [1.0, 0.0, -math.sin(t_a) * x_b - math.cos(t_a) * y_b],
            [0.0, 1.0, math.cos(t_a) * x_b - math.sin(t_a) * y_b],
            [0.0, 0.0, 1.0]]
        expected = sandwiched(jacobian, planar_block(centred.pose.covariance))
        published = planar_block(mounted.pose.covariance)

        self.assertTrue(
            blocks_agree(published, expected),
            'published %r, expected %r, against a rounding tolerance of %.0e '
            'of the block size; the sensor poses differ by %.3e'
            % (published, expected, ROUNDING_TOLERANCE, pose_gap))

    def test_doubling_the_map_scale_doubles_the_estimate(self):
        """
        Publish twice the covariance and the same pose at twice the scale.

        The ratio is the one between the two nodes' map_covariance_scale.
        """
        single = self.answer(SINGLE)
        doubled = self.answer(SINGLE_DOUBLED)

        self.assertEqual(raw_pose_of(doubled), raw_pose_of(single))

        expected = scaled(planar_block(single.pose.covariance),
                          MAP_COVARIANCE_SCALE_RATIO)
        published = planar_block(doubled.pose.covariance)

        self.assertTrue(
            blocks_agree(published, expected),
            'published %r, expected %r' % (published, expected))


@launch_testing.post_shutdown_test()
class TestNodeShutdown(unittest.TestCase):

    def test_the_nodes_exited_cleanly(self, proc_info):
        for process in PROCESSES.values():
            launch_testing.asserts.assertExitCodes(proc_info, process=process)
