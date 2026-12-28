#!/usr/bin/env python3
# Software License Agreement (BSD License)
#
# Copyright (c) 2017-2026, Southwest Research Institute® (SwRI®)
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are met:
#     * Redistributions of source code must retain the above copyright
#       notice, this list of conditions and the following disclaimer.
#     * Redistributions in binary form must reproduce the above copyright
#       notice, this list of conditions and the following disclaimer in the
#       documentation and/or other materials provided with the distribution.
#     * Neither the name of the Southwest Research Institute® (SwRI®) nor the
#       names of its contributors may be used to endorse or promote products
#       derived from this software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
# AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
# IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
# ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY
# DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
# (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
# LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND
# ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
# (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS
# SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

import math
import sys
import time
import unittest

from geographic_msgs.msg import GeoPose
from geographic_msgs.msg import GeoPoseStamped
from geometry_msgs.msg import PoseStamped
from gps_msgs.msg import GPSFix
from gps_msgs.msg import GPSStatus
import rclpy
from rclpy.clock import ClockType
from rclpy.qos import QoSDurabilityPolicy
from rclpy.qos import QoSProfile
from ros2topic.api import get_msg_class
from sensor_msgs.msg import NavSatFix
from sensor_msgs.msg import NavSatStatus

try:
    from gps_msgs.msg import GNSSFix
except ImportError:
    # gps_msgs 4.1.0 added this, and not every distro has it yet.
    GNSSFix = None

PKG = 'swri_transform_util'
NAME = 'test_initialize_origin'

ORIGIN_TOPIC = '/local_xy_origin'
ORIGIN_TYPES = [PoseStamped, GPSFix, GeoPose, GeoPoseStamped]

msg_stamp = rclpy.time.Time(seconds=1337, clock_type=ClockType.ROS_TIME).to_msg()
swri = {
    'latitude': 29.45196669,
    'longitude': -98.61370577,
    'altitude': 233.719,
    'heading': 90.0
}


class TestInitializeOrigin(unittest.TestCase):

    def __init__(self, expected_heading=0.0):
        """
        Initialize the test.

        :param float expected_heading: The heading the published origin should have, in
            degrees ENU. (default 0.0).
        """
        super().__init__()
        self.got_origin = False
        self.expected_heading = expected_heading

    def _yaw_from_quaternion(self, w, x, y, z):
        sc = 2 * ((w * z) + (x * y))
        cc = 1 - 2 * ((y * y) + (z * z))
        yaw = math.atan2(sc, cc)
        return yaw

    def waitForOrigin(self, publisher=None, msg=None, timeout=30.0):
        """
        Spin until an origin arrives, republishing msg while waiting.

        initialize_origin subscribes to the fix topics with volatile durability, so a
        fix published before its subscription is matched is never delivered. Publishing
        again while waiting covers that without relying on a fixed startup delay.
        """
        deadline = time.time() + timeout
        next_publish = 0.0
        while not self.got_origin and time.time() < deadline:
            if publisher is not None and time.time() >= next_publish:
                publisher.publish(msg)
                next_publish = time.time() + 0.5
            rclpy.spin_once(self.node, timeout_sec=0.01)
            time.sleep(0.01)
        self.assertTrue(self.got_origin, 'never received an origin on ' + ORIGIN_TOPIC)

    def subscribeToOrigin(self):
        self.assertIsNotNone(self.node)
        self.origin_class = get_msg_class(self.node, ORIGIN_TOPIC, blocking=True)
        if self.origin_class is None:
            self.node.get_logger().fatal(ORIGIN_TOPIC+' was never advertised')
        self.assertIsNotNone(self.origin_class)
        self.node.get_logger().info('Origin is a ' + str(self.origin_class) + ' message')
        self.assertIn(self.origin_class, ORIGIN_TYPES)
        self.test_stamp = False  # Enable this for auto origin
        self.got_origin = False
        return self.node.create_subscription(
            self.origin_class, ORIGIN_TOPIC,
            self.originCallback,
            QoSProfile(
                durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
                depth=10
            )
        )

    def originCallback(self, msg):
        self.assertIsNotNone(self.node)
        self.node.get_logger().info('Callback received a message.')
        self.got_origin = True
        if self.origin_class == PoseStamped:
            latitude = msg.pose.position.y
            longitude = msg.pose.position.x
            altitude = msg.pose.position.z
            yaw = self._yaw_from_quaternion(
                msg.pose.orientation.w,
                msg.pose.orientation.x,
                msg.pose.orientation.y,
                msg.pose.orientation.z)
            self.node.get_logger().info('Origin heading is %f; expected %f' % (
                math.degrees(yaw), self.expected_heading))
            self.assertAlmostEqual(yaw, math.radians(self.expected_heading))
        elif self.origin_class == GPSFix:
            self.node.get_logger().info('Status: %d' % msg.status.status)
            self.assertEqual(msg.status.status, GPSStatus.STATUS_FIX)
            latitude = msg.latitude
            longitude = msg.longitude
            altitude = msg.altitude
            self.assertAlmostEqual(msg.track, swri['heading'])
        elif self.origin_class == NavSatFix:
            self.node.get_logger().info('Status: %d' % msg.status.status)
            self.assertEqual(msg.status.status, NavSatStatus.STATUS_FIX)
            latitude = msg.latitude
            longitude = msg.longitude
            altitude = msg.altitude
        else:  # self.origin_class == GeoPose:
            latitude = msg.position.latitude
            longitude = msg.position.longitude
            altitude = msg.position.altitude
            yaw = self._yaw_from_quaternion(
                msg.pose.orientation.w,
                msg.pose.orientation.x,
                msg.pose.orientation.y,
                msg.pose.orientation.z)
            self.assertAlmostEqual(yaw, 0)
        self.assertEqual(msg.header.frame_id, '/far_field')
        if self.test_stamp:
            self.assertEqual(
                rclpy.time.Time.from_msg(msg.header.stamp).nanoseconds,
                rclpy.time.Time.from_msg(msg_stamp).nanoseconds
            )
        else:
            self.assertEqual(
                rclpy.time.Time.from_msg(msg.header.stamp).nanoseconds,
                0
            )
        self.assertAlmostEqual(longitude, swri['longitude'])
        self.assertAlmostEqual(latitude, swri['latitude'])
        self.assertAlmostEqual(altitude, swri['altitude'])
        self.node.destroy_node()


class TestInvalidOrigin(unittest.TestCase):

    def __init__(self):
        super().__init__()
        self.got_message = False

    def subscribeToOrigin(self):
        self.assertIsNotNone(self.node)
        self.origin_class = get_msg_class(self.node, ORIGIN_TOPIC, blocking=True)
        if self.origin_class is None:
            self.node.get_logger().fatal(ORIGIN_TOPIC+' was never advertised')
        self.assertIsNotNone(self.origin_class)
        self.node.get_logger().info('Origin is a ' + str(self.origin_class) + ' message')
        self.assertIn(self.origin_class, ORIGIN_TYPES)
        self.test_stamp = False  # Enable this for auto origin
        self.got_origin = False
        return self.node.create_subscription(
            self.origin_class, ORIGIN_TOPIC,
            self.originCallback,
            QoSProfile(
                durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
                depth=10
            )
        )

    def originCallback(self, msg):
        self.assertIsNotNone(self.node)
        self.got_message = True
        self.node.destroy_node()


class TestAutoOriginFromGPSFix(TestInitializeOrigin):

    def __init__(self, track=swri['heading'], err_track=0.0, expected_heading=0.0):
        """
        Publish a GPSFix and check the origin initialized from it.

        :param float track: The compass track of the published GPSFix in degrees.
        :param float err_track: The track uncertainty of the published GPSFix in degrees.
        :param float expected_heading: The heading the published origin should have, in
            degrees ENU.
        """
        super().__init__(expected_heading)
        self.node = rclpy.create_node('test_auto_origin_from_gps_fix')
        self.node.get_logger().info('Publishing a GPSFix with track %f, err_track %f' % (
            track, err_track))
        gps_pub = self.node.create_publisher(
            GPSFix, 'gps',
            QoSProfile(
                durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
                depth=2
            )
        )
        self.subscribeToOrigin()
        self.test_stamp = True
        gps_msg = GPSFix()
        gps_msg.status.status = GPSStatus.STATUS_FIX
        gps_msg.latitude = swri['latitude']
        gps_msg.longitude = swri['longitude']
        gps_msg.altitude = swri['altitude']
        gps_msg.track = track
        gps_msg.err_track = err_track
        gps_msg.header.stamp = msg_stamp
        self.waitForOrigin(gps_pub, gps_msg)


class TestAutoOriginFromGNSSFix(TestInitializeOrigin):

    def __init__(self, course=swri['heading'], err_course=0.0, expected_heading=0.0):
        """
        Publish a GNSSFix and check the origin initialized from it.

        :param float course: The course of the published GNSSFix in degrees from north.
        :param float err_course: The course uncertainty of the published GNSSFix in degrees.
        :param float expected_heading: The heading the published origin should have, in
            degrees ENU.
        """
        super().__init__(expected_heading)
        self.node = rclpy.create_node('test_auto_origin_from_gnss_fix')
        gnss_pub = self.node.create_publisher(GNSSFix, 'gnss_fix', 2)
        self.subscribeToOrigin()
        self.test_stamp = True
        gnss_msg = GNSSFix()
        gnss_msg.status.status = GPSStatus.STATUS_FIX
        gnss_msg.latitude = swri['latitude']
        gnss_msg.longitude = swri['longitude']
        gnss_msg.altitude = swri['altitude']
        gnss_msg.course_over_ground = math.radians(course)
        gnss_msg.err_course_over_ground = math.radians(err_course)
        gnss_msg.header.stamp = msg_stamp
        self.waitForOrigin(gnss_pub, gnss_msg)


class TestInvalidGPSFix(TestInvalidOrigin):

    def __init__(self):
        super().__init__()
        self.node = rclpy.create_node('test_invalid_gps_fix')
        gps_pub = self.node.create_publisher(GPSFix, 'gps', 2)
        self.subscribeToOrigin()
        self.test_stamp = True
        gps_msg = GPSFix()
        gps_msg.status.status = GPSStatus.STATUS_NO_FIX
        gps_msg.header.stamp = msg_stamp

        # There are two ways in which initialize_origin.py could fail due to getting
        # an invalid fix:  if it publishes an origin despite not getting a valid fix
        # or if it unsubscribes from the gps & fix topics without ever publishing
        # an origin.
        # This will test for those conditions by waiting until the node has
        # subscribed to the topic, then failing if either ROS shuts down, which
        # our subscriber will do if it gets an origin message, or if the number of
        # connections drops to zero, which means initialize_origin.py subscribed
        # but did not publish a message.
        timeout = time.time() + 2  # time out after 2 seconds, which should be plenty
        node_attached = False
        count = 0
        while not self.got_message and time.time() < timeout:
            if not node_attached and gps_pub.get_subscription_count() > 0:
                node_attached = True
            if node_attached and gps_pub.get_subscription_count() == 0:
                break
            count = gps_pub.get_subscription_count()
            gps_pub.publish(gps_msg)
            rclpy.spin_once(self.node, timeout_sec=0.01)
            time.sleep(0.01)

        self.assertFalse(self.got_message,
                         'initialize_origin should not have published an origin.')
        self.assertFalse(node_attached and count == 0,
                         'initialize_origin unsubscribed without getting a valid fix.')

        self.node.destroy_node()


class TestAutoOriginFromNavSatFix(TestInitializeOrigin):

    def __init__(self):
        super().__init__()
        self.node = rclpy.create_node('test_auto_origin_from_nav_sat_fix')
        nsf_pub = self.node.create_publisher(
            NavSatFix, 'fix',
            QoSProfile(
                durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
                depth=2
            )
        )
        self.subscribeToOrigin()
        self.test_stamp = True
        nsf_msg = NavSatFix()
        nsf_msg.status.status = NavSatStatus.STATUS_FIX
        nsf_msg.latitude = swri['latitude']
        nsf_msg.longitude = swri['longitude']
        nsf_msg.altitude = swri['altitude']
        nsf_msg.header.frame_id = '/far_field'
        nsf_msg.header.stamp = msg_stamp
        self.waitForOrigin(nsf_pub, nsf_msg)


class TestInvalidNavSatFix(TestInvalidOrigin):

    def __init__(self):
        super().__init__()
        self.node = rclpy.create_node('test_invalid_nav_sat_fix')
        nsf_pub = self.node.create_publisher(NavSatFix, 'fix', 2)
        self.subscribeToOrigin()
        self.test_stamp = True
        nsf_msg = NavSatFix()
        nsf_msg.status.status = NavSatStatus.STATUS_NO_FIX
        nsf_msg.header.frame_id = '/far_field'
        nsf_msg.header.stamp = msg_stamp

        # See documentation in testInvalidGPSFix.
        timeout = time.time() + 2  # time out after 2 seconds, which should be plenty
        node_attached = False
        count = 0
        while not self.got_message and time.time() < timeout:
            if not node_attached and nsf_pub.get_subscription_count() > 0:
                node_attached = True
            if node_attached and nsf_pub.get_subscription_count() == 0:
                break
            count = nsf_pub.get_subscription_count()
            nsf_pub.publish(nsf_msg)
            rclpy.spin_once(self.node, timeout_sec=0.01)
            time.sleep(0.01)

        self.assertFalse(self.got_message,
                         'initialize_origin should not have published an origin.')
        self.assertFalse(node_attached and count == 0,
                         'initialize_origin unsubscribed without getting a valid fix.')

        self.node.destroy_node()


class TestManualOrigin(TestInitializeOrigin):

    def __init__(self, expected_heading=0.0):
        super().__init__(expected_heading)
        self.node = rclpy.create_node('test_manual_origin')
        self.subscribeToOrigin()
        self.waitForOrigin()


if __name__ == '__main__':
    # No wait for the node under test here: subscribeToOrigin() blocks until it
    # advertises /local_xy_origin, and the fixes these tests publish are either
    # latched or published in a loop until they are picked up.
    rclpy.init()

    # Any arguments after the mode are floats passed on to the test's constructor.
    args = [float(arg) for arg in sys.argv[2:]]
    if sys.argv[1] == 'auto_gps':
        test = TestAutoOriginFromGPSFix(*args)
    elif sys.argv[1] == 'auto_gnss':
        test = TestAutoOriginFromGNSSFix(*args)
    elif sys.argv[1] == 'auto_navsat':
        test = TestAutoOriginFromNavSatFix()
    elif sys.argv[1] == 'invalid_gps':
        test = TestInvalidGPSFix()
    elif sys.argv[1] == 'invalid_navsat':
        test = TestInvalidNavSatFix()
    elif sys.argv[1] == 'manual':
        test = TestManualOrigin(*args)

    rclpy.shutdown()
