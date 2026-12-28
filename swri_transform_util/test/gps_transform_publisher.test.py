#!/usr/bin/env python3
# *****************************************************************************
#
# Copyright (c) 2026, Southwest Research Institute® (SwRI®)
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
#
# *****************************************************************************

"""gps_transform_publisher publishes a TF only for fixes with a position."""

import math
import time
import unittest

from geometry_msgs.msg import PoseStamped
from gps_msgs.msg import GPSFix
from gps_msgs.msg import GPSStatus
import launch
from launch_ros.actions import ComposableNodeContainer
from launch_ros.actions import Node
from launch_ros.descriptions import ComposableNode
import launch_testing
import launch_testing.actions
import pytest
import rclpy
from rclpy.qos import DurabilityPolicy
from rclpy.qos import QoSProfile
from tf2_msgs.msg import TFMessage

try:
    from gps_msgs.msg import GNSSFix
except ImportError:
    # gps_msgs 4.1.0 added this, and not every distro has it yet.
    GNSSFix = None

ORIGIN_LAT = 29.45
ORIGIN_LON = -98.61


@pytest.mark.launch_test
def generate_test_description():
    container = ComposableNodeContainer(
        name='gps_transform_publisher_container',
        namespace='',
        package='rclcpp_components',
        executable='component_container',
        composable_node_descriptions=[
            ComposableNode(
                package='swri_transform_util',
                plugin='swri_transform_util::GpsTransformPublisher',
                name='gps_transform_publisher',
                parameters=[{'parent_frame_id': 'map', 'child_frame_id': 'base_link'}]),
            # This one never receives a track or an altitude.
            ComposableNode(
                package='swri_transform_util',
                plugin='swri_transform_util::GpsTransformPublisher',
                name='position_only_publisher',
                parameters=[{'parent_frame_id': 'map', 'child_frame_id': 'position_only'}],
                remappings=[
                    ('gps', 'position_only_gps'), ('gnss_fix', 'position_only_gnss_fix')]),
            # This one receives both kinds of messages.
            ComposableNode(
                package='swri_transform_util',
                plugin='swri_transform_util::GpsTransformPublisher',
                name='gnss_publisher',
                parameters=[{'parent_frame_id': 'map', 'child_frame_id': 'gnss_link'}],
                remappings=[('gps', 'both_gps'), ('gnss_fix', 'both_gnss_fix')]),
        ],
        output='screen',
    )
    # TransformManager only resolves wgs84 to a frame that is already in /tf,
    # as map is in a real system, so put it there.
    map_in_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        arguments=['--frame-id', 'map', '--child-frame-id', 'gps_test_anchor'],
    )
    return launch.LaunchDescription([
        container,
        map_in_tf,
        launch_testing.actions.ReadyToTest(),
    ]), {'container': container}


def gps_fix(latitude, longitude, status=GPSStatus.STATUS_FIX, track=0.0, altitude=0.0):
    fix = GPSFix()
    fix.status.status = status
    fix.latitude = latitude
    fix.longitude = longitude
    fix.altitude = altitude
    fix.track = track
    return fix


def gnss_fix(latitude, longitude, course=0.0, altitude=0.0):
    """Return a GNSSFix, with its course in radians clockwise from north."""
    fix = GNSSFix()
    fix.status.status = GPSStatus.STATUS_FIX
    fix.latitude = latitude
    fix.longitude = longitude
    fix.altitude = altitude
    fix.course_over_ground = course
    return fix


class GpsTransformPublisherTest(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node('test_gps_transform_publisher')

        # The origin makes map a local XY frame at ORIGIN_LAT, ORIGIN_LON.
        origin = PoseStamped()
        origin.header.frame_id = 'map'
        origin.pose.position.y = ORIGIN_LAT
        origin.pose.position.x = ORIGIN_LON
        origin.pose.orientation.w = 1.0
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        cls.origin_pub = cls.node.create_publisher(PoseStamped, '/local_xy_origin', latched)
        cls.origin_pub.publish(origin)

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def spin_for(self, seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.05)

    def check_transform(self, topic, child_frame, stamp, fix, yaw, altitude):
        """Publish a fix until its transform comes back, and check the transform."""
        fix.header.stamp.sec = stamp
        transforms = []

        def on_tf(msg):
            transforms.extend(
                t for t in msg.transforms
                if t.child_frame_id == child_frame and t.header.stamp.sec == stamp)

        subscription = self.node.create_subscription(TFMessage, '/tf', on_tf, 100)
        publisher = self.node.create_publisher(type(fix), topic, 10)
        deadline = time.monotonic() + 15.0
        next_publish = 0.0
        while not transforms and time.monotonic() < deadline:
            if time.monotonic() >= next_publish:
                publisher.publish(fix)
                next_publish = time.monotonic() + 0.5
            rclpy.spin_once(self.node, timeout_sec=0.05)
        self.node.destroy_subscription(subscription)
        self.node.destroy_publisher(publisher)
        self.assertTrue(transforms, f'no transform for {child_frame}')

        transform = transforms[0].transform
        self.assertAlmostEqual(0.0, transform.translation.x, delta=1e-3)
        self.assertAlmostEqual(0.0, transform.translation.y, delta=1e-3)
        self.assertAlmostEqual(altitude, transform.translation.z, delta=1e-6)
        self.assertAlmostEqual(math.sin(yaw / 2.0), transform.rotation.z, delta=1e-6)
        self.assertAlmostEqual(math.cos(yaw / 2.0), transform.rotation.w, delta=1e-6)

    def test_missing_values_default_to_zero(self):
        self.check_transform(
            'position_only_gps', 'position_only', 1,
            gps_fix(ORIGIN_LAT, ORIGIN_LON, track=math.nan, altitude=math.nan),
            yaw=0.0, altitude=0.0)

    def test_missing_values_use_the_last_known_ones(self):
        # A track of 30 degrees from north is a yaw of 60 degrees from east.
        cases = [
            (30.0, 200.0, 60.0, 200.0),
            (math.nan, 210.0, 60.0, 210.0),
            (50.0, math.nan, 40.0, 210.0),
            (math.inf, math.inf, 40.0, 210.0),
        ]
        for stamp, (track, altitude, yaw, expected_altitude) in enumerate(cases, start=1):
            with self.subTest(track=track, altitude=altitude):
                self.check_transform(
                    'gps', 'base_link', stamp,
                    gps_fix(ORIGIN_LAT, ORIGIN_LON, track=track, altitude=altitude),
                    yaw=math.radians(yaw), altitude=expected_altitude)

    @unittest.skipIf(GNSSFix is None, 'gps_msgs has no GNSSFix')
    def test_gnss_fixes_move_the_frame(self):
        # A course of 30 degrees from north is a yaw of 60 degrees from east.
        cases = [
            (math.radians(30.0), 200.0, 60.0, 200.0),
            (math.nan, 210.0, 60.0, 210.0),
            (math.radians(300.0), math.nan, 150.0, 210.0),
        ]
        for stamp, (course, altitude, yaw, expected_altitude) in enumerate(cases, start=1):
            with self.subTest(course=course, altitude=altitude):
                self.check_transform(
                    'both_gnss_fix', 'gnss_link', stamp,
                    gnss_fix(ORIGIN_LAT, ORIGIN_LON, course=course, altitude=altitude),
                    yaw=math.radians(yaw), altitude=expected_altitude)

    @unittest.skipIf(GNSSFix is None, 'gps_msgs has no GNSSFix')
    def test_prefers_gnss_fixes_while_they_are_published(self):
        stamps = []

        def on_tf(msg):
            stamps.extend(
                t.header.stamp.sec for t in msg.transforms if t.child_frame_id == 'gnss_link')

        self.node.create_subscription(TFMessage, '/tf', on_tf, 100)
        gps_pub = self.node.create_publisher(GPSFix, 'both_gps', 10)
        gnss_pub = self.node.create_publisher(GNSSFix, 'both_gnss_fix', 10)
        gps = gps_fix(ORIGIN_LAT, ORIGIN_LON)
        gps.header.stamp.sec = 100
        gnss = gnss_fix(ORIGIN_LAT, ORIGIN_LON)
        gnss.header.stamp.sec = 200

        def publish_until(stamp, publishers):
            deadline = time.monotonic() + 15.0
            while stamp not in stamps and time.monotonic() < deadline:
                for publisher, fix in publishers:
                    publisher.publish(fix)
                self.spin_for(0.2)
            self.assertIn(stamp, stamps)

        # Each one is used if it's the only one.
        publish_until(100, [(gps_pub, gps)])
        publish_until(200, [(gnss_pub, gnss)])

        self.spin_for(0.5)
        stamps.clear()
        for _ in range(5):
            gps_pub.publish(gps)
            gnss_pub.publish(gnss)
            self.spin_for(0.2)
        self.assertIn(200, stamps)
        self.assertNotIn(100, stamps)

        # The other publisher still exists, but its messages have stopped.
        publish_until(100, [(gps_pub, gps)])

    def test_only_fixes_with_a_position_move_the_frame(self, proc_output, container):
        transforms = []

        def on_tf(msg):
            transforms.extend(t for t in msg.transforms if t.child_frame_id == 'base_link')

        self.node.create_subscription(TFMessage, '/tf', on_tf, 100)
        gps_pub = self.node.create_publisher(GPSFix, 'gps', 10)

        # Publish a valid fix at the origin until its transform comes back.
        deadline = time.monotonic() + 30.0
        while not transforms and time.monotonic() < deadline:
            gps_pub.publish(gps_fix(ORIGIN_LAT, ORIGIN_LON))
            self.spin_for(0.5)
        self.assertTrue(transforms, 'no transform for a valid GPSFix')

        # Then fixes with no position: no fix at 0N 0E, and a NaN position
        # that claims a fix. Neither may move base_link.
        transforms.clear()
        for _ in range(5):
            gps_pub.publish(gps_fix(0.0, 0.0, GPSStatus.STATUS_NO_FIX))
            gps_pub.publish(gps_fix(math.nan, ORIGIN_LON))
            gps_pub.publish(gps_fix(ORIGIN_LAT, math.nan))
            self.spin_for(0.2)
        self.spin_for(1.0)
        for t in transforms:
            translation = t.transform.translation
            self.assertTrue(
                math.isfinite(translation.x) and math.isfinite(translation.y),
                f'base_link moved to a non-finite position: {translation}')
            self.assertLess(
                math.hypot(translation.x, translation.y), 1.0,
                f'base_link moved away from the origin: {translation}')

        # tf2 rejects NaN transforms with an error; none should have reached it.
        text = ''.join(output.text.decode() for output in proc_output[container])
        self.assertNotIn('TF_NAN_INPUT', text)
