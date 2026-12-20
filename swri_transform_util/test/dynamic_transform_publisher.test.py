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

"""dynamic_transform_publisher uses the node's clock and accepts half turns."""

import math
import time
import unittest

import launch
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode
import launch_testing
import launch_testing.actions
import pytest
import rclpy
from rosgraph_msgs.msg import Clock
from tf2_msgs.msg import TFMessage

SIM_TIME = 1000
STAMP_OFFSET = 2.5


def publisher(child_frame, **parameters):
    return ComposableNode(
        package='swri_transform_util',
        plugin='swri_transform_util::DynamicTransformPublisher',
        name=f'{child_frame}_publisher',
        parameters=[{'parent_frame': 'map', 'child_frame': child_frame, **parameters}])


@pytest.mark.launch_test
def generate_test_description():
    container = ComposableNodeContainer(
        name='dynamic_transform_publisher_container',
        namespace='',
        package='rclcpp_components',
        executable='component_container',
        composable_node_descriptions=[
            publisher('sim_time', use_sim_time=True, stamp_offset=STAMP_OFFSET),
            publisher('half_turn', yaw=math.pi),
            # Pi is often rounded up.
            publisher('rounded_half_turn', yaw=-3.1416),
        ],
        output='screen',
    )
    return launch.LaunchDescription([
        container,
        launch_testing.actions.ReadyToTest(),
    ])


class DynamicTransformPublisherTest(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node('test_dynamic_transform_publisher')

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def wait_for_transform(self, child_frame, condition=lambda transform: True):
        """Return the first transform of a frame that meets a condition."""
        matches = []
        stamps = set()

        def on_tf(msg):
            for transform in msg.transforms:
                if transform.child_frame_id == child_frame:
                    stamps.add(transform.header.stamp.sec)
                    if condition(transform):
                        matches.append(transform)

        # The simulated time stands still. Keep publishing it, since the
        # publisher may not have subscribed yet.
        clock_pub = self.node.create_publisher(Clock, '/clock', 1)
        clock = Clock()
        clock.clock.sec = SIM_TIME
        subscription = self.node.create_subscription(TFMessage, '/tf', on_tf, 100)

        deadline = time.monotonic() + 30.0
        next_publish = 0.0
        while not matches and time.monotonic() < deadline:
            if time.monotonic() >= next_publish:
                clock_pub.publish(clock)
                next_publish = time.monotonic() + 0.1
            rclpy.spin_once(self.node, timeout_sec=0.05)
        self.node.destroy_subscription(subscription)
        self.node.destroy_publisher(clock_pub)

        self.assertTrue(
            matches, f'no matching transform for {child_frame}; stamps seen: {sorted(stamps)}')
        return matches[0]

    def test_stamps_use_sim_time(self):
        # The publisher stamps transforms near 0 until it receives the time.
        transform = self.wait_for_transform(
            'sim_time', lambda t: SIM_TIME <= t.header.stamp.sec < SIM_TIME + 100)
        stamp = transform.header.stamp
        self.assertAlmostEqual(
            SIM_TIME + STAMP_OFFSET, stamp.sec + stamp.nanosec * 1e-9, delta=1e-6)

    def test_accepts_half_turns(self):
        for child_frame in ('half_turn', 'rounded_half_turn'):
            with self.subTest(child_frame=child_frame):
                rotation = self.wait_for_transform(child_frame).transform.rotation
                self.assertAlmostEqual(1.0, abs(rotation.z), delta=1e-9)
                self.assertAlmostEqual(0.0, rotation.w, delta=1e-5)
