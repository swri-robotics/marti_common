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

"""obstacle_transformer publishes obstacles transformed into its output frame."""

import math
import time
import unittest

from geometry_msgs.msg import Point
from geometry_msgs.msg import PoseStamped
import launch
from launch_ros.actions import ComposableNodeContainer
from launch_ros.actions import Node
from launch_ros.descriptions import ComposableNode
import launch_testing
import launch_testing.actions
from marti_nav_msgs.msg import Obstacle
from marti_nav_msgs.msg import ObstacleArray
import pytest
import rclpy
from rclpy.qos import DurabilityPolicy
from rclpy.qos import QoSProfile

ORIGIN_LAT = 29.45
ORIGIN_LON = -98.61

# The length of a degree at ORIGIN_LAT
METERS_PER_DEGREE_LAT = 110843.5
METERS_PER_DEGREE_LON = 97013.8


@pytest.mark.launch_test
def generate_test_description():
    container = ComposableNodeContainer(
        name='obstacle_transformer_container',
        namespace='',
        package='rclcpp_components',
        executable='component_container',
        composable_node_descriptions=[
            ComposableNode(
                package='swri_transform_util',
                plugin='swri_transform_util::ObstacleTransformer',
                name='obstacles_to_map',
                parameters=[{'output_frame': 'map'}],
                remappings=[('viz_array', 'viz_map')]),
            ComposableNode(
                package='swri_transform_util',
                plugin='swri_transform_util::ObstacleTransformer',
                name='obstacles_to_wgs84',
                parameters=[{'output_frame': '/wgs84'}],
                remappings=[('viz_array', 'viz_wgs84')]),
        ],
        output='screen',
    )
    # base_link is at (10, 5) in map, facing along map's y axis.
    base_link_in_map = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        arguments=[
            '--x', '10.0', '--y', '5.0', '--yaw', str(math.pi / 2),
            '--frame-id', 'map', '--child-frame-id', 'base_link'],
    )
    return launch.LaunchDescription([
        container,
        base_link_in_map,
        launch_testing.actions.ReadyToTest(),
    ])


class ObstacleTransformerTest(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node('test_obstacle_transformer')

        # The origin makes map a local XY frame at ORIGIN_LAT, ORIGIN_LON.
        origin = PoseStamped()
        origin.header.frame_id = 'map'
        origin.pose.position.y = ORIGIN_LAT
        origin.pose.position.x = ORIGIN_LON
        origin.pose.orientation.w = 1.0
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        cls.origin_pub = cls.node.create_publisher(PoseStamped, '/local_xy_origin', latched)
        cls.origin_pub.publish(origin)

        cls.obstacle_pub = cls.node.create_publisher(ObstacleArray, 'object_array', 1)

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def transformed_obstacle(self, topic):
        """Publish an obstacle in base_link until it comes back on a topic."""
        received = []
        subscription = self.node.create_subscription(ObstacleArray, topic, received.append, 1)

        # The obstacle's only point is at (2, 2) in base_link, so (8, 7) in map.
        obstacle = Obstacle()
        obstacle.id = 'box'
        obstacle.pose.position.x = 1.0
        obstacle.pose.position.y = 2.0
        obstacle.pose.orientation.w = 1.0
        obstacle.polygon = [Point(x=1.0, y=0.0)]
        obstacles = ObstacleArray()
        obstacles.header.frame_id = 'base_link'
        obstacles.obstacles = [obstacle]

        deadline = time.monotonic() + 30.0
        next_publish = 0.0
        while not received and time.monotonic() < deadline:
            if time.monotonic() >= next_publish:
                self.obstacle_pub.publish(obstacles)
                next_publish = time.monotonic() + 0.5
            rclpy.spin_once(self.node, timeout_sec=0.05)
        self.node.destroy_subscription(subscription)

        self.assertTrue(received, f'no obstacles on {topic}')
        self.assertEqual(1, len(received[0].obstacles))
        self.assertEqual('box', received[0].obstacles[0].id)
        self.assertEqual(1, len(received[0].obstacles[0].polygon))
        return received[0]

    def test_transforms_to_a_tf_frame(self):
        obstacles = self.transformed_obstacle('viz_map')
        self.assertEqual('map', obstacles.header.frame_id)
        point = obstacles.obstacles[0].polygon[0]
        self.assertAlmostEqual(8.0, point.x, delta=1e-6)
        self.assertAlmostEqual(7.0, point.y, delta=1e-6)

    def test_transforms_to_wgs84(self):
        obstacles = self.transformed_obstacle('viz_wgs84')
        self.assertEqual('/wgs84', obstacles.header.frame_id)
        point = obstacles.obstacles[0].polygon[0]
        # 1e-7 degrees is about a centimeter.
        self.assertAlmostEqual(ORIGIN_LON + 8.0 / METERS_PER_DEGREE_LON, point.x, delta=1e-7)
        self.assertAlmostEqual(ORIGIN_LAT + 7.0 / METERS_PER_DEGREE_LAT, point.y, delta=1e-7)
