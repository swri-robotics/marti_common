// *****************************************************************************
//
// Copyright (c) 2026, Southwest Research Institute® (SwRI®)
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//     * Redistributions of source code must retain the above copyright
//       notice, this list of conditions and the following disclaimer.
//     * Redistributions in binary form must reproduce the above copyright
//       notice, this list of conditions and the following disclaimer in the
//       documentation and/or other materials provided with the distribution.
//     * Neither the name of the Southwest Research Institute® (SwRI®) nor the
//       names of its contributors may be used to endorse or promote products
//       derived from this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY
// DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
// (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
// LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND
// ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
// (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS
// SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
//
// *****************************************************************************
#include <cmath>
#include <memory>
#include <vector>

#include <marti_nav_msgs/msg/route_position.hpp>
#include <marti_nav_msgs/msg/route_speed_array.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2/LinearMath/Vector3.hpp>

#include "gtest/gtest.h"
#include "swri_route_util/route.h"
#include "swri_route_util/route_point.h"
#include "swri_route_util/route_speeds.h"

namespace sru = swri_route_util;

namespace
{
/// The distance the vehicle described by @p parameters is taken to reach from
/// its origin, as reported for an obstacle that is near but not touching it.
double VehicleRadius(const sru::SpeedForObstaclesParameters & parameters)
{
  // The obstacles are only checked against the points after the vehicle's.
  sru::Route route;
  for (const char * id : {"start", "checked"}) {
    sru::RoutePoint point;
    point.setId(id);
    point.setPosition(tf2::Vector3(0.0, 0.0, 0.0));
    route.points.push_back(point);
  }
  marti_nav_msgs::msg::RoutePosition position;
  position.id = "start";

  // A wall 10 m away, so the closest point is straight ahead on the x axis.
  sru::ObstacleData wall;
  wall.center = tf2::Vector3(10.0, 0.0, 0.0);
  wall.radius = 1.0;
  wall.polygon = {tf2::Vector3(10.0, -1.0, 0.0), tf2::Vector3(10.0, 1.0, 0.0)};

  marti_nav_msgs::msg::RouteSpeedArray speeds;
  std::vector<sru::DistanceReport> reports;
  sru::speedsForObstacles(speeds, reports, route, position, {wall}, parameters);

  EXPECT_EQ(1u, reports.size());
  if (reports.size() != 1) {
    return std::nan("");
  }
  EXPECT_FALSE(reports[0].collision);
  return reports[0].vehicle_point.length();
}

sru::SpeedForObstaclesParameters Vehicle(double front, double rear, double left, double right)
{
  sru::SpeedForObstaclesParameters parameters(nullptr);
  parameters.origin_to_front_m_ = front;
  parameters.origin_to_rear_m_ = rear;
  parameters.origin_to_left_m_ = left;
  parameters.origin_to_right_m_ = right;
  return parameters;
}
}  // namespace

TEST(SpeedsForObstacles, VehicleRadiusReachesTheFarthestCorner)
{
  // Each vehicle's farthest corner is a 3-4-5 triangle from its origin.
  EXPECT_DOUBLE_EQ(5.0, VehicleRadius(Vehicle(4.0, 1.0, 3.0, 1.0)));  // Front left
  EXPECT_DOUBLE_EQ(5.0, VehicleRadius(Vehicle(4.0, 1.0, 1.0, 3.0)));  // Front right
  EXPECT_DOUBLE_EQ(5.0, VehicleRadius(Vehicle(1.0, 4.0, 3.0, 1.0)));  // Rear left
  EXPECT_DOUBLE_EQ(5.0, VehicleRadius(Vehicle(1.0, 4.0, 1.0, 3.0)));  // Rear right
}

class ObstacleParameters : public testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  static sru::SpeedForObstaclesParameters Load(const std::vector<rclcpp::Parameter> & overrides)
  {
    sru::SpeedForObstaclesParameters parameters(
      std::make_shared<rclcpp::Node>(
        "obstacle_parameters_test", rclcpp::NodeOptions().parameter_overrides(overrides)));
    parameters.loadFromRosParam();
    return parameters;
  }
};

TEST_F(ObstacleParameters, UnsetParametersKeepTheirDefaults)
{
  const sru::SpeedForObstaclesParameters defaults(nullptr);
  const sru::SpeedForObstaclesParameters loaded = Load({});
  EXPECT_DOUBLE_EQ(defaults.origin_to_front_m_, loaded.origin_to_front_m_);
  EXPECT_DOUBLE_EQ(defaults.origin_to_rear_m_, loaded.origin_to_rear_m_);
  EXPECT_DOUBLE_EQ(defaults.origin_to_left_m_, loaded.origin_to_left_m_);
  EXPECT_DOUBLE_EQ(defaults.origin_to_right_m_, loaded.origin_to_right_m_);
  EXPECT_DOUBLE_EQ(defaults.max_distance_m_, loaded.max_distance_m_);
  EXPECT_DOUBLE_EQ(defaults.min_distance_m_, loaded.min_distance_m_);
  EXPECT_DOUBLE_EQ(defaults.max_speed_, loaded.max_speed_);
  EXPECT_DOUBLE_EQ(defaults.min_speed_, loaded.min_speed_);
  EXPECT_DOUBLE_EQ(defaults.stop_buffer_m_, loaded.stop_buffer_m_);
}

TEST_F(ObstacleParameters, ParametersCanBeFractions)
{
  std::vector<rclcpp::Parameter> overrides;
  overrides.emplace_back("origin_to_front_m", 2.5);
  overrides.emplace_back("origin_to_rear_m", 1.25);
  overrides.emplace_back("origin_to_left_m", 0.75);
  overrides.emplace_back("origin_to_right_m", 0.5);
  overrides.emplace_back("max_distance_m", 20.5);
  overrides.emplace_back("min_distance_m", 1.5);
  overrides.emplace_back("max_speed", 12.5);
  overrides.emplace_back("min_speed", 0.25);
  overrides.emplace_back("stop_buffer_m", 3.5);
  const sru::SpeedForObstaclesParameters loaded = Load(overrides);
  EXPECT_DOUBLE_EQ(2.5, loaded.origin_to_front_m_);
  EXPECT_DOUBLE_EQ(1.25, loaded.origin_to_rear_m_);
  EXPECT_DOUBLE_EQ(0.75, loaded.origin_to_left_m_);
  EXPECT_DOUBLE_EQ(0.5, loaded.origin_to_right_m_);
  EXPECT_DOUBLE_EQ(20.5, loaded.max_distance_m_);
  EXPECT_DOUBLE_EQ(1.5, loaded.min_distance_m_);
  EXPECT_DOUBLE_EQ(12.5, loaded.max_speed_);
  EXPECT_DOUBLE_EQ(0.25, loaded.min_speed_);
  EXPECT_DOUBLE_EQ(3.5, loaded.stop_buffer_m_);
}

/// Only integers used to be accepted, so existing configurations have them.
TEST_F(ObstacleParameters, ParametersCanBeIntegers)
{
  const sru::SpeedForObstaclesParameters loaded = Load({{"origin_to_front_m", 3}});
  EXPECT_DOUBLE_EQ(3.0, loaded.origin_to_front_m_);
}

TEST_F(ObstacleParameters, ParametersCannotBeStrings)
{
  using rclcpp::exceptions::InvalidParameterTypeException;
  EXPECT_THROW(Load({{"origin_to_front_m", "3"}}), InvalidParameterTypeException);
}
