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
#include <cstring>
#include <memory>
#include <new>
#include <ostream>
#include <string>
#include <vector>

#include <marti_nav_msgs/msg/obstacle_array.hpp>
#include <marti_nav_msgs/msg/route_position.hpp>
#include <marti_nav_msgs/msg/route_speed_array.hpp>
#include <marti_nav_msgs/msg/tracked_object_array.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2/LinearMath/Vector3.hpp>

#include "gtest/gtest.h"
#include "swri_route_util/route.hpp"
#include "swri_route_util/route_point.hpp"
#include "swri_route_util/route_speeds.hpp"
#include "swri_transform_util/transform.hpp"

// Print tf2 vectors and quaternions in failed checks, instead of their bytes.
namespace tf2
{
void PrintTo(const Vector3 & v, std::ostream * os)
{
  *os << "(" << v.x() << ", " << v.y() << ", " << v.z() << ")";
}
}  // namespace tf2

namespace sru = swri_route_util;

namespace
{
struct Result
{
  marti_nav_msgs::msg::RouteSpeedArray speeds;
  std::vector<sru::DistanceReport> reports;
};

/// Check @p obstacles against a vehicle at the origin.
Result CheckObstacles(
  const std::vector<sru::ObstacleData> & obstacles,
  const sru::SpeedForObstaclesParameters & parameters)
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

  Result result;
  sru::speedsForObstacles(
    result.speeds, result.reports, route, position, obstacles, parameters);
  return result;
}

/// The distance the vehicle described by @p parameters is taken to reach from
/// its origin, as reported for an obstacle that is near but not touching it.
double VehicleRadius(const sru::SpeedForObstaclesParameters & parameters)
{
  // A wall 10 m away, so the closest point is straight ahead on the x axis.
  sru::ObstacleData wall;
  wall.center = tf2::Vector3(10.0, 0.0, 0.0);
  wall.radius = 1.0;
  wall.polygon = {tf2::Vector3(10.0, -1.0, 0.0), tf2::Vector3(10.0, 1.0, 0.0)};

  const std::vector<sru::DistanceReport> reports = CheckObstacles({wall}, parameters).reports;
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

/// An obstacle centered at @p x on the x axis. @p polygon is relative to it.
std::vector<sru::ObstacleData> Obstacle(double x, const std::vector<tf2::Vector3> & polygon)
{
  marti_nav_msgs::msg::TrackedObjectArray msg;
  msg.objects.resize(1);
  msg.objects[0].pose.pose.position.x = x;
  for (const tf2::Vector3 & point : polygon) {
    msg.objects[0].polygon.emplace_back();
    msg.objects[0].polygon.back().x = point.x();
    msg.objects[0].polygon.back().y = point.y();
  }
  std::vector<sru::ObstacleData> obstacles;
  sru::generateObstacleData(obstacles, swri_transform_util::Transform(), msg);
  return obstacles;
}

/// Expect @p obstacles to only be @p x ahead of a vehicle with a radius of 5 m,
/// and to slow it to @p speed.
void ExpectSlowedBy(const std::vector<sru::ObstacleData> & obstacles, double x, double speed)
{
  sru::SpeedForObstaclesParameters parameters = Vehicle(4.0, 1.0, 3.0, 1.0);
  parameters.min_distance_m_ = 1.0;
  parameters.max_distance_m_ = 11.0;
  parameters.min_speed_ = 0.0;
  parameters.max_speed_ = 10.0;
  const Result result = CheckObstacles(obstacles, parameters);
  ASSERT_EQ(1u, result.reports.size());
  EXPECT_FALSE(result.reports[0].collision);
  EXPECT_DOUBLE_EQ(5.0, result.reports[0].vehicle_point.x());
  EXPECT_DOUBLE_EQ(x, result.reports[0].obstacle_point.x());
  EXPECT_DOUBLE_EQ(x - 5.0, result.reports[0].distance);
  ASSERT_EQ(1u, result.speeds.speeds.size());
  EXPECT_DOUBLE_EQ(speed, result.speeds.speeds[0].speed);
}

/// Expect @p obstacles to stop a vehicle with a radius of 5 m.
void ExpectStoppedBy(const std::vector<sru::ObstacleData> & obstacles)
{
  const Result result = CheckObstacles(obstacles, Vehicle(4.0, 1.0, 3.0, 1.0));
  ASSERT_EQ(1u, result.reports.size());
  EXPECT_TRUE(result.reports[0].collision);
  EXPECT_LE(result.reports[0].distance, 0.0);
  ASSERT_EQ(3u, result.speeds.speeds.size());
  for (const auto & speed : result.speeds.speeds) {
    EXPECT_DOUBLE_EQ(0.0, speed.speed);
  }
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

TEST(DistanceReport, DefaultsToZero)
{
  // Build the report on top of garbage, so that any member the constructor
  // leaves alone shows up.
  alignas(sru::DistanceReport) unsigned char buffer[sizeof(sru::DistanceReport)];
  std::memset(buffer, 0xff, sizeof(buffer));
  const sru::DistanceReport * report = new (buffer) sru::DistanceReport();
  EXPECT_FALSE(report->near);
  EXPECT_FALSE(report->collision);
  EXPECT_EQ(0u, report->route_index);
  EXPECT_EQ(tf2::Vector3(0.0, 0.0, 0.0), report->vehicle_point);
  EXPECT_EQ(tf2::Vector3(0.0, 0.0, 0.0), report->obstacle_point);
  EXPECT_EQ(0.0, report->distance);
  report->~DistanceReport();
}

TEST(GenerateObstacleData, ConvertsObstacleArrays)
{
  marti_nav_msgs::msg::ObstacleArray msg;
  msg.obstacles.resize(1);
  msg.obstacles[0].pose.position.x = 10.0;
  for (const double y : {-3.0, 3.0}) {
    msg.obstacles[0].polygon.emplace_back();
    msg.obstacles[0].polygon.back().x = 4.0;
    msg.obstacles[0].polygon.back().y = y;
  }

  // This overload's declaration didn't match its definition, so calling it
  // failed to link.
  std::vector<sru::ObstacleData> obstacles;
  sru::generateObstacleData(obstacles, swri_transform_util::Transform(), msg);
  ASSERT_EQ(1u, obstacles.size());
  EXPECT_DOUBLE_EQ(10.0, obstacles[0].center.x());
  EXPECT_DOUBLE_EQ(5.0, obstacles[0].radius);
  ASSERT_EQ(2u, obstacles[0].polygon.size());
  EXPECT_DOUBLE_EQ(14.0, obstacles[0].polygon[0].x());
  EXPECT_DOUBLE_EQ(-3.0, obstacles[0].polygon[0].y());
  EXPECT_DOUBLE_EQ(14.0, obstacles[0].polygon[1].x());
  EXPECT_DOUBLE_EQ(3.0, obstacles[0].polygon[1].y());
}

// The vehicle's edge is 5 m from its origin, and its speed limit in m/s is 1
// less than its distance to the obstacle in meters.
TEST(SpeedsForObstacles, ObstaclesWithoutAPolygonAreAtTheirCenter)
{
  ExpectSlowedBy(Obstacle(10.0, {}), 10.0, 4.0);
  ExpectStoppedBy(Obstacle(4.0, {}));
  EXPECT_TRUE(CheckObstacles(Obstacle(100.0, {}), Vehicle(4.0, 1.0, 3.0, 1.0)).reports.empty());
}

TEST(SpeedsForObstacles, ObstaclesWithoutAPolygonExtendToTheirRadius)
{
  std::vector<sru::ObstacleData> obstacles = Obstacle(10.0, {});
  obstacles[0].radius = 2.0;
  ExpectSlowedBy(obstacles, 8.0, 2.0);
  obstacles[0].radius = 6.0;
  ExpectStoppedBy(obstacles);
}

TEST(SpeedsForObstacles, ObstaclesCanBeASinglePoint)
{
  ExpectSlowedBy(Obstacle(10.0, {{-2.0, 0.0, 0.0}}), 8.0, 2.0);
  ExpectSlowedBy(Obstacle(10.0, {{2.0, 0.0, 0.0}}), 12.0, 6.0);
  ExpectStoppedBy(Obstacle(10.0, {{-6.0, 0.0, 0.0}}));
}

TEST(SpeedsForObstacles, ObstaclesCanBePolygons)
{
  const std::vector<tf2::Vector3> square =
  {{-2.0, -2.0, 0.0}, {2.0, -2.0, 0.0}, {2.0, 2.0, 0.0}, {-2.0, 2.0, 0.0}};
  ExpectSlowedBy(Obstacle(10.0, square), 8.0, 2.0);
  ExpectStoppedBy(Obstacle(6.0, square));
}

class SpeedsForCurvature : public testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  /// The speeds for @p route with a curvature filter of @p filter_size, and a
  /// lateral acceleration of 0.2 m/s^2.
  /// If @p use_curve is true, the speed comes from a curve that allows
  /// 10 m/s on a straight route instead.
  static std::vector<double> Speeds(
    const sru::Route & route, double filter_size, bool use_curve = false)
  {
    sru::SpeedForCurvatureParameters parameters(
      std::make_shared<rclcpp::Node>("speeds_for_curvature_test"));
    parameters.curvature_filter_size_ = filter_size;
    if (use_curve) {
      parameters.use_speed_from_accel_constant_ = false;
      parameters.speed_curve_.setInterpolationType(swri_math_util::Interpolation1D::LINEAR);
      parameters.speed_curve_.appendPoint(0.0, 10.0);
      parameters.speed_curve_.appendPoint(1.0, 1.0);
    }

    marti_nav_msgs::msg::RouteSpeedArray speeds;
    sru::speedsForCurvature(speeds, route, parameters);
    std::vector<double> result;
    for (const auto & speed : speeds.speeds) {
      result.push_back(speed.speed);
    }
    return result;
  }

  /// A route with a point every degree around a circle of @p radius.
  static sru::Route Circle(double radius)
  {
    sru::Route route;
    for (int degrees = 0; degrees < 360; ++degrees) {
      sru::RoutePoint point;
      point.setId(std::to_string(degrees));
      const double angle = degrees * M_PI / 180.0;
      point.setPosition(
        tf2::Vector3(5.0 + radius * std::cos(angle), radius * std::sin(angle), 0.0));
      route.points.push_back(point);
    }
    return route;
  }
};

// The fastest speed for a straight route.
constexpr double kMaxSpeed = 1000.0;

TEST_F(SpeedsForCurvature, LimitsTheSpeedOnACurve)
{
  // A curvature of 0.1 / m allows sqrt(0.2 / 0.1) m/s.  The route goes
  // straight on past its ends, so skip the points near them.
  const std::vector<double> speeds = Speeds(Circle(10.0), 1.0);
  ASSERT_EQ(360u, speeds.size());
  for (size_t i = 10; i + 10 < speeds.size(); ++i) {
    EXPECT_NEAR(std::sqrt(2.0), speeds[i], 0.01) << "at " << i << " degrees";
  }
}

TEST_F(SpeedsForCurvature, UsesTheFastestSpeedForARouteOfOnePoint)
{
  sru::Route route;
  route.points.emplace_back();
  route.points.back().setId("only");
  route.points.back().setPosition(tf2::Vector3(5.0, 0.0, 0.0));
  EXPECT_EQ(std::vector<double>{kMaxSpeed}, Speeds(route, 20.0));
}

TEST_F(SpeedsForCurvature, UsesTheFastestSpeedWithoutAFilter)
{
  for (const double speed : Speeds(Circle(10.0), 0.0)) {
    EXPECT_EQ(kMaxSpeed, speed);
  }
}

TEST_F(SpeedsForCurvature, UsesTheCurvesStraightSpeedWithoutAFilter)
{
  for (const double speed : Speeds(Circle(10.0), 0.0, true)) {
    EXPECT_EQ(10.0, speed);
  }
}

TEST_F(SpeedsForCurvature, LoadsTheCurveFromParameters)
{
  typedef std::vector<double> Doubles;
  const auto node = std::make_shared<rclcpp::Node>(
    "speeds_for_curvature_test", rclcpp::NodeOptions().parameter_overrides(
      {{"lateral_acceleration_mode", false},
        {"curvature_vs_speed.x", Doubles{0.0, 0.5}},
        {"curvature_vs_speed.y", Doubles{12.0, 2.0}},
        {"curvature_vs_speed.interpolation_type", "linear"}}));
  sru::SpeedForCurvatureParameters parameters(node);
  parameters.loadFromRosParam();
  EXPECT_FALSE(parameters.use_speed_from_accel_constant_);
  ASSERT_EQ(2u, parameters.speed_curve_.numPoints());
  EXPECT_DOUBLE_EQ(7.0, parameters.speed_curve_.eval(0.25));
}

TEST_F(SpeedsForCurvature, UsesTheAccelerationWithoutACurve)
{
  const auto node = std::make_shared<rclcpp::Node>(
    "speeds_for_curvature_test", rclcpp::NodeOptions().parameter_overrides(
      {{"lateral_acceleration_mode", false}}));
  sru::SpeedForCurvatureParameters parameters(node);
  parameters.loadFromRosParam();
  EXPECT_TRUE(parameters.use_speed_from_accel_constant_);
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
