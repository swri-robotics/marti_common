// *****************************************************************************
//
// Copyright (c) 2014-2026, Southwest Research Institute® (SwRI®)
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

#include <atomic>
#include <chrono>
#include <cmath>
#include <initializer_list>
#include <memory>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "gtest/gtest.h"

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <rclcpp/rclcpp.hpp>

#include "swri_transform_util/local_xy_util.hpp"

namespace
{
/// Takes origins directly, so that the tests don't depend on /local_xy_origin.
class TestableLocalXyUtil : public swri_transform_util::LocalXyWgs84Util
{
public:
  using LocalXyWgs84Util::LocalXyWgs84Util;

  /// Receive an origin that is turned 90 degrees counter-clockwise from east.
  void ReceiveOrigin(const std::string & frame)
  {
    auto pose = std::make_unique<geometry_msgs::msg::PoseStamped>();
    pose->header.frame_id = frame;
    pose->pose.position.x = -98.61370577;
    pose->pose.position.y = 29.45196669;
    pose->pose.orientation.z = std::sqrt(0.5);
    pose->pose.orientation.w = std::sqrt(0.5);
    HandlePoseStamped(std::move(pose));
  }
};

rclcpp::Node::SharedPtr MakeNode(const std::vector<rclcpp::Parameter> & parameters = {})
{
  return std::make_shared<rclcpp::Node>(
    "origin_parameter_test", rclcpp::NodeOptions().parameter_overrides(parameters));
}
}  // namespace

/// The initializing constructor documents its reference angle in degrees, but
/// passed it to HandleOrigin(), which takes radians, so a degree value was
/// stored as though it were radians and wrapped into (-180, 180] from there.
TEST(LocalXyUtilTests, TestReferenceAngleIsInDegrees)
{
  EXPECT_FLOAT_EQ(
    0.0,
    swri_transform_util::LocalXyWgs84Util(29.45, -98.61, 0.0).ReferenceAngle());
  EXPECT_FLOAT_EQ(
    30.0,
    swri_transform_util::LocalXyWgs84Util(29.45, -98.61, 30.0).ReferenceAngle());
  EXPECT_FLOAT_EQ(
    -45.5,
    swri_transform_util::LocalXyWgs84Util(29.45, -98.61, -45.5).ReferenceAngle());
  EXPECT_FLOAT_EQ(
    180.0,
    swri_transform_util::LocalXyWgs84Util(29.45, -98.61, 180.0).ReferenceAngle());

  // Angles outside (-180, 180] are wrapped into it.
  EXPECT_FLOAT_EQ(
    -90.0,
    swri_transform_util::LocalXyWgs84Util(29.45, -98.61, 270.0).ReferenceAngle());
}

/// The reference angle rotates the local XY frame, so getting its scale wrong
/// puts points in the wrong direction, not merely in the wrong accessor.
TEST(LocalXyUtilTests, TestReferenceAngleRotatesLocalXy)
{
  swri_transform_util::LocalXyWgs84Util unrotated(29.45, -98.61);

  // Points 100 m due east and 100 m due north of the origin.
  double east_lat, east_lon, north_lat, north_lon;
  ASSERT_TRUE(unrotated.ToWgs84(100.0, 0.0, east_lat, east_lon));
  ASSERT_TRUE(unrotated.ToWgs84(0.0, 100.0, north_lat, north_lon));

  // A quarter turn puts east along -Y and north along +X.
  swri_transform_util::LocalXyWgs84Util quarter_turn(29.45, -98.61, 90.0);

  double x, y;
  ASSERT_TRUE(quarter_turn.ToLocalXy(east_lat, east_lon, x, y));
  EXPECT_NEAR(0.0, x, 1e-6);
  EXPECT_NEAR(-100.0, y, 1e-6);

  ASSERT_TRUE(quarter_turn.ToLocalXy(north_lat, north_lon, x, y));
  EXPECT_NEAR(100.0, x, 1e-6);
  EXPECT_NEAR(0.0, y, 1e-6);

  // Half of that splits the eastward point evenly between the two axes.
  swri_transform_util::LocalXyWgs84Util eighth_turn(29.45, -98.61, 45.0);

  ASSERT_TRUE(eighth_turn.ToLocalXy(east_lat, east_lon, x, y));
  EXPECT_NEAR(70.7106781, x, 1e-6);
  EXPECT_NEAR(-70.7106781, y, 1e-6);
}

/// Whatever the reference angle is, a point has to survive the trip out and
/// back. This holds for any consistent pair of angle conventions, so it guards
/// cos_angle_ and sin_angle_ against drifting apart rather than pinning units.
TEST(LocalXyUtilTests, TestRotatedFrameRoundTrips)
{
  for (double angle : {0.0, 30.0, 90.0, -45.5, 180.0, 270.0}) {
    SCOPED_TRACE("reference angle " + std::to_string(angle));
    swri_transform_util::LocalXyWgs84Util local_xy_util(29.45, -98.61, angle);

    double lat, lon;
    ASSERT_TRUE(local_xy_util.ToWgs84(123.25, -456.75, lat, lon));

    // Compared the way the other round trips in this file are, since the trip
    // through the ellipsoid carries a micron or so of error at this range.
    double x, y;
    ASSERT_TRUE(local_xy_util.ToLocalXy(lat, lon, x, y));
    EXPECT_FLOAT_EQ(123.25, x);
    EXPECT_FLOAT_EQ(-456.75, y);
  }
}

TEST(LocalXyUtilTests, TestOrigin)
{
  swri_transform_util::LocalXyWgs84Util local_xy_util(29.45196669, -98.61370577);

  EXPECT_FLOAT_EQ(29.45196669, local_xy_util.ReferenceLatitude());
  EXPECT_FLOAT_EQ(-98.61370577, local_xy_util.ReferenceLongitude());

  double x, y;
  local_xy_util.ToLocalXy(29.45196669, -98.61370577, x, y);
  EXPECT_FLOAT_EQ(0, x);
  EXPECT_FLOAT_EQ(0, y);

  double lat, lon;
  local_xy_util.ToWgs84(0, 0, lat, lon);
  EXPECT_FLOAT_EQ(29.45196669, lat);
  EXPECT_FLOAT_EQ(-98.61370577, lon);
}

TEST(LocalXyUtilTests, TestCopy)
{
  auto original = std::make_unique<swri_transform_util::LocalXyWgs84Util>(
    29.45196669, -98.61370577, 30.0, 100.0);

  swri_transform_util::LocalXyWgs84Util copy(*original);
  swri_transform_util::LocalXyWgs84Util assigned(0, 0);
  assigned = *original;

  double x, y;
  original->ToLocalXy(29.4937684617, -98.6134340294, x, y);
  const double angle = original->ReferenceAngle();

  // The copies must remain valid after the original is destroyed.
  original.reset();

  for (const auto * util : {&copy, &assigned}) {
    EXPECT_TRUE(util->Initialized());
    EXPECT_FLOAT_EQ(29.45196669, util->ReferenceLatitude());
    EXPECT_FLOAT_EQ(-98.61370577, util->ReferenceLongitude());
    EXPECT_FLOAT_EQ(angle, util->ReferenceAngle());
    EXPECT_FLOAT_EQ(100.0, util->ReferenceAltitude());
    EXPECT_EQ("map", util->Frame());

    double x2, y2;
    util->ToLocalXy(29.4937684617, -98.6134340294, x2, y2);
    EXPECT_FLOAT_EQ(x, x2);
    EXPECT_FLOAT_EQ(y, y2);
  }
}

TEST(LocalXyUtilTests, ResetWithoutANodeKeepsTheOrigin)
{
  swri_transform_util::LocalXyWgs84Util local_xy_util(29.45196669, -98.61370577);
  local_xy_util.ResetInitialization();

  EXPECT_TRUE(local_xy_util.Initialized());
  EXPECT_FLOAT_EQ(29.45196669, local_xy_util.ReferenceLatitude());
  EXPECT_FLOAT_EQ(-98.61370577, local_xy_util.ReferenceLongitude());
}

TEST(LocalXyUtilTests, ResetWithANodeForgetsTheOrigin)
{
  swri_transform_util::LocalXyWgs84Util local_xy_util(
    29.45196669, -98.61370577, 0.0, 0.0, std::make_shared<rclcpp::Node>("reset_test"));
  ASSERT_TRUE(local_xy_util.Initialized());
  local_xy_util.ResetInitialization();

  EXPECT_FALSE(local_xy_util.Initialized());
}

TEST(LocalXyUtilTests, NullNodeIsNeverInitialized)
{
  const rclcpp::Node::SharedPtr node;
  swri_transform_util::LocalXyWgs84Util local_xy_util(node);
  EXPECT_FALSE(local_xy_util.Initialized());

  double x, y;
  EXPECT_FALSE(local_xy_util.ToLocalXy(29.45, -98.61, x, y));
}

TEST(LocalXyUtilTests, OriginParametersHaveDefaults)
{
  auto node = MakeNode();
  TestableLocalXyUtil local_xy_util(node);
  EXPECT_EQ("map", node->get_parameter("local_xy_frame").as_string());
  EXPECT_FALSE(node->get_parameter("local_xy_ignore_reference_angle").as_bool());

  local_xy_util.ReceiveOrigin("");
  EXPECT_EQ("map", local_xy_util.Frame());
  EXPECT_FLOAT_EQ(90.0, local_xy_util.ReferenceAngle());
}

TEST(LocalXyUtilTests, OriginParametersCanAlreadyBeDeclared)
{
  auto node = MakeNode();
  node->declare_parameter<std::string>("local_xy_frame", "far_field");
  node->declare_parameter<bool>("local_xy_ignore_reference_angle", true);

  // Both objects share the node's parameters.
  TestableLocalXyUtil first(node);
  TestableLocalXyUtil second(node);
  for (auto * util : {&first, &second}) {
    util->ReceiveOrigin("");
    EXPECT_EQ("far_field", util->Frame());
    EXPECT_FLOAT_EQ(0.0, util->ReferenceAngle());
  }
}

TEST(LocalXyUtilTests, FrameParameterIsForOriginsWithoutAFrame)
{
  auto node = MakeNode({{"local_xy_frame", "/far_field"}});

  TestableLocalXyUtil without_frame(node);
  without_frame.ReceiveOrigin("");
  EXPECT_EQ("far_field", without_frame.Frame());

  TestableLocalXyUtil with_frame(node);
  with_frame.ReceiveOrigin("/near_field");
  EXPECT_EQ("near_field", with_frame.Frame());
}

TEST(LocalXyUtilTests, IgnoreReferenceAngleParameter)
{
  auto node = MakeNode({{"local_xy_ignore_reference_angle", true}});

  // The parameter is only for origins from the topic.
  TestableLocalXyUtil local_xy_util(29.45196669, -98.61370577, 30.0, 0.0, node);
  EXPECT_FLOAT_EQ(30.0, local_xy_util.ReferenceAngle());

  // An ignored angle is 0, not the angle of the previous origin.
  local_xy_util.ResetInitialization();
  local_xy_util.ReceiveOrigin("map");
  ASSERT_TRUE(local_xy_util.Initialized());
  EXPECT_FLOAT_EQ(0.0, local_xy_util.ReferenceAngle());

  // A change applies to the next origin.
  node->set_parameter({"local_xy_ignore_reference_angle", false});
  local_xy_util.ResetInitialization();
  local_xy_util.ReceiveOrigin("map");
  EXPECT_FLOAT_EQ(90.0, local_xy_util.ReferenceAngle());
}

/// A conversion has to use one origin or the other, and not parts of both.
TEST(LocalXyUtilTests, ConversionsUseOneOriginWhileItChanges)
{
  const swri_transform_util::LocalXyWgs84Util first(29.45, -98.61, 0.0);
  const swri_transform_util::LocalXyWgs84Util second(-33.95, 151.18, 90.0);

  double first_lat, first_lon, second_lat, second_lon;
  ASSERT_TRUE(first.ToWgs84(1000.0, 0.0, first_lat, first_lon));
  ASSERT_TRUE(second.ToWgs84(1000.0, 0.0, second_lat, second_lon));

  swri_transform_util::LocalXyWgs84Util changing(first);
  std::atomic<bool> done(false);
  std::thread writer([&]() {
      while (!done) {
        changing = second;
        changing = first;
      }
    });

  int mixed = 0;
  for (int i = 0; i < 10000; i++) {
    double lat = 0.0;
    double lon = 0.0;
    changing.ToWgs84(1000.0, 0.0, lat, lon);
    if (!(lat == first_lat && lon == first_lon) && !(lat == second_lat && lon == second_lon)) {
      mixed++;
    }
  }
  done = true;
  writer.join();

  EXPECT_EQ(0, mixed);
}

TEST(LocalXyUtilTests, ResetGetsTheNewOriginFromAnotherThread)
{
  // Use a topic of its own, since a launch test runs this with another origin.
  auto node = std::make_shared<rclcpp::Node>(
    "reset_from_thread_test",
    rclcpp::NodeOptions().arguments(
      {"--ros-args", "-r", "/local_xy_origin:=/reset_from_thread_test_origin"}));
  rclcpp::QoS latching_qos(1);
  latching_qos.transient_local();
  auto publisher = node->create_publisher<geometry_msgs::msg::PoseStamped>(
    "/local_xy_origin", latching_qos);

  swri_transform_util::LocalXyWgs84Util local_xy_util(0.0, 0.0, 0.0, 0.0, node);

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  std::atomic<bool> spinning(true);
  std::thread spinner([&]() {
      while (spinning) {
        executor.spin_once(std::chrono::milliseconds(10));
      }
    });

  for (int i = 1; i <= 10; i++) {
    geometry_msgs::msg::PoseStamped origin;
    origin.header.frame_id = "origin_" + std::to_string(i);
    origin.pose.position.y = i;
    origin.pose.position.x = -i;
    origin.pose.orientation.w = 1.0;
    publisher->publish(origin);
    local_xy_util.ResetInitialization();

    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    double x, y;
    while (!local_xy_util.ToLocalXy(i, -i, x, y) &&
      std::chrono::steady_clock::now() < deadline)
    {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }

    EXPECT_TRUE(local_xy_util.Initialized()) << "origin " << i;
    EXPECT_EQ(origin.header.frame_id, local_xy_util.Frame());
    EXPECT_NEAR(i, local_xy_util.ReferenceLatitude(), 1e-9);
    EXPECT_NEAR(-i, local_xy_util.ReferenceLongitude(), 1e-9);
  }

  spinning = false;
  spinner.join();
}

TEST(LocalXyUtilTests, TestOffset1)
{
  swri_transform_util::LocalXyWgs84Util local_xy_util(29.45196669, -98.61370577);

  double x = 26.3513;
  double y = 4633.46;

  double lat, lon;
  local_xy_util.ToWgs84(x, y, lat, lon);
  EXPECT_NE(local_xy_util.ReferenceLatitude(), lat);
  EXPECT_NE(local_xy_util.ReferenceLongitude(), lon);

  EXPECT_FLOAT_EQ(29.4937684617, lat);
  EXPECT_FLOAT_EQ(-98.6134340294, lon);

  double x2, y2;
  local_xy_util.ToLocalXy(lat, lon, x2, y2);
  EXPECT_FLOAT_EQ(x, x2);
  EXPECT_FLOAT_EQ(y, y2);
}

TEST(LocalXyUtilTests, TestOffset2)
{
  swri_transform_util::LocalXyWgs84Util local_xy_util(29.45196669, -98.61370577);

  double x = -4626.3513;
  double y = -97.46;

  double lat, lon;
  local_xy_util.ToWgs84(x, y, lat, lon);
  EXPECT_NE(local_xy_util.ReferenceLatitude(), lat);
  EXPECT_NE(local_xy_util.ReferenceLongitude(), lon);
  EXPECT_FLOAT_EQ(29.4510788901, lat);
  EXPECT_FLOAT_EQ(-98.6613937867, lon);

  double x2, y2;
  local_xy_util.ToLocalXy(lat, lon, x2, y2);
  EXPECT_FLOAT_EQ(x, x2);
  EXPECT_FLOAT_EQ(y, y2);
}


TEST(LocalXyUtilTests, TestOffset3)
{
  // Set origin at dateline
  swri_transform_util::LocalXyWgs84Util local_xy_util(0, -180);

  double x = -100.0;
  double y = 10.0;

  // Offset is west, across the dateline
  double lat, lon;
  local_xy_util.ToWgs84(x, y, lat, lon);
  EXPECT_NEAR(0.00009045, lat, 0.0000001);  // ~1cm accuracy
  EXPECT_NEAR(179.9991017, lon, 0.0000001);

  double x2, y2;
  local_xy_util.ToLocalXy(lat, lon, x2, y2);
  EXPECT_FLOAT_EQ(x, x2);
  EXPECT_FLOAT_EQ(y, y2);
}

TEST(LocalXyUtilTests, TestOffset4)
{
  // Set origin just west of dateline
  swri_transform_util::LocalXyWgs84Util local_xy_util(0, 179.9999);

  double x = 100.0;
  double y = -10.0;

  // Offset is east, across the dateline
  double lat, lon;
  local_xy_util.ToWgs84(x, y, lat, lon);
  EXPECT_NEAR(-0.00009045, lat, 0.0000001);  // ~1cm accuracy
  EXPECT_NEAR(-179.9992017, lon, 0.0000001);

  double x2, y2;
  local_xy_util.ToLocalXy(lat, lon, x2, y2);
  EXPECT_FLOAT_EQ(x, x2);
  EXPECT_FLOAT_EQ(y, y2);
}

TEST(LocalXyUtilTests, LocalXyFromWgs84)
{
  double x, y;
  swri_transform_util::LocalXyFromWgs84(
    29.4937686007, -98.6134341407,
    29.45196669, -98.61370577,
    x, y);
  EXPECT_FLOAT_EQ(26.3405, x);
  EXPECT_FLOAT_EQ(4633.4741, y);

  swri_transform_util::LocalXyFromWgs84(
    29.4510874304, -98.6613942088,
    29.45196669, -98.61370577,
    x, y);
  EXPECT_FLOAT_EQ(-4626.3906, x);
  EXPECT_FLOAT_EQ(-96.5133, y);
}

TEST(LocalXyUtilTests, Wgs84FromLocalXy)
{
  double lat, lon;
  swri_transform_util::Wgs84FromLocalXy(
    26.3513, 4633.46,
    29.45196669, -98.61370577,
    lat, lon);
  EXPECT_FLOAT_EQ(29.4937684617, lat);
  EXPECT_FLOAT_EQ(-98.6134340294, lon);

  swri_transform_util::Wgs84FromLocalXy(
    -4626.3513, -97.46,
    29.45196669, -98.61370577,
    lat, lon);
  EXPECT_FLOAT_EQ(29.4510788901, lat);
  EXPECT_FLOAT_EQ(-98.6613937867, lon);
}

TEST(LocalXyUtilTests, Continuity)
{
  // (FOR) - Fortaleza International Airport
  swri_transform_util::LocalXyWgs84Util local_xy_util(-3.775833, -38.532222);

  double x = 0;
  double y = 0;

  double last_lon = 0;

  for (int i = 0; i < 1000; i++) {
    double new_lat;
    double new_lon;
    double new_x;
    double new_y;

    local_xy_util.ToWgs84(x + i * 1.11 / 100.0, y, new_lat, new_lon);
    local_xy_util.ToLocalXy(new_lat, new_lon, new_x, new_y);

    EXPECT_FLOAT_EQ(x + i * 1.11 / 100.0, new_x);
    EXPECT_NEAR(y, new_y, 1e-9);

    if (i > 0) {
      // The difference should be 1.11cm which is approximately
      // 1/10th of 1 microdegree near the equator
      EXPECT_NEAR(0.0000001, std::fabs(new_lon - last_lon), 0.00000001);
    }

    last_lon = new_lon;
  }
}

// Run all the tests that were declared with TEST()
int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);

  // Initialize the ROS core parameters can be loaded from the launch file
  rclcpp::init(argc, argv);

  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
