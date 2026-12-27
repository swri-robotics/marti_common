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

#include <memory>
#include <string>

#include "gtest/gtest.h"

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2/LinearMath/Quaternion.hpp>
#include <tf2/LinearMath/Transform.hpp>
#include <tf2/LinearMath/Vector3.hpp>
#include <tf2/time.hpp>
#include <tf2_ros/buffer.hpp>

#include "swri_transform_util/frames.hpp"
#include "swri_transform_util/local_xy_util.hpp"
#include "swri_transform_util/transform.hpp"
#include "swri_transform_util/utm_transformer.hpp"
#include "swri_transform_util/utm_util.hpp"
#include "swri_transform_util/wgs84_transformer.hpp"

namespace
{
geometry_msgs::msg::TransformStamped MakeTf(
  const std::string & parent = "map",
  const std::string & child = "map",
  double x = 0.0)
{
  geometry_msgs::msg::TransformStamped tf;
  tf.header.frame_id = parent;
  tf.child_frame_id = child;
  tf.transform.translation.x = x;
  tf.transform.rotation.w = 1.0;
  return tf;
}

/// A transform with roll, pitch and yaw, so that the order of rotations matters.
geometry_msgs::msg::TransformStamped MakeRotatedTf()
{
  tf2::Quaternion rotation;
  rotation.setRPY(0.3, -0.4, 1.1);

  geometry_msgs::msg::TransformStamped tf = MakeTf("map", "base_link", 5.0);
  tf.transform.rotation.x = rotation.x();
  tf.transform.rotation.y = rotation.y();
  tf.transform.rotation.z = rotation.z();
  tf.transform.rotation.w = rotation.w();
  return tf;
}

void ExpectSameRotation(const tf2::Quaternion & expected, const tf2::Quaternion & actual)
{
  EXPECT_NEAR(0.0, expected.angleShortestPath(actual), 1e-6);
}

void ExpectNear(const tf2::Vector3 & expected, const tf2::Vector3 & actual, double tolerance)
{
  EXPECT_NEAR(expected.x(), actual.x(), tolerance);
  EXPECT_NEAR(expected.y(), actual.y(), tolerance);
  EXPECT_NEAR(expected.z(), actual.z(), tolerance);
}

// On the central meridian of UTM zone 14, where UTM north is true north
constexpr double kLatitude = 29.45;
constexpr double kLongitude = -99.0;
constexpr double kReferenceAngle = 35.0;

/// Maps the x axis to a given vector, and uses the default GetOrientation().
class XAxisTransform : public swri_transform_util::TransformImpl,
  public swri_transform_util::Tf2StampStampInterface
{
public:
  explicit XAxisTransform(const tf2::Vector3 & x_axis)
  : x_axis_(x_axis)
  {
  }

  void Transform(const tf2::Vector3 & v_in, tf2::Vector3 & v_out) const override
  {
    v_out = x_axis_ * v_in.x();
  }

  swri_transform_util::TransformImplPtr Inverse() const override
  {
    return nullptr;
  }

private:
  tf2::Vector3 x_axis_;
};

const tf2::Vector3 kAxes[] = {
  tf2::Vector3(1.0, 0.0, 0.0), tf2::Vector3(0.0, 1.0, 0.0), tf2::Vector3(0.0, 0.0, 1.0)};
}  // namespace

TEST(TransformEqualityTests, IdentityTransformsAreEquivalent)
{
  EXPECT_TRUE(swri_transform_util::Transform() == swri_transform_util::Transform());
  EXPECT_FALSE(swri_transform_util::Transform() != swri_transform_util::Transform());
}

TEST(TransformEqualityTests, TfTransformsCompareByGeometry)
{
  tf2::Transform a(tf2::Quaternion::getIdentity(), tf2::Vector3(1.0, 2.0, 3.0));
  tf2::Transform b(tf2::Quaternion::getIdentity(), tf2::Vector3(1.0, 2.0, 3.0));
  tf2::Transform c(tf2::Quaternion::getIdentity(), tf2::Vector3(1.0, 2.0, 4.0));

  EXPECT_TRUE(swri_transform_util::Transform(a) == swri_transform_util::Transform(b));
  EXPECT_TRUE(swri_transform_util::Transform(a) != swri_transform_util::Transform(c));
}

TEST(TransformEqualityTests, DifferentImplementationsAreNotEquivalent)
{
  auto local_xy = std::make_shared<swri_transform_util::LocalXyWgs84Util>(0.0, 0.0);
  swri_transform_util::Transform wgs84(
    std::make_shared<swri_transform_util::Wgs84ToTfTransform>(MakeTf(), local_xy));

  // The two map (0, 0, 0) to the same place and share an orientation, so
  // comparing origins and orientations cannot tell them apart. They are not
  // interchangeable: one converts degrees into meters, the other does nothing.
  // See https://github.com/swri-robotics/mapviz/issues/909.
  swri_transform_util::Transform identity;
  ASSERT_EQ(identity.GetOrigin(), wgs84.GetOrigin());
  ASSERT_EQ(identity.GetOrientation(), wgs84.GetOrientation());

  EXPECT_TRUE(wgs84 != identity);
  EXPECT_TRUE(identity != wgs84);
}

TEST(TransformEqualityTests, Wgs84TransformsCompareByOriginAndGeometry)
{
  auto local_xy = std::make_shared<swri_transform_util::LocalXyWgs84Util>(29.45, -98.6);
  auto same_origin = std::make_shared<swri_transform_util::LocalXyWgs84Util>(29.45, -98.6);
  auto other_origin = std::make_shared<swri_transform_util::LocalXyWgs84Util>(0.0, 0.0);

  swri_transform_util::Transform transform(
    std::make_shared<swri_transform_util::Wgs84ToTfTransform>(MakeTf(), local_xy));

  // A separately constructed but identical transform is interchangeable.
  EXPECT_TRUE(
    transform == swri_transform_util::Transform(
      std::make_shared<swri_transform_util::Wgs84ToTfTransform>(MakeTf(), same_origin)));

  // A moved local XY origin is not.
  EXPECT_TRUE(
    transform != swri_transform_util::Transform(
      std::make_shared<swri_transform_util::Wgs84ToTfTransform>(MakeTf(), other_origin)));

  // Neither is different TF geometry, or a different frame.
  EXPECT_TRUE(
    transform != swri_transform_util::Transform(
      std::make_shared<swri_transform_util::Wgs84ToTfTransform>(
        MakeTf(
          "map", "map",
          5.0), local_xy)));
  EXPECT_TRUE(
    transform != swri_transform_util::Transform(
      std::make_shared<swri_transform_util::Wgs84ToTfTransform>(MakeTf("map", "odom"), local_xy)));
}

TEST(TransformEqualityTests, Wgs84TransformsIgnoreTheTfTimestamp)
{
  auto local_xy = std::make_shared<swri_transform_util::LocalXyWgs84Util>(29.45, -98.6);

  geometry_msgs::msg::TransformStamped later = MakeTf();
  later.header.stamp.sec = 1000;

  // Looking the same transform up again must not count as a change; only the
  // geometry decides where points land.
  EXPECT_TRUE(
    swri_transform_util::Transform(
      std::make_shared<swri_transform_util::Wgs84ToTfTransform>(MakeTf(), local_xy)) ==
    swri_transform_util::Transform(
      std::make_shared<swri_transform_util::Wgs84ToTfTransform>(later, local_xy)));
}

TEST(TransformEqualityTests, OppositeDirectionsAreNotEquivalent)
{
  auto local_xy = std::make_shared<swri_transform_util::LocalXyWgs84Util>(29.45, -98.6);

  swri_transform_util::Transform to_tf(
    std::make_shared<swri_transform_util::Wgs84ToTfTransform>(MakeTf(), local_xy));
  swri_transform_util::Transform to_wgs84(
    std::make_shared<swri_transform_util::TfToWgs84Transform>(MakeTf(), local_xy));

  EXPECT_TRUE(to_tf != to_wgs84);
  EXPECT_TRUE(to_wgs84 != to_tf);
}

TEST(LocalXyEquivalenceTests, ComparesReferencePoints)
{
  using swri_transform_util::AreEquivalent;
  using swri_transform_util::LocalXyWgs84Util;

  auto origin = std::make_shared<LocalXyWgs84Util>(29.45, -98.6);

  EXPECT_TRUE(AreEquivalent(origin, origin));
  EXPECT_TRUE(AreEquivalent(origin, std::make_shared<LocalXyWgs84Util>(29.45, -98.6)));
  EXPECT_FALSE(AreEquivalent(origin, std::make_shared<LocalXyWgs84Util>(29.45, -98.7)));
  EXPECT_FALSE(AreEquivalent(origin, std::make_shared<LocalXyWgs84Util>(0.0, 0.0)));
  EXPECT_FALSE(AreEquivalent(origin, nullptr));
  EXPECT_TRUE(AreEquivalent(nullptr, nullptr));
}

TEST(TransformOrientationTests, RotatesAQuaternionLikeTf2)
{
  tf2::Quaternion rotation;
  rotation.setRPY(0.3, -0.4, 1.1);
  const tf2::Transform tf(rotation, tf2::Vector3(1.0, 2.0, 3.0));
  const swri_transform_util::Transform transform(tf);

  tf2::Quaternion orientation;
  orientation.setRPY(-0.2, 0.5, 0.7);

  ExpectSameRotation(tf * orientation, transform * orientation);
  ExpectSameRotation(orientation, transform.Inverse() * (transform * orientation));
}

TEST(TransformOrientationTests, TfToWgs84MatchesTheTransformedAxes)
{
  auto local_xy = std::make_shared<swri_transform_util::LocalXyWgs84Util>(
    kLatitude, kLongitude, kReferenceAngle);
  const swri_transform_util::Transform transform(
    std::make_shared<swri_transform_util::TfToWgs84Transform>(MakeRotatedTf(), local_xy));

  // Measure the transformed axes in meters east and north.
  const swri_transform_util::LocalXyWgs84Util east_north(kLatitude, kLongitude);
  const auto to_east_north = [&](const tf2::Vector3 & point) {
      const tf2::Vector3 wgs84 = transform * point;
      double east = 0.0;
      double north = 0.0;
      east_north.ToLocalXy(wgs84.y(), wgs84.x(), east, north);
      return tf2::Vector3(east, north, wgs84.z());
    };

  const tf2::Vector3 origin = to_east_north(tf2::Vector3(0.0, 0.0, 0.0));
  for (const tf2::Vector3 & axis : kAxes) {
    ExpectNear(
      to_east_north(axis) - origin, tf2::quatRotate(transform.GetOrientation(), axis), 1e-5);
  }

  ExpectSameRotation(transform.GetOrientation().inverse(), transform.Inverse().GetOrientation());
}

TEST(TransformOrientationTests, TfToUtmMatchesTheTransformedAxes)
{
  auto local_xy = std::make_shared<swri_transform_util::LocalXyWgs84Util>(
    kLatitude, kLongitude, kReferenceAngle);
  const swri_transform_util::Transform transform(
    std::make_shared<swri_transform_util::TfToUtmTransform>(
      MakeRotatedTf(), std::make_shared<swri_transform_util::UtmUtil>(), local_xy,
      swri_transform_util::GetZone(kLongitude), swri_transform_util::GetBand(kLatitude)));

  // UTM scales distances by 0.9996 on the central meridian.
  const tf2::Vector3 origin = transform * tf2::Vector3(0.0, 0.0, 0.0);
  for (const tf2::Vector3 & axis : kAxes) {
    ExpectNear(
      transform * axis - origin, tf2::quatRotate(transform.GetOrientation(), axis), 1e-3);
  }

  ExpectSameRotation(transform.GetOrientation().inverse(), transform.Inverse().GetOrientation());
}

TEST(TransformOrientationTests, DefaultOrientationTurnsTheXAxis)
{
  const tf2::Vector3 directions[] = {
    tf2::Vector3(1.0, 0.0, 0.0),
    tf2::Vector3(0.0, 1.0, 0.0),
    tf2::Vector3(0.6, 0.0, -0.8),
    // A half turn, and turns that are almost one
    tf2::Vector3(-1.0, 0.0, 0.0),
    tf2::Vector3(-1.0, 1e-200, 0.0),
    tf2::Vector3(-1.0, 1e-14, 0.0),
    tf2::Vector3(-1.0, 0.0, 1e-9),
    tf2::Vector3(-1.0, 0.0, 2e-8),
    tf2::Vector3(-1.0, -1e-4, 1e-4)};

  for (const tf2::Vector3 & direction : directions) {
    // The transform may scale distances, as meters to degrees does.
    for (double scale : {1e-5, 1.0, 1e5}) {
      SCOPED_TRACE(
        "x axis to (" + std::to_string(direction.x()) + ", " + std::to_string(direction.y()) +
        ", " + std::to_string(direction.z()) + ") scaled by " + std::to_string(scale));
      const tf2::Quaternion orientation =
        XAxisTransform(direction * scale).GetOrientation();
      EXPECT_NEAR(1.0, orientation.length(), 1e-9);
      ExpectNear(
        direction.normalized(), tf2::quatRotate(orientation, tf2::Vector3(1.0, 0.0, 0.0)), 1e-7);
    }
  }
}

TEST(TransformOrientationTests, DefaultOrientationHalfTurnIsAboutZ)
{
  const tf2::Quaternion orientation =
    XAxisTransform(tf2::Vector3(-1.0, 0.0, 0.0)).GetOrientation();
  ExpectSameRotation(tf2::Quaternion(0.0, 0.0, 1.0, 0.0), orientation);
}

template<typename T>
class TransformerBufferTests : public ::testing::Test
{
};

using TransformerTypes = ::testing::Types<
  swri_transform_util::Wgs84Transformer, swri_transform_util::UtmTransformer>;
TYPED_TEST_SUITE(TransformerBufferTests, TransformerTypes);

TYPED_TEST(TransformerBufferTests, FailsUntilGivenABuffer)
{
  auto local_xy = std::make_shared<swri_transform_util::LocalXyWgs84Util>(kLatitude, kLongitude);
  TypeParam transformer(local_xy);
  // Each transformer can transform to TF from the frame it is named for.
  const std::string source =
    transformer.Supports().count(swri_transform_util::_utm_frame) > 0 ?
    swri_transform_util::_utm_frame : swri_transform_util::_wgs84_frame;

  swri_transform_util::Transform transform;
  EXPECT_FALSE(transformer.GetTransform("base_link", source, tf2::TimePointZero, transform));

  auto buffer = std::make_shared<tf2_ros::Buffer>(std::make_shared<rclcpp::Clock>());
  buffer->setUsingDedicatedThread(true);
  buffer->setTransform(MakeTf("map", "base_link", 5.0), "test", true);
  static_cast<swri_transform_util::Transformer &>(transformer).Initialize(buffer, local_xy);
  EXPECT_TRUE(transformer.GetTransform("base_link", source, tf2::TimePointZero, transform));
}
