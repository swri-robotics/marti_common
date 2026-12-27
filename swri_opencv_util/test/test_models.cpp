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
#include <cstdint>
#include <limits>
#include <vector>

#include <opencv2/core.hpp>

#include "gtest/gtest.h"
#include "swri_opencv_util/models.hpp"

namespace sou = swri_opencv_util;

namespace
{
constexpr float kNan = std::numeric_limits<float>::quiet_NaN();
constexpr double kMaxError = 0.1;

// Unit vectors that are spread over a sphere.  Rounding pushes the cosine of the
// angle between parallel vectors past 1 for some of them.
std::vector<cv::Vec3f> Directions()
{
  std::vector<cv::Vec3f> directions;
  for (int i = 0; i < 200; ++i) {
    const double z = 1.0 - (2.0 * i + 1.0) / 200.0;
    const double radius = std::sqrt(1.0 - z * z);
    directions.emplace_back(radius * std::cos(2.4 * i), radius * std::sin(2.4 * i), z);
  }
  return directions;
}

// A vector that is perpendicular to @p direction.
cv::Vec3f Perpendicular(const cv::Vec3f & direction)
{
  const cv::Vec3f axis = std::fabs(direction[0]) < 0.5F ? cv::Vec3f(1, 0, 0) : cv::Vec3f(0, 1, 0);
  return cv::normalize(direction.cross(axis));
}

/// Whether a model accepts all of @p points as its sample.
template<class Fit, class ... Args>
bool Accepts(const std::vector<cv::Vec3f> & points, const Args & ... args)
{
  cv::Mat data(static_cast<int>(points.size()), 1, CV_32FC3);
  std::vector<int32_t> indices;
  for (int i = 0; i < data.rows; ++i) {
    data.at<cv::Vec3f>(i, 0) = points[i];
    indices.push_back(i);
  }
  typename Fit::M model;
  return Fit(data, args ...).GetModel(indices, model, kMaxError);
}

/// Whether a model accepts @p points and the points that they move to as its
/// sample.
template<class Fit>
bool AcceptsPairs(const std::vector<cv::Vec2f> & points, const std::vector<cv::Vec2f> & moved)
{
  cv::Mat data(static_cast<int>(points.size()), 4, CV_32F);
  std::vector<int32_t> indices;
  for (int i = 0; i < data.rows; ++i) {
    data.at<cv::Vec4f>(i, 0) = cv::Vec4f(points[i][0], points[i][1], moved[i][0], moved[i][1]);
    indices.push_back(i);
  }
  cv::Mat model;
  return Fit(data).GetModel(indices, model, kMaxError);
}

sou::LineModel3d Line(const cv::Vec3f & direction)
{
  sou::LineModel3d line;
  line.i = direction[0];
  line.j = direction[1];
  line.k = direction[2];
  return line;
}

const cv::Vec3f kPoint(1, 2, 3);
}  // namespace

TEST(PlaneFit, AcceptsPointsThatAreNotOnALine)
{
  for (const cv::Vec3f & direction : Directions()) {
    EXPECT_TRUE(
      Accepts<sou::PlaneFit>(
        {kPoint, kPoint + direction * 2.0F, kPoint + Perpendicular(direction)}));
  }
}

TEST(PlaneFit, RejectsPointsOnALine)
{
  for (const cv::Vec3f & direction : Directions()) {
    SCOPED_TRACE(direction);
    for (const float distance : {-3.0F, 0.0F, 1.0F, 2.5F}) {
      EXPECT_FALSE(
        Accepts<sou::PlaneFit>({{0, 0, 0}, direction, direction * distance})) << distance;
      EXPECT_FALSE(
        Accepts<sou::PlaneFit>({{0, 0, 0}, direction, direction * distance}, 0.0F)) << distance;
    }
  }
}

TEST(PerpendicularPlaneWithPointFit, AcceptsPlanesThatArePerpendicularToTheAxis)
{
  for (const cv::Vec3f & direction : Directions()) {
    SCOPED_TRACE(direction);
    const cv::Vec3f x = Perpendicular(direction);
    const cv::Vec3f y = direction.cross(x);
    // The length of the axis doesn't matter.
    for (const float length : {0.5F, 1.0F, 3.0F}) {
      EXPECT_TRUE(
        Accepts<sou::PerpendicularPlaneWithPointFit>(
          {kPoint + x, kPoint + y}, kPoint, cv::Vec3f(direction * length))) << length;
    }
  }
}

TEST(PerpendicularPlaneWithPointFit, FindsTheSameNormalForPointsInEitherOrder)
{
  for (const cv::Vec3f & direction : Directions()) {
    SCOPED_TRACE(direction);
    const cv::Vec3f x = Perpendicular(direction);
    const cv::Vec3f y = direction.cross(x);
    cv::Mat data(2, 1, CV_32FC3);
    data.at<cv::Vec3f>(0, 0) = kPoint + x;
    data.at<cv::Vec3f>(1, 0) = kPoint + y;
    const sou::PerpendicularPlaneWithPointFit fit(data, kPoint, direction);
    for (const std::vector<int32_t> & indices : {std::vector<int32_t>{0, 1}, {1, 0}}) {
      sou::PlaneModel model;
      ASSERT_TRUE(fit.GetModel(indices, model, kMaxError));
      EXPECT_LT(cv::norm(cv::Vec3f(model.i, model.j, model.k) - direction), 1e-4);
    }
  }
}

TEST(PerpendicularPlaneWithPointFit, NeedsTwoPoints)
{
  for (int size = 0; size < 5; ++size) {
    const cv::Mat data(size, 1, CV_32FC3, cv::Scalar::all(0));
    EXPECT_EQ(size >= 2, sou::PerpendicularPlaneWithPointFit(data).ValidData()) << size;
    EXPECT_EQ(size >= 3, sou::PlaneFit(data).ValidData()) << size;
  }
}

TEST(PerpendicularPlaneWithPointFit, RejectsPlanesThatAreNotPerpendicularToTheAxis)
{
  for (const cv::Vec3f & direction : Directions()) {
    SCOPED_TRACE(direction);
    const cv::Vec3f x = Perpendicular(direction);
    const cv::Vec3f y = direction.cross(x);
    for (const float length : {0.5F, 1.0F, 3.0F}) {
      EXPECT_FALSE(
        Accepts<sou::PerpendicularPlaneWithPointFit>(
          {kPoint + x, kPoint + y}, kPoint, cv::Vec3f((direction + x) * length))) << length;
    }
    EXPECT_FALSE(
      Accepts<sou::PerpendicularPlaneWithPointFit>(
        {kPoint + x, kPoint + y}, kPoint, cv::Vec3f(0, 0, 0)));
  }
}

TEST(PerpendicularPlaneWithPointFit, RejectsPointsOnALine)
{
  for (const cv::Vec3f & direction : Directions()) {
    SCOPED_TRACE(direction);
    for (const float distance : {-3.0F, 0.0F, 1.0F, 2.5F}) {
      EXPECT_FALSE(
        Accepts<sou::PerpendicularPlaneWithPointFit>(
          {{0, 0, 0}, direction}, cv::Vec3f(direction * distance), Perpendicular(direction),
          3.2F)) << distance;
    }
  }
}

TEST(LineFit3d, RejectsDuplicatePoints)
{
  EXPECT_TRUE(Accepts<sou::LineFit3d>({kPoint, {1, 2, 4}}));
  EXPECT_FALSE(Accepts<sou::LineFit3d>({kPoint, kPoint}));
}

TEST(OrthoLineFit3d, AcceptsPerpendicularLines)
{
  for (const cv::Vec3f & direction : Directions()) {
    EXPECT_TRUE(
      Accepts<sou::OrthoLineFit3d>(
        {kPoint, kPoint + Perpendicular(direction)}, Line(direction * 2.0F)));
  }
}

TEST(OrthoLineFit3d, RejectsParallelLines)
{
  for (const cv::Vec3f & direction : Directions()) {
    SCOPED_TRACE(direction);
    EXPECT_FALSE(Accepts<sou::OrthoLineFit3d>({{0, 0, 0}, direction * 3.0F}, Line(direction)));
    EXPECT_FALSE(Accepts<sou::OrthoLineFit3d>({{0, 0, 0}, direction * -3.0F}, Line(direction)));
  }
}

TEST(OrthoLineFit3d, RejectsLinesWithoutADirection)
{
  EXPECT_FALSE(Accepts<sou::OrthoLineFit3d>({kPoint, kPoint}, Line({0, 0, 1})));
  EXPECT_FALSE(Accepts<sou::OrthoLineFit3d>({kPoint, {1, 2, 4}}, Line({0, 0, 0})));
}

TEST(CrossFit3d, RejectsPointsOnALine)
{
  for (const cv::Vec3f & direction : Directions()) {
    SCOPED_TRACE(direction);
    EXPECT_TRUE(
      Accepts<sou::CrossFit3d>(
        {kPoint, kPoint + direction * 2.0F, kPoint + Perpendicular(direction)}));
    for (const float distance : {-3.0F, 0.0F, 1.0F, 2.5F}) {
      EXPECT_FALSE(
        Accepts<sou::CrossFit3d>({{0, 0, 0}, direction, direction * distance})) << distance;
      EXPECT_FALSE(
        Accepts<sou::CrossFit3d>({{0, 0, 0}, direction, direction * distance}, 0.0F)) << distance;
    }
  }
}

TEST(Fit3d, RejectsPointsThatAreNotNumbers)
{
  const cv::Vec3f nan(kNan, kNan, kNan);
  EXPECT_FALSE(Accepts<sou::PlaneFit>({kPoint, {1, 2, 4}, nan}));
  EXPECT_FALSE(Accepts<sou::PerpendicularPlaneWithPointFit>({kPoint, nan}));
  EXPECT_FALSE(Accepts<sou::LineFit3d>({kPoint, nan}));
  EXPECT_FALSE(Accepts<sou::OrthoLineFit3d>({kPoint, nan}, Line({0, 0, 1})));
  EXPECT_FALSE(Accepts<sou::CrossFit3d>({kPoint, {1, 2, 4}, nan}));
}

TEST(RigidTransform2d, RejectsDuplicatePoints)
{
  EXPECT_TRUE(AcceptsPairs<sou::RigidTransform2d>({{1, 2}, {4, 6}}, {{0, 0}, {5, 0}}));
  EXPECT_FALSE(AcceptsPairs<sou::RigidTransform2d>({{1, 2}, {1, 2}}, {{0, 0}, {0, 0}}));
  // Close enough together to be within the maximum error.
  EXPECT_FALSE(AcceptsPairs<sou::RigidTransform2d>({{1, 2}, {1, 2}}, {{0, 0}, {0.05F, 0}}));
  EXPECT_FALSE(AcceptsPairs<sou::RigidTransform2d>({{0, 0}, {0.05F, 0}}, {{1, 2}, {1, 2}}));
  EXPECT_FALSE(AcceptsPairs<sou::RigidTransform2d>({{1, 2}, {kNan, 6}}, {{0, 0}, {5, 0}}));
}

TEST(AffineTransform2d, RejectsPointsOnALine)
{
  EXPECT_TRUE(
    AcceptsPairs<sou::AffineTransform2d>({{0, 0}, {4, 0}, {0, 4}}, {{1, 1}, {9, 1}, {1, 5}}));
  // The points move to within the maximum error of the origin, or onto a line.
  const std::vector<std::vector<cv::Vec2f>> moved = {
    {{0, 0}, {0, 0}, {0, 0}}, {{0.01F, 0}, {0, 0.02F}, {0, 0}}, {{1, 1}, {2, 2}, {3, 3}}};
  for (const std::vector<cv::Vec2f> & to : moved) {
    EXPECT_FALSE(AcceptsPairs<sou::AffineTransform2d>({{1, 2}, {1, 2}, {1, 2}}, to));
    EXPECT_FALSE(AcceptsPairs<sou::AffineTransform2d>({{1, 2}, {1, 2}, {5, 2}}, to));
    EXPECT_FALSE(AcceptsPairs<sou::AffineTransform2d>({{0, 0}, {1, 3}, {2, 6}}, to));
  }
}

TEST(Homography, RejectsPointsOnALine)
{
  const std::vector<cv::Vec2f> square = {{0, 0}, {4, 0}, {4, 4}, {0, 4}};
  EXPECT_TRUE(AcceptsPairs<sou::Homography>(square, {{1, 1}, {9, 1}, {8, 7}, {2, 6}}));
  // The points move to within the maximum error of the origin, or don't move.
  const std::vector<std::vector<cv::Vec2f>> samples = {
    {{1, 2}, {1, 2}, {1, 2}, {1, 2}},
    {{0, 0}, {0, 0}, {4, 4}, {0, 4}},
    {{0, 0}, {1, 3}, {2, 6}, {3, 9}},
    {{0, 0}, {4, 0}, {8, 0}, {0, 4}},
    {{0, 4}, {0, 0}, {4, 0}, {8, 0}}};
  for (const std::vector<cv::Vec2f> & sample : samples) {
    SCOPED_TRACE(cv::Mat(sample));
    EXPECT_FALSE(AcceptsPairs<sou::Homography>(sample, {{0, 0}, {0, 0}, {0, 0}, {0, 0}}));
    EXPECT_FALSE(AcceptsPairs<sou::Homography>(sample, sample));
    EXPECT_FALSE(AcceptsPairs<sou::Homography>(square, sample));
  }
}
