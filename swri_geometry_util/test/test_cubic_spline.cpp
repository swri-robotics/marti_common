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

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <vector>

#include "gtest/gtest.h"

#include <opencv2/core.hpp>
#include <tf2/LinearMath/Vector3.hpp>

#include "swri_geometry_util/cubic_spline.hpp"

namespace sgu = swri_geometry_util;

namespace
{
typedef std::vector<cv::Vec2d> Points2d;
typedef std::vector<tf2::Vector3> Points3d;

constexpr double kNan = std::numeric_limits<double>::quiet_NaN();

const Points2d kCurve = {{0, 0}, {4, 1}, {6, 5}, {5, 9}, {0, 10}};

double Distance(const cv::Vec2d & a, const cv::Vec2d & b)
{
  return cv::norm(a - b);
}

double Distance(const tf2::Vector3 & a, const tf2::Vector3 & b)
{
  return a.distance(b);
}

Points3d WithHeight(const Points2d & points, double height)
{
  Points3d result;
  for (const cv::Vec2d & point : points) {
    result.emplace_back(point[0], point[1], height);
  }
  return result;
}

/// Checks that there is a spline between each pair of points, with points that
/// are about @p delta apart.
template<class Point>
void ExpectSplines(
  const std::vector<Point> & points, double delta, const std::vector<std::vector<Point>> & splines)
{
  ASSERT_EQ(points.size() - 1, splines.size());
  for (size_t i = 0; i < splines.size(); ++i) {
    SCOPED_TRACE(i);
    const std::vector<Point> & spline = splines[i];
    const double distance = Distance(points[i], points[i + 1]);
    ASSERT_EQ(2 + static_cast<size_t>(distance / delta), spline.size());
    EXPECT_EQ(0, Distance(points[i], spline.front()));
    EXPECT_EQ(0, Distance(points[i + 1], spline.back()));
    for (size_t j = 1; j < spline.size(); ++j) {
      // This is also false for a NaN.
      EXPECT_LE(Distance(spline[j - 1], spline[j]), 2 * delta) << j;
    }
  }
}

/// Checks that two lists of splines are the same, other than for rounding.
template<class Point>
void ExpectSame(
  const std::vector<std::vector<Point>> & expected, const std::vector<std::vector<Point>> & actual)
{
  ASSERT_EQ(expected.size(), actual.size());
  for (size_t i = 0; i < expected.size(); ++i) {
    ASSERT_EQ(expected[i].size(), actual[i].size()) << i;
    for (size_t j = 0; j < expected[i].size(); ++j) {
      EXPECT_NEAR(0, Distance(expected[i][j], actual[i][j]), 1e-9) << i << ", " << j;
    }
  }
}
}  // namespace

TEST(CubicSplineInterpolation, InterpolatesPointsOnACurve)
{
  std::vector<Points2d> splines;
  ASSERT_TRUE(sgu::CubicSplineInterpolation(kCurve, 0.1, splines));
  ExpectSplines(kCurve, 0.1, splines);

  // The direction doesn't jump where the splines meet.
  for (size_t i = 1; i < splines.size(); ++i) {
    const Points2d & before = splines[i - 1];
    const Points2d & after = splines[i];
    const cv::Vec2d in = cv::normalize(before.back() - before[before.size() - 2]);
    const cv::Vec2d out = cv::normalize(after[1] - after[0]);
    EXPECT_GT(in.dot(out), 0.999) << i;
  }
}

TEST(CubicSplineInterpolation, InterpolatesALineWithEvenSteps)
{
  std::vector<Points2d> splines;
  ASSERT_TRUE(sgu::CubicSplineInterpolation(Points2d{{1, 2}, {4, 6}, {10, 14}}, 1.0, splines));
  ExpectSame(
    {{{1, 2}, {1.5, 8.0 / 3}, {2, 10.0 / 3}, {2.5, 4}, {3, 14.0 / 3}, {3.5, 16.0 / 3}, {4, 6}},
      splines.at(1)}, splines);
  for (size_t j = 0; j < splines[1].size(); ++j) {
    const double t = static_cast<double>(j) / (splines[1].size() - 1);
    EXPECT_NEAR(0, Distance(cv::Vec2d(4 + 6 * t, 6 + 8 * t), splines[1][j]), 1e-9) << j;
  }
}

TEST(CubicSplineInterpolation, FindsNoSplinesForFewerThanTwoPoints)
{
  std::vector<Points2d> splines(3);
  EXPECT_TRUE(sgu::CubicSplineInterpolation(Points2d(), 1.0, splines));
  EXPECT_TRUE(splines.empty());
  splines.resize(3);
  EXPECT_TRUE(sgu::CubicSplineInterpolation(Points2d{{1, 2}}, 1.0, splines));
  EXPECT_TRUE(splines.empty());

  std::vector<Points3d> splines3d(3);
  EXPECT_TRUE(sgu::CubicSplineInterpolation(Points3d(), 1.0, splines3d));
  EXPECT_TRUE(splines3d.empty());
  splines3d.resize(3);
  EXPECT_TRUE(sgu::CubicSplineInterpolation(Points3d{{1, 2, 3}}, 1.0, splines3d));
  EXPECT_TRUE(splines3d.empty());
}

TEST(CubicSplineInterpolation, IgnoresRepeatedPoints)
{
  std::vector<Points2d> expected;
  ASSERT_TRUE(sgu::CubicSplineInterpolation(kCurve, 0.5, expected));

  // Repeats at the start, in the middle and at the end.
  for (size_t repeated = 0; repeated < kCurve.size(); ++repeated) {
    for (const size_t times : {1, 3}) {
      SCOPED_TRACE(repeated);
      Points2d points = kCurve;
      points.insert(points.begin() + repeated, times, kCurve[repeated]);
      std::vector<Points2d> splines;
      ASSERT_TRUE(sgu::CubicSplineInterpolation(points, 0.5, splines));
      ExpectSplines(points, 0.5, splines);
      // The others are the same as without the repeated points.
      splines.erase(splines.begin() + repeated, splines.begin() + repeated + times);
      ExpectSame(expected, splines);
    }
  }
}

TEST(CubicSplineInterpolation, IgnoresPointsThatRoundToTheSameDistance)
{
  // The third point is too close to the second one to change the distance
  // along the path.
  const Points2d points = {{0, 0}, {1e6, 0}, {1e6, 1e-12}, {2e6, 1e6}};
  std::vector<Points2d> splines;
  ASSERT_TRUE(sgu::CubicSplineInterpolation(points, 1e5, splines));
  ExpectSplines(points, 1e5, splines);
}

TEST(CubicSplineInterpolation, AllowsPointsThatAreAllTheSame)
{
  const Points2d points(4, cv::Vec2d(1, 2));
  std::vector<Points2d> splines;
  ASSERT_TRUE(sgu::CubicSplineInterpolation(points, 0.5, splines));
  ExpectSplines(points, 0.5, splines);
}

TEST(CubicSplineInterpolation, RejectsInvalidInput)
{
  for (const double delta : {0.0, -1.0, kNan}) {
    std::vector<Points2d> splines;
    EXPECT_FALSE(sgu::CubicSplineInterpolation(kCurve, delta, splines)) << delta;
    std::vector<Points3d> splines3d;
    EXPECT_FALSE(
      sgu::CubicSplineInterpolation(WithHeight(kCurve, 1), delta, splines3d)) << delta;
  }
  std::vector<Points2d> splines;
  EXPECT_FALSE(sgu::CubicSplineInterpolation(Points2d{{0, 0}, {kNan, 1}, {2, 2}}, 0.5, splines));
}

TEST(CubicSplineInterpolation, MatchesThe2dSplineAtAFixedHeight)
{
  std::vector<Points2d> splines2d;
  ASSERT_TRUE(sgu::CubicSplineInterpolation(kCurve, 0.5, splines2d));
  std::vector<Points3d> expected;
  for (const Points2d & spline : splines2d) {
    expected.push_back(WithHeight(spline, 7));
  }

  std::vector<Points3d> splines;
  ASSERT_TRUE(sgu::CubicSplineInterpolation(WithHeight(kCurve, 7), 0.5, splines));
  ExpectSame(expected, splines);
}

TEST(CubicSplineInterpolation, InterpolatesTheHeight)
{
  const Points3d points = {{0, 0, 1}, {4, 1, 3}, {6, 5, -2}, {6, 5, 4}, {0, 10, 4}};
  std::vector<Points3d> splines;
  ASSERT_TRUE(sgu::CubicSplineInterpolation(points, 0.1, splines));
  ExpectSplines(points, 0.1, splines);

  // The axes are interchangeable.
  Points3d swapped;
  for (const tf2::Vector3 & point : points) {
    swapped.emplace_back(point.z(), point.x(), point.y());
  }
  std::vector<Points3d> swapped_splines;
  ASSERT_TRUE(sgu::CubicSplineInterpolation(swapped, 0.1, swapped_splines));
  for (Points3d & spline : swapped_splines) {
    std::transform(
      spline.begin(), spline.end(), spline.begin(),
      [](const tf2::Vector3 & point) {
        return tf2::Vector3(point.y(), point.z(), point.x());
      });
  }
  ExpectSame(splines, swapped_splines);
}
