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
#include <cstddef>
#include <cstdint>
#include <numeric>
#include <vector>

#include <opencv2/core.hpp>

#include "gtest/gtest.h"
#include "swri_opencv_util/model_fit.hpp"

namespace sou = swri_opencv_util;

namespace
{
// An affine transform with a scale, shear and translation.
const cv::Matx23f kTransform(2.0F, 0.5F, 3.0F, -1.0F, 1.5F, 4.0F);

/// @p points, and where kTransform moves them, plus @p noise times an
/// alternating offset, as columns of points.
void Correspondences(
  const std::vector<cv::Point2f> & points, cv::Mat & points1, cv::Mat & points2,
  float noise = 0.0F)
{
  std::vector<cv::Point2f> moved;
  for (size_t i = 0; i < points.size(); ++i) {
    const cv::Vec3f point(points[i].x, points[i].y, 1.0F);
    const cv::Vec2f transformed = kTransform * point;
    const float offset = (i % 2 == 0) ? noise : -noise;
    moved.emplace_back(transformed[0] + offset, transformed[1] - offset);
  }
  // OpenCV 5 makes a one dimensional matrix from a vector, not a column.
  const int size = static_cast<int>(points.size());
  points1 = cv::Mat(points, true).reshape(0, size);
  points2 = cv::Mat(moved, true).reshape(0, size);
}

void ExpectTransform(const cv::Mat & transform, float tolerance = 1e-4F)
{
  ASSERT_EQ(CV_32F, transform.type());
  ASSERT_EQ(cv::Size(3, 2), transform.size());
  for (int r = 0; r < 2; ++r) {
    for (int c = 0; c < 3; ++c) {
      EXPECT_NEAR(kTransform(r, c), transform.at<float>(r, c), tolerance) << r << ", " << c;
    }
  }
}

const std::vector<cv::Point2f> kTriangle = {{0, 0}, {10, 0}, {0, 5}};
const std::vector<cv::Point2f> kGrid = {
  {0, 0}, {10, 0}, {20, 0}, {0, 5}, {10, 5}, {20, 5}, {0, 10}, {10, 10}, {20, 10}};

// Every layout that the fitting functions take a list of points in.
enum class Layout { kColumn, kRow, kSingleChannel, kVector };
const std::vector<Layout> kLayouts = {
  Layout::kColumn, Layout::kRow, Layout::kSingleChannel, Layout::kVector};

template<class Point>
cv::Mat Arrange(const std::vector<Point> & points, Layout layout)
{
  const cv::Mat list(points, true);
  switch (layout) {
    case Layout::kColumn:
      return list.reshape(0, static_cast<int>(points.size()));
    case Layout::kRow:
      return list.reshape(0, 1);
    case Layout::kSingleChannel:
      return list.reshape(1, static_cast<int>(points.size()));
    case Layout::kVector:
      break;
  }
  // A column in OpenCV 4, and one dimensional in OpenCV 5.
  return list;
}

template<class Point>
void ExpectPoints(const std::vector<Point> & expected, const cv::Mat & actual, Layout layout)
{
  const cv::Mat arranged = Arrange(expected, layout);
  ASSERT_EQ(arranged.type(), actual.type());
  ASSERT_EQ(arranged.rows, actual.rows);
  ASSERT_EQ(arranged.cols, actual.cols);
  const cv::Mat difference = arranged.reshape(1, 1) != actual.reshape(1, 1);
  EXPECT_EQ(0, cv::countNonZero(difference));
}

// Points on the plane z = 0.5 x - 0.25 y + 1, with a centroid that is different
// in each coordinate.
std::vector<cv::Point3f> PlanePoints()
{
  std::vector<cv::Point3f> points;
  for (int i = 0; i < 12; ++i) {
    const float x = 3.0F * (i % 4);
    const float y = 2.0F * (i / 4) + 20.0F;
    points.emplace_back(x, y, 0.5F * x - 0.25F * y + 1.0F);
  }
  return points;
}

// Points on a line through (1, 20, -5).
const cv::Vec3f kLineDirection(1.0F / 3.0F, 2.0F / 3.0F, -2.0F / 3.0F);
std::vector<cv::Point3f> LinePoints()
{
  std::vector<cv::Point3f> points;
  for (int i = 0; i < 8; ++i) {
    points.emplace_back(cv::Vec3f(1, 20, -5) + kLineDirection * static_cast<float>(3 * i));
  }
  return points;
}

// Far away from the plane, the line and the cross.
const cv::Point3f kOutlier(5, 24, 50);

// The direction of a normal or a line is only defined up to its sign.
void ExpectParallel(const cv::Vec3f & expected, const cv::Vec3f & actual)
{
  EXPECT_NEAR(1.0, std::fabs(expected.dot(actual)) / cv::norm(expected), 1e-4)
    << "expected " << expected << ", got " << actual;
}

std::vector<uint32_t> Indices(size_t size)
{
  std::vector<uint32_t> indices(size);
  std::iota(indices.begin(), indices.end(), 0);
  return indices;
}
}  // namespace

TEST(FitAffineTransform2d, FitsThreePoints)
{
  cv::Mat points1, points2;
  Correspondences(kTriangle, points1, points2);
  ExpectTransform(sou::FitAffineTransform2d(points1, points2));
}

TEST(FitAffineTransform2d, FitsManyPoints)
{
  cv::Mat points1, points2;
  Correspondences(kGrid, points1, points2);
  ExpectTransform(sou::FitAffineTransform2d(points1, points2));
}

TEST(FitAffineTransform2d, FitsNoisyPointsInTheLeastSquaresSense)
{
  cv::Mat points1, points2;
  Correspondences(kGrid, points1, points2, 0.1F);
  ExpectTransform(sou::FitAffineTransform2d(points1, points2), 0.05F);
}

TEST(FitAffineTransform2d, FitsPointsInARow)
{
  cv::Mat points1, points2;
  Correspondences(kGrid, points1, points2);
  ExpectTransform(sou::FitAffineTransform2d(points1.t(), points2.t()));
}

TEST(FitAffineTransform2d, TransformsThePoints)
{
  cv::Mat points1, points2;
  Correspondences(kGrid, points1, points2);
  cv::Mat transformed;
  cv::transform(points1, transformed, sou::FitAffineTransform2d(points1, points2));
  EXPECT_LT(cv::norm(transformed, points2, cv::NORM_INF), 1e-3);
}

TEST(FitAffineTransform2d, FindsNoTransformForTooFewPoints)
{
  cv::Mat points1, points2;
  Correspondences({{0, 0}, {10, 0}}, points1, points2);
  EXPECT_TRUE(sou::FitAffineTransform2d(points1, points2).empty());
}

TEST(FitAffineTransform2d, FindsNoTransformForPointsOnALine)
{
  cv::Mat points1, points2;
  Correspondences({{0, 0}, {10, 5}, {20, 10}, {30, 15}}, points1, points2);
  EXPECT_TRUE(sou::FitAffineTransform2d(points1, points2).empty());
}

TEST(FitAffineTransform2d, FindsNoTransformForMismatchedPoints)
{
  cv::Mat points1, points2;
  Correspondences(kGrid, points1, points2);
  EXPECT_TRUE(sou::FitAffineTransform2d(points1, points2.rowRange(0, 5)).empty());
}

TEST(FitAffineTransform2d, FitsPointsInAnyLayout)
{
  std::vector<cv::Point2f> moved;
  cv::transform(kGrid, moved, kTransform);
  for (const Layout layout : kLayouts) {
    SCOPED_TRACE(static_cast<int>(layout));
    ExpectTransform(sou::FitAffineTransform2d(Arrange(kGrid, layout), Arrange(moved, layout)));
  }
}

TEST(FitRigidTransform2d, FitsPointsInAnyLayout)
{
  const cv::Matx23f expected(0.6F, -0.8F, 3.0F, 0.8F, 0.6F, -4.0F);
  std::vector<cv::Point2f> moved;
  cv::transform(kGrid, moved, expected);
  for (const Layout layout : kLayouts) {
    SCOPED_TRACE(static_cast<int>(layout));
    const cv::Mat transform =
      sou::FitRigidTransform2d(Arrange(kGrid, layout), Arrange(moved, layout));
    ASSERT_EQ(cv::Size(3, 2), transform.size());
    EXPECT_LT(cv::norm(transform, cv::Mat(expected), cv::NORM_INF), 1e-4);
  }
}

TEST(FitRotation3d, FitsPointsInAnyLayout)
{
  const cv::Matx33f expected(0.6F, -0.8F, 0, 0.8F, 0.6F, 0, 0, 0, 1);
  const std::vector<cv::Point3f> points = PlanePoints();
  std::vector<cv::Point3f> moved;
  cv::transform(points, moved, expected);
  for (const Layout layout : kLayouts) {
    SCOPED_TRACE(static_cast<int>(layout));
    const cv::Mat rotation = sou::FitRotation3d(Arrange(points, layout), Arrange(moved, layout));
    ASSERT_EQ(cv::Size(3, 3), rotation.size());
    EXPECT_LT(cv::norm(rotation, cv::Mat(expected), cv::NORM_INF), 1e-4);
  }
}

TEST(FitPlane, FitsPointsInAnyLayout)
{
  for (const Layout layout : kLayouts) {
    SCOPED_TRACE(static_cast<int>(layout));
    const sou::PlaneModel plane = sou::FitPlane(Arrange(PlanePoints(), layout));
    EXPECT_NEAR(4.5, plane.x, 1e-4);
    EXPECT_NEAR(22.0, plane.y, 1e-4);
    EXPECT_NEAR(-2.25, plane.z, 1e-4);
    ExpectParallel({0.5F, -0.25F, -1.0F}, {plane.i, plane.j, plane.k});
  }
}

TEST(FitLine3d, FitsPointsInAnyLayout)
{
  for (const Layout layout : kLayouts) {
    SCOPED_TRACE(static_cast<int>(layout));
    const sou::LineModel3d line = sou::FitLine3d(Arrange(LinePoints(), layout));
    EXPECT_NEAR(4.5, line.x, 1e-4);
    EXPECT_NEAR(27.0, line.y, 1e-4);
    EXPECT_NEAR(-12.0, line.z, 1e-4);
    ExpectParallel(kLineDirection, {line.i, line.j, line.k});
  }
}

TEST(FindRigidTransform2d, ReturnsInliersInTheLayoutOfThePoints)
{
  const cv::Matx23f expected(0.6F, -0.8F, 3.0F, 0.8F, 0.6F, -4.0F);
  std::vector<cv::Point2f> moved;
  cv::transform(kGrid, moved, expected);
  std::vector<cv::Point2f> points = kGrid;
  points.emplace_back(5, 5);
  std::vector<cv::Point2f> moved_with_outlier = moved;
  moved_with_outlier.emplace_back(100, 100);
  for (const Layout layout : kLayouts) {
    SCOPED_TRACE(static_cast<int>(layout));
    cv::Mat inliers1, inliers2;
    std::vector<uint32_t> good_points;
    int32_t iterations = 0;
    const cv::Mat transform = sou::FindRigidTransform2d(
      Arrange(points, layout), Arrange(moved_with_outlier, layout), inliers1, inliers2,
      good_points, iterations, 0.1, 0.9999);
    ASSERT_EQ(cv::Size(3, 2), transform.size());
    EXPECT_EQ(Indices(kGrid.size()), good_points);
    ExpectPoints(kGrid, inliers1, layout);
    ExpectPoints(moved, inliers2, layout);
  }
}

TEST(FindPlane, ReturnsInliersInTheLayoutOfThePoints)
{
  const std::vector<cv::Point3f> on_plane = PlanePoints();
  std::vector<cv::Point3f> points = on_plane;
  points.push_back(kOutlier);
  for (const Layout layout : kLayouts) {
    SCOPED_TRACE(static_cast<int>(layout));
    cv::Mat inliers;
    std::vector<uint32_t> good_points;
    int32_t iterations = 0;
    const sou::PlaneModel plane = sou::FindPlane(
      Arrange(points, layout), inliers, good_points, iterations, 0.1, 0.9999);
    ExpectParallel({0.5F, -0.25F, -1.0F}, {plane.i, plane.j, plane.k});
    EXPECT_EQ(Indices(on_plane.size()), good_points);
    ExpectPoints(on_plane, inliers, layout);
  }
}

TEST(FindPerpendicularPlaneWithPoint, ReturnsInliersInTheLayoutOfThePoints)
{
  const std::vector<cv::Point3f> on_plane = PlanePoints();
  std::vector<cv::Point3f> points = on_plane;
  points.push_back(kOutlier);
  const cv::Vec3f normal = cv::normalize(cv::Vec3f(-0.5F, 0.25F, 1.0F));
  for (const Layout layout : kLayouts) {
    SCOPED_TRACE(static_cast<int>(layout));
    cv::Mat inliers;
    std::vector<uint32_t> good_points;
    int32_t iterations = 0;
    const sou::PlaneModel plane = sou::FindPerpendicularPlaneWithPoint(
      cv::Vec3f(0, 0, 1), normal, 0.1, Arrange(points, layout), inliers, good_points,
      iterations, 0.1, 0.9999, 1, 1000);
    ExpectParallel(normal, {plane.i, plane.j, plane.k});
    EXPECT_EQ(Indices(on_plane.size()), good_points);
    ExpectPoints(on_plane, inliers, layout);
  }
}

TEST(FindPerpendicularPlaneWithPoint, FindsAPlaneThroughTwoPoints)
{
  for (const float side : {1.0F, -1.0F}) {
    const std::vector<cv::Point3f> points = {{3, 2, 3}, {1, 2 + 2 * side, 3}};
    cv::Mat inliers;
    std::vector<uint32_t> good_points;
    int32_t iterations = 0;
    const sou::PlaneModel plane = sou::FindPerpendicularPlaneWithPoint(
      cv::Vec3f(1, 2, 3), cv::Vec3f(0, 0, 1), 0.1, cv::Mat(points, true), inliers, good_points,
      iterations, 0.1, 0.9999, 1, 1000);
    EXPECT_EQ(Indices(2), good_points);
    EXPECT_LT(cv::norm(cv::Vec3f(plane.i, plane.j, plane.k) - cv::Vec3f(0, 0, 1)), 1e-4);
    // Every sample gives this plane, so it takes only one.
    EXPECT_EQ(1, iterations);
  }
}

TEST(FindLine3d, ReturnsInliersInTheLayoutOfThePoints)
{
  const std::vector<cv::Point3f> on_line = LinePoints();
  std::vector<cv::Point3f> points = on_line;
  points.push_back(kOutlier);
  sou::LineModel3d ortho;
  ortho.i = 2.0F;
  ortho.j = -1.0F;
  for (const Layout layout : kLayouts) {
    SCOPED_TRACE(static_cast<int>(layout));
    cv::Mat inliers;
    std::vector<uint32_t> good_points;
    int32_t iterations = 0;
    sou::LineModel3d line = sou::FindLine3d(
      Arrange(points, layout), inliers, good_points, iterations, 0.1, 0.9999);
    ExpectParallel(kLineDirection, {line.i, line.j, line.k});
    EXPECT_EQ(Indices(on_line.size()), good_points);
    ExpectPoints(on_line, inliers, layout);

    line = sou::FindOrthoLine3d(
      Arrange(points, layout), ortho, inliers, good_points, iterations, 0.1, 0.9999);
    ExpectParallel(kLineDirection, {line.i, line.j, line.k});
    EXPECT_EQ(Indices(on_line.size()), good_points);
    ExpectPoints(on_line, inliers, layout);
  }
}

TEST(FindCross3d, ReturnsInliersInTheLayoutOfThePoints)
{
  std::vector<cv::Point3f> on_cross;
  for (int i = -4; i <= 4; ++i) {
    on_cross.emplace_back(1.0F + i, 20.0F, 3.0F);
    on_cross.emplace_back(1.0F, 20.0F + i, 3.0F);
  }
  std::vector<cv::Point3f> points = on_cross;
  points.push_back(kOutlier);
  for (const Layout layout : kLayouts) {
    SCOPED_TRACE(static_cast<int>(layout));
    cv::Mat inliers;
    std::vector<uint32_t> good_points;
    int32_t iterations = 0;
    sou::FindCross3d(Arrange(points, layout), inliers, good_points, iterations, 0.1, 0.9999);
    EXPECT_EQ(Indices(on_cross.size()), good_points);
    ExpectPoints(on_cross, inliers, layout);
  }
}

TEST(ModelFit, FindsNothingInMatricesThatAreNotPoints)
{
  const std::vector<cv::Mat> matrices = {
    cv::Mat(), cv::Mat::ones(6, 4, CV_32F), cv::Mat::ones(6, 6, CV_32FC3),
    cv::Mat::ones(6, 1, CV_64FC3), cv::Mat::ones(6, 1, CV_32FC4)};
  for (size_t i = 0; i < matrices.size(); ++i) {
    SCOPED_TRACE(i);
    const cv::Mat & points = matrices[i];
    const sou::PlaneModel plane = sou::FitPlane(points);
    EXPECT_EQ(cv::Vec3f(0, 0, 0), cv::Vec3f(plane.i, plane.j, plane.k));
    const sou::LineModel3d line = sou::FitLine3d(points);
    EXPECT_EQ(cv::Vec3f(0, 0, 0), cv::Vec3f(line.i, line.j, line.k));
    EXPECT_TRUE(sou::FitRotation3d(points, points).empty());
    EXPECT_TRUE(sou::FitRigidTransform2d(points, points).empty());
    EXPECT_TRUE(sou::FitAffineTransform2d(points, points).empty());

    cv::Mat inliers;
    std::vector<uint32_t> good_points = {1, 2, 3};
    int32_t iterations = -1;
    sou::FindPlane(points, inliers, good_points, iterations);
    EXPECT_TRUE(good_points.empty());
    EXPECT_EQ(0, iterations);

    good_points = {1, 2, 3};
    iterations = -1;
    EXPECT_TRUE(
      sou::FindTranslation2d(
        points, points, inliers, inliers, good_points, iterations).empty());
    EXPECT_TRUE(good_points.empty());
    EXPECT_EQ(0, iterations);
  }
}
