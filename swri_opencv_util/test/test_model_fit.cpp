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
#include <vector>

#include <opencv2/core.hpp>

#include "gtest/gtest.h"
#include "swri_opencv_util/model_fit.h"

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
