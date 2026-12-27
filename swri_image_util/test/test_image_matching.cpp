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
#include <cstdint>
#include <vector>

#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>

#include "gtest/gtest.h"
#include "swri_image_util/image_matching.hpp"

namespace siu = swri_image_util;

namespace
{
/// Points seen by two cameras half a meter apart, as columns of image points.
void StereoPoints(cv::Mat & points1, cv::Mat & points2)
{
  std::vector<cv::Point3f> world;
  for (int i = 0; i < 20; ++i) {
    world.emplace_back(
      -2.0F + 0.2F * i, -1.5F + 0.15F * ((i * 7) % 20), 4.0F + 0.3F * ((i * 3) % 20));
  }
  const cv::Matx33d K(500, 0, 320, 0, 500, 240, 0, 0, 1);
  std::vector<cv::Point2f> image1;
  std::vector<cv::Point2f> image2;
  cv::projectPoints(world, cv::Vec3d(0, 0, 0), cv::Vec3d(0, 0, 0), K, cv::noArray(), image1);
  cv::projectPoints(world, cv::Vec3d(0, 0.05, 0), cv::Vec3d(-0.5, 0, 0), K, cv::noArray(), image2);
  // OpenCV 5 makes a one dimensional matrix from a vector, not a column.
  points1 = cv::Mat(image1, true).reshape(0, static_cast<int>(image1.size()));
  points2 = cv::Mat(image2, true).reshape(0, static_cast<int>(image2.size()));
}
}  // namespace

TEST(GetFundamentalInliers, ReturnsTheMatchingPointsAsAColumn)
{
  cv::Mat points1, points2;
  StereoPoints(points1, points2);
  ASSERT_EQ(cv::Size(1, 20), points1.size());

  cv::Mat fundamental, inliers1, inliers2;
  std::vector<uint32_t> indices;
  siu::GetFundamentalInliers(points1, points2, fundamental, inliers1, inliers2, indices);
  ASSERT_FALSE(fundamental.empty());
  ASSERT_EQ(20u, indices.size());
  ASSERT_EQ(cv::Size(1, 20), inliers1.size());
  ASSERT_EQ(cv::Size(1, 20), inliers2.size());
  for (int i = 0; i < 20; ++i) {
    EXPECT_EQ(static_cast<uint32_t>(i), indices[i]);
    EXPECT_EQ(points1.at<cv::Vec2f>(i, 0), inliers1.at<cv::Vec2f>(i, 0));
    EXPECT_EQ(points2.at<cv::Vec2f>(i, 0), inliers2.at<cv::Vec2f>(i, 0));
  }
}

TEST(GetFundamentalInliers, AcceptsPointsInARow)
{
  cv::Mat points1, points2;
  StereoPoints(points1, points2);

  cv::Mat fundamental, inliers1, inliers2;
  std::vector<uint32_t> indices;
  siu::GetFundamentalInliers(
    points1.t(), points2.t(), fundamental, inliers1, inliers2, indices);
  ASSERT_EQ(20u, indices.size());
  ASSERT_EQ(cv::Size(1, 20), inliers1.size());
  ASSERT_EQ(cv::Size(1, 20), inliers2.size());
  for (int i = 0; i < 20; ++i) {
    EXPECT_EQ(points1.at<cv::Vec2f>(i, 0), inliers1.at<cv::Vec2f>(i, 0));
    EXPECT_EQ(points2.at<cv::Vec2f>(i, 0), inliers2.at<cv::Vec2f>(i, 0));
  }
}

TEST(ConvertMatches, ReturnsTheMatchedPointsAsAColumn)
{
  const std::vector<cv::KeyPoint> kp1 = {{1.0F, 2.0F, 1.0F}, {3.0F, 4.0F, 1.0F}};
  const std::vector<cv::KeyPoint> kp2 = {{5.0F, 6.0F, 1.0F}, {7.0F, 8.0F, 1.0F}};
  const std::vector<cv::DMatch> matches = {{1, 0, 0.0F}, {0, 1, 0.0F}};

  cv::Mat points1, points2;
  siu::ConvertMatches(kp1, kp2, matches, points1, points2);
  ASSERT_EQ(cv::Size(1, 2), points1.size());
  ASSERT_EQ(cv::Size(1, 2), points2.size());
  EXPECT_EQ(cv::Vec2f(3.0F, 4.0F), points1.at<cv::Vec2f>(0, 0));
  EXPECT_EQ(cv::Vec2f(1.0F, 2.0F), points1.at<cv::Vec2f>(1, 0));
  EXPECT_EQ(cv::Vec2f(5.0F, 6.0F), points2.at<cv::Vec2f>(0, 0));
  EXPECT_EQ(cv::Vec2f(7.0F, 8.0F), points2.at<cv::Vec2f>(1, 0));
}
