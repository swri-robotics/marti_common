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
#include <initializer_list>
#include <limits>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

#include "gtest/gtest.h"
#include "swri_image_util/image_warp_util.hpp"

namespace siu = swri_image_util;

namespace
{
/// Load each of @p values into @p queue as both its pitch and its roll.
void Load(siu::PitchAndRollEstimatorQueue & queue, std::initializer_list<double> values)
{
  for (const double value : values) {
    queue.LoadNewData(value, -value);
  }
}

/// The queue's mean and median pitch, as "mean median", or "empty".
std::string Stats(siu::PitchAndRollEstimatorQueue & queue)
{
  double mean_pitch, mean_roll, median_pitch, median_roll;
  const bool has_mean = queue.GetMeanPitchAndRoll(mean_pitch, mean_roll);
  const bool has_median = queue.GetMedianPitchAndRoll(median_pitch, median_roll);
  EXPECT_EQ(has_mean, has_median);
  EXPECT_EQ(-mean_pitch, mean_roll);
  EXPECT_EQ(-median_pitch, median_roll);
  if (!has_mean) {
    EXPECT_EQ(0.0, mean_pitch);
    EXPECT_EQ(0.0, median_pitch);
    return "empty";
  }
  return std::to_string(mean_pitch) + " " + std::to_string(median_pitch);
}
}  // namespace

TEST(WarpImage, WarpsByAnglesThatLeaveTheImageInView)
{
  const cv::Mat image(480, 640, CV_8UC1, cv::Scalar(100));
  const double degree = M_PI / 180.0;

  const cv::Mat same = siu::WarpImage(image, 0.0, 0.0);
  EXPECT_NEAR(640, same.cols, 2);
  EXPECT_NEAR(480, same.rows, 2);
  EXPECT_EQ(100, same.at<uchar>(240, 320));

  // One side of the image is closer to the horizon, so it's stretched.
  const cv::Mat warped = siu::WarpImage(image, 0.0, 0.1 * degree);
  EXPECT_GT(warped.cols, 900);
  EXPECT_LT(warped.cols, 1000);
  EXPECT_GT(warped.rows, 1000);
  EXPECT_LT(warped.rows, 1200);

  // This is nearly as large as OpenCV allows.
  const cv::Mat column(20, 1, CV_8UC1, cv::Scalar(100));
  EXPECT_NEAR(32000, siu::WarpImage(column, 0.0, std::acos(19.0 / 32000.0)).rows, 10);
}

TEST(WarpImage, RejectsAnglesThatMakeTheImageTooLarge)
{
  const cv::Mat column(20, 1, CV_8UC1, cv::Scalar(100));
  const cv::Mat row(1, 20, CV_8UC1, cv::Scalar(100));
  for (const double angle : {M_PI_2, -M_PI_2, 3 * M_PI_2, std::acos(19.0 / 1e12)}) {
    SCOPED_TRACE(angle);
    // These used to crash, because the size doesn't fit in an integer.
    EXPECT_THROW(siu::WarpImage(column, 0.0, angle), cv::Exception);
    EXPECT_THROW(siu::WarpImage(row, angle, 0.0), cv::Exception);
  }

  // OpenCV has always rejected these, because they're just too large.
  EXPECT_THROW(siu::WarpImage(column, 0.0, std::acos(19.0 / 40000.0)), cv::Exception);
  EXPECT_THROW(siu::WarpImage(row, std::acos(19.0 / 40000.0), 0.0), cv::Exception);
}

TEST(WarpImage, RejectsAnglesThatMoveTheImageTooFar)
{
  // One pixel stays one pixel, but its position doesn't fit in an integer.
  const cv::Mat pixel(1, 1, CV_8UC1, cv::Scalar(100));
  EXPECT_THROW(siu::WarpImage(pixel, 0.0, M_PI_2), cv::Exception);
  EXPECT_THROW(siu::WarpImage(pixel, 0.0, -M_PI_2), cv::Exception);
  EXPECT_THROW(siu::WarpImage(pixel, M_PI_2, 0.0), cv::Exception);
  EXPECT_THROW(siu::WarpImage(pixel, -M_PI_2, 0.0), cv::Exception);
}

TEST(WarpImage, RejectsAnglesThatAreNotFinite)
{
  const cv::Mat image(20, 20, CV_8UC1, cv::Scalar(100));
  for (const double angle : {std::numeric_limits<double>::quiet_NaN(),
      std::numeric_limits<double>::infinity()})
  {
    EXPECT_THROW(siu::WarpImage(image, angle, 0.0), cv::Exception);
    EXPECT_THROW(siu::WarpImage(image, 0.0, angle), cv::Exception);
  }
}

TEST(PitchAndRollEstimatorQueue, StartsEmpty)
{
  siu::PitchAndRollEstimatorQueue queue;
  EXPECT_EQ("empty", Stats(queue));
}

TEST(PitchAndRollEstimatorQueue, UsesEverySample)
{
  siu::PitchAndRollEstimatorQueue queue;
  Load(queue, {4.0});
  EXPECT_EQ("4.000000 4.000000", Stats(queue));
  Load(queue, {1.0});
  EXPECT_EQ("2.500000 2.500000", Stats(queue));
  Load(queue, {7.0});
  EXPECT_EQ("4.000000 4.000000", Stats(queue));
}

TEST(PitchAndRollEstimatorQueue, KeepsTheNewestSamplesWhenFull)
{
  siu::PitchAndRollEstimatorQueue queue;
  queue.SetBufferSize(3);
  Load(queue, {1.0, 2.0, 3.0, 4.0, 8.0});
  EXPECT_EQ("5.000000 4.000000", Stats(queue));
}

TEST(PitchAndRollEstimatorQueue, KeepsTheNewestSamplesWhenResized)
{
  siu::PitchAndRollEstimatorQueue queue;
  queue.SetBufferSize(3);
  Load(queue, {1.0, 2.0, 3.0, 4.0, 8.0});

  // Growing keeps 3, 4 and 8, and makes room for more.
  queue.SetBufferSize(5);
  EXPECT_EQ("5.000000 4.000000", Stats(queue));
  Load(queue, {9.0});
  EXPECT_EQ("6.000000 6.000000", Stats(queue));

  // Shrinking keeps the newest, 8 and 9.
  queue.SetBufferSize(2);
  EXPECT_EQ("8.500000 8.500000", Stats(queue));
  Load(queue, {1.0});
  EXPECT_EQ("5.000000 5.000000", Stats(queue));
}

TEST(PitchAndRollEstimatorQueue, KeepsOneSampleForASizeOfZero)
{
  siu::PitchAndRollEstimatorQueue queue;
  queue.SetBufferSize(0);
  Load(queue, {1.0, 2.0});
  EXPECT_EQ("2.000000 2.000000", Stats(queue));
}

TEST(PitchAndRollEstimatorQueue, CanBeReusedAfterClearing)
{
  siu::PitchAndRollEstimatorQueue queue;
  Load(queue, {1.0, 2.0});
  queue.Clear();
  EXPECT_EQ("empty", Stats(queue));
  Load(queue, {6.0});
  EXPECT_EQ("6.000000 6.000000", Stats(queue));
}

namespace
{
/// @p points as a column of 2D points, the form matching produces.
cv::Mat Points(const std::vector<cv::Point2f> & points)
{
  return cv::Mat(points, true).reshape(2, static_cast<int>(points.size()));
}
}  // namespace

TEST(PitchAndRollEstimator, EstimatesAnAngleFromMatchingPoints)
{
  // A grid of points, and the same grid moved by (5, 3) pixels.
  std::vector<cv::Point2f> points1;
  std::vector<cv::Point2f> points2;
  for (int x = 100; x <= 500; x += 100) {
    for (int y = 100; y <= 400; y += 100) {
      points1.emplace_back(x, y);
      points2.emplace_back(x + 5, y + 3);
    }
  }

  double pitch = 1.0;
  double roll = 1.0;
  const cv::Mat transform = siu::PitchAndRollEstimator::EstimateNominalAngle(
    Points(points1), Points(points2), cv::Size(640, 480), pitch, roll);
  EXPECT_FALSE(transform.empty());
  EXPECT_LT(std::abs(pitch), 0.001);
  EXPECT_LT(std::abs(roll), 0.001);
}

TEST(PitchAndRollEstimator, FindsNoAngleWithoutEnoughPoints)
{
  const cv::Mat point1 = Points({{100.0F, 100.0F}});
  const cv::Mat point2 = Points({{105.0F, 103.0F}});
  double pitch = 1.0;
  double roll = 1.0;
  const cv::Mat transform = siu::PitchAndRollEstimator::EstimateNominalAngle(
    point1, point2, cv::Size(640, 480), pitch, roll);
  EXPECT_TRUE(transform.empty());
  EXPECT_EQ(0.0, pitch);
  EXPECT_EQ(0.0, roll);
}

TEST(PitchAndRollEstimatorQueue, IgnoresAnEstimateWithoutEnoughPoints)
{
  siu::PitchAndRollEstimatorQueue queue;
  queue.GenerateNewEstimate(
    Points({{100.0F, 100.0F}}), Points({{105.0F, 103.0F}}), cv::Size(640, 480));
  EXPECT_EQ("empty", Stats(queue));
}
