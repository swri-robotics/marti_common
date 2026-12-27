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

TEST(WarpImage, KeepsTheSizeRealisticForARealFocalLength)
{
  const double degree = M_PI / 180.0;
  const cv::Mat image(480, 640, CV_8UC1, cv::Scalar(100));
  for (const double focal_length : {500.0, 5000.0}) {
    SCOPED_TRACE(focal_length);
    const cv::Mat same = siu::WarpImage(image, 0.0, 0.0, focal_length);
    EXPECT_NEAR(640, same.cols, 2);
    EXPECT_NEAR(480, same.rows, 2);
    EXPECT_EQ(100, same.at<uchar>(240, 320));

    // The horizon is far from the image, so this only changes the size a little.
    for (const double angle : {-10.0, -1.0, 1.0, 10.0}) {
      SCOPED_TRACE(angle);
      const cv::Mat pitched = siu::WarpImage(image, 0.0, angle * degree, focal_length);
      EXPECT_NEAR(655, pitched.cols, 20);
      EXPECT_NEAR(515, pitched.rows, 40);
      const cv::Mat rolled = siu::WarpImage(image, angle * degree, 0.0, focal_length);
      EXPECT_NEAR(670, rolled.cols, 40);
      EXPECT_NEAR(490, rolled.rows, 20);
    }
  }
}

TEST(WarpImage, HasADefaultFocalLengthOfOnePixel)
{
  cv::Mat image(48, 64, CV_8UC1);
  cv::randu(image, 0, 255);
  const cv::Mat expected = siu::WarpImage(image, 0.002, -0.003, 1.0);
  const cv::Mat actual = siu::WarpImage(image, 0.002, -0.003);
  ASSERT_EQ(expected.size(), actual.size());
  EXPECT_EQ(0, cv::norm(expected, actual, cv::NORM_INF));
}

TEST(WarpImage, RejectsFocalLengthsThatAreNotPositive)
{
  const cv::Mat image(20, 20, CV_8UC1, cv::Scalar(100));
  const cv::Mat points(4, 1, CV_32FC2, cv::Scalar(5, 5));
  const std::vector<cv::KeyPoint> key_points(4);
  const double infinity = std::numeric_limits<double>::infinity();
  // The last two don't fit in a float, which OpenCV uses.
  for (const double focal_length : {0.0, -500.0, infinity, -infinity, std::nan(""), 1e-60, 1e60}) {
    SCOPED_TRACE(focal_length);
    cv::Mat warped;
    std::vector<cv::KeyPoint> warped_key_points;
    double pitch;
    double roll;
    siu::PitchAndRollEstimatorQueue queue;
    EXPECT_THROW(siu::WarpImage(image, 0.0, 0.0, focal_length), cv::Exception);
    EXPECT_THROW(
      siu::WarpPoints(0.0, 0.0, image.size(), points, warped, focal_length), cv::Exception);
    EXPECT_THROW(
      siu::WarpPoints(0.0, 0.0, image.size(), key_points, warped_key_points, focal_length),
      cv::Exception);
    EXPECT_THROW(
      siu::PitchAndRollEstimator::EstimateNominalAngle(
        points, points, image.size(), pitch, roll, focal_length), cv::Exception);
    EXPECT_THROW(
      queue.GenerateNewEstimate(points, points, image.size(), focal_length), cv::Exception);
    EXPECT_THROW(
      queue.WarpPoints(points, warped, image.size(), true, focal_length), cv::Exception);
    EXPECT_EQ("empty", Stats(queue));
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

/// Warps a point the way that a camera would see it if it was rotated.
cv::Point2d WarpPoint(
  const cv::Point2d & point, double pitch, double roll, const cv::Size & size, double focal_length)
{
  const cv::Point2d center((size.width - 1) / 2.0, (size.height - 1) / 2.0);
  const double x = (point.x - center.x) / focal_length;
  const double y = (point.y - center.y) / focal_length;
  // The pitch is around the y axis, and then the roll is around the x axis.
  const double pitched_x = std::cos(pitch) * x - std::sin(pitch);
  const double pitched_z = std::sin(pitch) * x + std::cos(pitch);
  const double rolled_y = std::cos(roll) * y + std::sin(roll) * pitched_z;
  const double rolled_z = -std::sin(roll) * y + std::cos(roll) * pitched_z;
  return center + focal_length / rolled_z * cv::Point2d(pitched_x, rolled_y);
}

/// Undoes WarpPoint().
cv::Point2d UnwarpPoint(
  const cv::Point2d & point, double pitch, double roll, const cv::Size & size, double focal_length)
{
  const cv::Point2d center((size.width - 1) / 2.0, (size.height - 1) / 2.0);
  const double x = (point.x - center.x) / focal_length;
  const double y = (point.y - center.y) / focal_length;
  const double unrolled_y = std::cos(roll) * y - std::sin(roll);
  const double unrolled_z = std::sin(roll) * y + std::cos(roll);
  const double unpitched_x = std::cos(pitch) * x + std::sin(pitch) * unrolled_z;
  const double unpitched_z = -std::sin(pitch) * x + std::cos(pitch) * unrolled_z;
  return center + focal_length / unpitched_z * cv::Point2d(unpitched_x, unrolled_y);
}
}  // namespace

TEST(WarpPoints, MatchesARotatedCamera)
{
  const cv::Size size(640, 480);
  const std::vector<cv::Point2f> corners = {{0, 0}, {639, 0}, {0, 479}, {639, 479}, {200, 300}};
  std::vector<cv::KeyPoint> key_points;
  cv::KeyPoint::convert(corners, key_points);

  for (const double focal_length : {500.0, 3000.0}) {
    for (const double pitch : {-0.2, 0.0, 0.1}) {
      for (const double roll : {-0.1, 0.0, 0.3}) {
        SCOPED_TRACE(testing::Message() << focal_length << " " << pitch << " " << roll);
        cv::Mat warped;
        siu::WarpPoints(pitch, roll, size, Points(corners), warped, focal_length);
        std::vector<cv::KeyPoint> warped_key_points;
        siu::WarpPoints(pitch, roll, size, key_points, warped_key_points, focal_length);
        ASSERT_EQ(static_cast<int>(corners.size()), warped.rows);
        ASSERT_EQ(corners.size(), warped_key_points.size());
        for (size_t i = 0; i < corners.size(); ++i) {
          const cv::Point2d expected = WarpPoint(corners[i], pitch, roll, size, focal_length);
          const auto actual = warped.at<cv::Vec2f>(static_cast<int>(i), 0);
          EXPECT_NEAR(expected.x, actual[0], 0.01);
          EXPECT_NEAR(expected.y, actual[1], 0.01);
          EXPECT_EQ(actual[0], warped_key_points[i].pt.x);
          EXPECT_EQ(actual[1], warped_key_points[i].pt.y);
        }
      }
    }
  }
}

TEST(PitchAndRollEstimator, EstimatesTheAnglesOfARealCamera)
{
  const double degree = M_PI / 180.0;
  const cv::Size size(640, 480);
  for (const double focal_length : {500.0, 1000.0}) {
    for (const cv::Point2d & angles : {cv::Point2d(2.0, -1.0), cv::Point2d(-4.0, 3.0)}) {
      SCOPED_TRACE(testing::Message() << focal_length << " " << angles);
      const double pitch = angles.x * degree;
      const double roll = angles.y * degree;

      // Flat ground, seen by a tilted camera before and after it moves and turns.
      std::vector<cv::Point2f> points1;
      std::vector<cv::Point2f> points2;
      for (int x = 20; x < 640; x += 60) {
        for (int y = 20; y < 480; y += 60) {
          const cv::Point2d moved(0.99 * x - 0.14 * y + 60, 0.14 * x + 0.99 * y - 20);
          points1.push_back(UnwarpPoint(cv::Point2d(x, y), pitch, roll, size, focal_length));
          points2.push_back(UnwarpPoint(moved, pitch, roll, size, focal_length));
        }
      }

      siu::PitchAndRollEstimatorQueue queue;
      // Each estimate uses random samples, so use the median of a few of them.
      for (int i = 0; i < 9; ++i) {
        queue.GenerateNewEstimate(Points(points1), Points(points2), size, focal_length);
      }
      double estimated_pitch;
      double estimated_roll;
      ASSERT_TRUE(queue.GetMedianPitchAndRoll(estimated_pitch, estimated_roll));
      EXPECT_NEAR(angles.x, estimated_pitch / degree, 0.25);
      EXPECT_NEAR(angles.y, estimated_roll / degree, 0.25);

      // Warping the points by the estimate puts them back on the flat ground.
      cv::Mat warped;
      queue.WarpPoints(Points(points1), warped, size, true, focal_length);
      EXPECT_NEAR(20.0, warped.at<cv::Vec2f>(0, 0)[0], 5.0);
      EXPECT_NEAR(20.0, warped.at<cv::Vec2f>(0, 0)[1], 5.0);
    }
  }
}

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

namespace
{
enum class Errors
{
  kNoise,
  kOutliers,
  kMovingObject,
};

/// Matches points on flat ground in two images from a tilted camera. The noise and
/// the size of the errors scale with the image.
void MatchPoints(
  double pitch, double roll, const cv::Size & size, double focal_length, Errors errors,
  std::vector<cv::Point2f> & points1, std::vector<cv::Point2f> & points2)
{
  const double scale = size.width / 640.0;
  cv::RNG random(1);
  const auto add_noise = [&](const cv::Point2d & point) {
      return cv::Point2f(
        point + scale * cv::Point2d(random.gaussian(0.5), random.gaussian(0.5)));
    };
  for (int i = 0; i < 300; ++i) {
    const cv::Point2d ground(
      random.uniform(0.02, 0.98) * size.width, random.uniform(0.02, 0.98) * size.height);
    const cv::Point2d moved(
      0.99 * ground.x - 0.14 * ground.y + 60 * scale,
      0.14 * ground.x + 0.99 * ground.y - 20 * scale);
    const cv::Point2d point1 = UnwarpPoint(ground, pitch, roll, size, focal_length);
    cv::Point2d point2 = UnwarpPoint(moved, pitch, roll, size, focal_length);
    if (errors == Errors::kOutliers && random.uniform(0.0, 1.0) < 0.4) {
      point2 += scale * cv::Point2d(random.uniform(-25.0, 25.0), random.uniform(-25.0, 25.0));
    } else if (errors == Errors::kMovingObject && ground.x < 0.25 * size.width) {
      point2 += scale * cv::Point2d(12.0, 9.0);
    }
    points1.push_back(add_noise(point1));
    points2.push_back(add_noise(point2));
  }
}
}  // namespace

TEST(PitchAndRollEstimator, ToleratesErrorsInImagesOfAnySize)
{
  const double degree = M_PI / 180.0;
  for (const cv::Size & size : {cv::Size(640, 480), cv::Size(4000, 3000)}) {
    // This is the same camera, with more pixels.
    const double focal_length = size.width * 500.0 / 640.0;
    for (const Errors errors : {Errors::kNoise, Errors::kOutliers, Errors::kMovingObject}) {
      for (const cv::Point2d & angles : {cv::Point2d(2.0, -1.0), cv::Point2d(-9.0, 6.0)}) {
        SCOPED_TRACE(testing::Message() << size << " " << static_cast<int>(errors) << angles);
        std::vector<cv::Point2f> points1;
        std::vector<cv::Point2f> points2;
        MatchPoints(
          angles.x * degree, angles.y * degree, size, focal_length, errors, points1, points2);

        double pitch;
        double roll;
        const cv::Mat transform = siu::PitchAndRollEstimator::EstimateNominalAngle(
          Points(points1), Points(points2), size, pitch, roll, focal_length);
        ASSERT_FALSE(transform.empty());
        EXPECT_NEAR(angles.x, pitch / degree, 0.6);
        EXPECT_NEAR(angles.y, roll / degree, 0.6);

        // The camera turned by atan(0.14 / 0.99), or 8 degrees.
        EXPECT_NEAR(0.14, transform.at<float>(1, 0), 0.01);
      }
    }
  }
}

TEST(PitchAndRollEstimator, FindsNoAngleIfTooFewPointsAgree)
{
  // Any two points fit whatever the angle is, and the others are too far away.
  const cv::Mat points1 = Points({{100, 100}, {500, 100}, {300, 400}, {100, 400}});
  const cv::Mat points2 = Points({{105, 103}, {505, 103}, {10, 10}, {600, 20}});
  double pitch = 1.0;
  double roll = 1.0;
  const cv::Mat transform = siu::PitchAndRollEstimator::EstimateNominalAngle(
    points1, points2, cv::Size(640, 480), pitch, roll);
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
