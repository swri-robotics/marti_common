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
#include <string>

#include <opencv2/core.hpp>

#include "gtest/gtest.h"
#include "swri_image_util/draw_util.hpp"

namespace
{
/// The color @p value maps to, from @p min to @p max, as "r g b".
std::string Jet(float value, float min, float max)
{
  unsigned char r, g, b;
  swri_image_util::JetColorMap(r, g, b, value, min, max);
  return std::to_string(r) + " " + std::to_string(g) + " " + std::to_string(b);
}
}  // namespace

TEST(JetColorMap, RunsFromDarkBlueToRed)
{
  EXPECT_EQ("0 0 144", Jet(0.0F, 0.0F, 20.0F));
  EXPECT_EQ("0 0 255", Jet(5.0F, 0.0F, 20.0F));
  EXPECT_EQ("0 255 255", Jet(10.0F, 0.0F, 20.0F));
  EXPECT_EQ("255 255 0", Jet(15.0F, 0.0F, 20.0F));
  EXPECT_EQ("255 127 0", Jet(17.5F, 0.0F, 20.0F));
  EXPECT_EQ("255 0 0", Jet(20.0F, 0.0F, 20.0F));
}

TEST(JetColorMap, ClampsValuesOutsideTheRange)
{
  EXPECT_EQ("0 0 0", Jet(-1.0F, 0.0F, 20.0F));
  EXPECT_EQ("255 0 0", Jet(25.0F, 0.0F, 20.0F));
  EXPECT_EQ("0 0 0", Jet(9.0F, 10.0F, 20.0F));
  EXPECT_EQ("255 0 0", Jet(25.0F, 10.0F, 20.0F));
  EXPECT_EQ("255 0 0", Jet(5.0F, -10.0F, 0.0F));
}

TEST(JetColorMap, GivesTheSameColorsForAnyStartOfTheRange)
{
  for (float value = 0.0F; value <= 20.0F; value += 0.5F) {
    const std::string expected = Jet(value, 0.0F, 20.0F);
    EXPECT_EQ(expected, Jet(value + 10.0F, 10.0F, 30.0F)) << "at " << value;
    EXPECT_EQ(expected, Jet(value - 10.0F, -10.0F, 10.0F)) << "at " << value;
  }
}

TEST(DrawMatches, ReadsPointsFromAColumn)
{
  // Two points, in a column of a wider matrix, so that the column isn't
  // continuous in memory.
  cv::Mat wide(2, 3, CV_32FC2, cv::Scalar(-100.0F, -100.0F));
  cv::Mat points1 = wide.col(1);
  points1.at<cv::Vec2f>(0, 0) = cv::Vec2f(10.0F, 10.0F);
  points1.at<cv::Vec2f>(1, 0) = cv::Vec2f(30.0F, 20.0F);
  ASSERT_FALSE(points1.isContinuous());
  const cv::Mat points2 = points1.clone();

  const cv::Mat image(40, 40, CV_8UC3, cv::Scalar(0, 0, 0));
  cv::Mat drawn;
  swri_image_util::DrawMatches(
    drawn, image, image, points1, points2, cv::Scalar(0, 255, 0), false);

  // A circle with a radius of 3 is drawn around each point in the first image.
  ASSERT_EQ(cv::Size(80, 40), drawn.size());
  // The circles are anti-aliased, so they aren't quite the full color.
  EXPECT_GT(drawn.at<cv::Vec3b>(10, 13)[1], 200);
  EXPECT_GT(drawn.at<cv::Vec3b>(20, 33)[1], 200);
  // Nothing is drawn around the rest of the matrix's first row.
  EXPECT_EQ(cv::Vec3b(0, 0, 0), drawn.at<cv::Vec3b>(30, 13));
}
