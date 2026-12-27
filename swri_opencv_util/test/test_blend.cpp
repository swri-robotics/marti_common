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
#include <opencv2/core.hpp>

#include "gtest/gtest.h"
#include "swri_opencv_util/blend.hpp"

namespace sou = swri_opencv_util;

namespace
{
const cv::Size kSize(4, 2);

/// A mask set on the left half of the image.
cv::Mat LeftHalf()
{
  cv::Mat mask = cv::Mat::zeros(kSize, CV_8UC1);
  mask(cv::Rect(0, 0, 2, 2)).setTo(255);
  return mask;
}

/// The pixel at (@p x, 0) of a CV_8UC3 image.
cv::Vec3b Pixel(const cv::Mat & image, int x)
{
  return image.at<cv::Vec3b>(0, x);
}
}  // namespace

TEST(OverlayColor, OverlaysAColorImage)
{
  const cv::Mat src(kSize, CV_8UC3, cv::Scalar(100, 0, 200));
  const cv::Mat result = sou::overlayColor(src, LeftHalf(), cv::Scalar(0, 255, 0), 0.5);
  ASSERT_EQ(CV_8UC3, result.type());
  ASSERT_EQ(kSize, result.size());
  EXPECT_EQ(cv::Vec3b(50, 128, 100), Pixel(result, 0));
  EXPECT_EQ(cv::Vec3b(100, 0, 200), Pixel(result, 3));
}

TEST(OverlayColor, OverlaysAGrayscaleImage)
{
  const cv::Mat src(kSize, CV_8UC1, cv::Scalar(100));
  const cv::Mat result = sou::overlayColor(src, LeftHalf(), cv::Scalar(0, 0, 200), 0.5);
  ASSERT_EQ(CV_8UC3, result.type());
  EXPECT_EQ(cv::Vec3b(50, 50, 150), Pixel(result, 0));
  EXPECT_EQ(cv::Vec3b(100, 100, 100), Pixel(result, 3));
}

TEST(OverlayColor, OverlaysWideImages)
{
  const cv::Mat gray(kSize, CV_16UC1, cv::Scalar(100));
  EXPECT_EQ(
    cv::Vec3b(100, 100, 100),
    Pixel(sou::overlayColor(gray, LeftHalf(), cv::Scalar(0, 0, 0), 0.0), 0));

  const cv::Mat color(kSize, CV_32FC3, cv::Scalar(10, 20, 30));
  EXPECT_EQ(
    cv::Vec3b(10, 20, 30),
    Pixel(sou::overlayColor(color, LeftHalf(), cv::Scalar(0, 0, 0), 0.0), 3));
}

TEST(OverlayColor, ReplacesTheMaskedPixelsAtFullOpacity)
{
  const cv::Mat src(kSize, CV_8UC3, cv::Scalar(100, 0, 200));
  const cv::Mat result = sou::overlayColor(src, LeftHalf(), cv::Scalar(0, 255, 0), 1.0);
  ASSERT_EQ(CV_8UC3, result.type());
  EXPECT_EQ(cv::Vec3b(0, 255, 0), Pixel(result, 0));
  EXPECT_EQ(cv::Vec3b(100, 0, 200), Pixel(result, 3));
}

TEST(OverlayColor, RejectsUnsupportedImages)
{
  const cv::Mat src(kSize, CV_8UC4, cv::Scalar(1, 2, 3, 4));
  EXPECT_TRUE(sou::overlayColor(src, LeftHalf(), cv::Scalar(0, 0, 0), 0.5).empty());
}

TEST(Blend, WeightsAColorImageBySingleChannelAlphas)
{
  const cv::Mat top(kSize, CV_8UC3, cv::Scalar(200, 100, 0));
  const cv::Mat base(kSize, CV_8UC3, cv::Scalar(0, 100, 200));
  const cv::Mat top_alpha(kSize, CV_32F, cv::Scalar(1.0));
  const cv::Mat base_alpha(kSize, CV_32F, cv::Scalar(3.0));
  const cv::Mat result = sou::blend(top, top_alpha, base, base_alpha);
  ASSERT_EQ(CV_8UC3, result.type());
  EXPECT_EQ(cv::Vec3b(50, 100, 150), Pixel(result, 0));
}
