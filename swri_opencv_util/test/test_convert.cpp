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
#include "swri_opencv_util/convert.hpp"

namespace sou = swri_opencv_util;

namespace
{
/// A 2 by 2 @p type image with the values 10 and 20 in its first row, and 30
/// and 40 in its second, in every channel.
cv::Mat Ramp(int type)
{
  cv::Mat image(2, 2, type);
  cv::Mat channel(2, 2, CV_64F);
  channel.at<double>(0, 0) = 10;
  channel.at<double>(0, 1) = 20;
  channel.at<double>(1, 0) = 30;
  channel.at<double>(1, 1) = 40;
  std::vector<cv::Mat> channels(CV_MAT_CN(type), channel);
  cv::Mat merged;
  cv::merge(channels, merged);
  merged.convertTo(image, type);
  return image;
}

/// A mask of the first row.
cv::Mat FirstRow()
{
  cv::Mat mask = cv::Mat::zeros(2, 2, CV_8UC1);
  mask.row(0).setTo(255);
  return mask;
}
}  // namespace

TEST(ToBgra8, ScalesEveryKindOfImageWithoutAMask)
{
  for (const int type : {CV_8UC1, CV_16UC1, CV_32FC1, CV_8UC3, CV_32FC3, CV_8UC4}) {
    const cv::Mat bgra = sou::ToBgra8(Ramp(type));
    ASSERT_EQ(CV_8UC4, bgra.type()) << "for type " << type;
    // The values are stretched from 0 to 255, and every pixel is opaque.
    EXPECT_EQ(cv::Vec4b(0, 0, 0, 255), bgra.at<cv::Vec4b>(0, 0)) << "for type " << type;
    EXPECT_EQ(cv::Vec4b(255, 255, 255, 255), bgra.at<cv::Vec4b>(1, 1)) << "for type " << type;
  }
}

TEST(ToBgra8, UsesAGivenScaleWithoutAMask)
{
  for (const int type : {CV_8UC1, CV_32FC1, CV_8UC3, CV_32FC3, CV_8UC4}) {
    const cv::Mat bgra = sou::ToBgra8(Ramp(type), cv::Mat(), false, 2.0, 1.0);
    ASSERT_EQ(CV_8UC4, bgra.type()) << "for type " << type;
    EXPECT_EQ(cv::Vec4b(21, 21, 21, 255), bgra.at<cv::Vec4b>(0, 0)) << "for type " << type;
    EXPECT_EQ(cv::Vec4b(81, 81, 81, 255), bgra.at<cv::Vec4b>(1, 1)) << "for type " << type;
  }
}

TEST(ToBgra8, ScalesToTheMaskedValues)
{
  for (const int type : {CV_8UC1, CV_32FC1, CV_8UC3, CV_32FC3, CV_8UC4}) {
    const cv::Mat bgra = sou::ToBgra8(Ramp(type), FirstRow());
    ASSERT_EQ(CV_8UC4, bgra.type()) << "for type " << type;
    // 10 and 20 are stretched from 0 to 255, and the second row is cleared.
    EXPECT_EQ(cv::Vec4b(0, 0, 0, 255), bgra.at<cv::Vec4b>(0, 0)) << "for type " << type;
    EXPECT_EQ(cv::Vec4b(255, 255, 255, 255), bgra.at<cv::Vec4b>(0, 1)) << "for type " << type;
    EXPECT_EQ(cv::Vec4b(0, 0, 0, 0), bgra.at<cv::Vec4b>(1, 1)) << "for type " << type;
  }
}

TEST(ToBgra8, ConvertsRgbToBgr)
{
  const cv::Mat color(1, 1, CV_8UC3, cv::Scalar(200, 100, 0));
  const cv::Mat from_rgb = sou::ToBgra8(color, cv::Mat(), true, 1.0);
  const cv::Mat from_bgr = sou::ToBgra8(color, cv::Mat(), false, 1.0);
  EXPECT_EQ(cv::Vec4b(0, 100, 200, 255), from_rgb.at<cv::Vec4b>(0, 0));
  EXPECT_EQ(cv::Vec4b(200, 100, 0, 255), from_bgr.at<cv::Vec4b>(0, 0));
}

TEST(ToBgra8, RejectsTwoChannelImages)
{
  EXPECT_TRUE(sou::ToBgra8(cv::Mat(2, 2, CV_8UC2, cv::Scalar(1, 2))).empty());
}
