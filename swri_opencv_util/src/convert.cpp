// *****************************************************************************
//
// Copyright (c) 2014-2026, Southwest Research Institute® (SwRI®)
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

#include "swri_opencv_util/convert.hpp"

#include <algorithm>
#include <cfloat>
#include <vector>

#include <opencv2/imgproc.hpp>

namespace swri_opencv_util
{
// The smallest and largest values in any channel of @p mat, where @p mask is
// set, or everywhere if it's empty.
static void MinMax(const cv::Mat & mat, const cv::Mat & mask, double & min, double & max)
{
  if (mat.channels() == 1 || mask.empty()) {
    cv::minMaxLoc(mat, &min, &max, nullptr, nullptr, mask);
    return;
  }

  // minMaxLoc() only takes a mask for single channel images.
  std::vector<cv::Mat> channels;
  cv::split(mat, channels);
  min = DBL_MAX;
  max = -DBL_MAX;
  for (const cv::Mat & channel : channels) {
    double channel_min, channel_max;
    cv::minMaxLoc(channel, &channel_min, &channel_max, nullptr, nullptr, mask);
    min = std::min(min, channel_min);
    max = std::max(max, channel_max);
  }
}

cv::Mat ToBgra8(
  const cv::Mat & mat,
  const cv::Mat & mask,
  bool is_rgb,
  double a,
  double b)
{
  if (mat.empty()) {
    return mat;
  }

  // Autoscale if a is zero, so that the masked values span 0 to 255.
  if (a == 0) {
    double min, max;
    MinMax(mat, mask, min, max);
    a = 255.0 / std::max(max - min, DBL_EPSILON);
    b = -min * a;
  }

  cv::Mat scaled;
  mat.convertTo(scaled, CV_MAKETYPE(CV_8U, mat.channels()), a, b);

  cv::Mat color;
  if (scaled.channels() == 1) {
    cv::cvtColor(scaled, color, cv::COLOR_GRAY2BGRA);
  } else if (scaled.channels() == 3) {
    cv::cvtColor(scaled, color, is_rgb ? cv::COLOR_RGB2BGRA : cv::COLOR_BGR2BGRA);
  } else if (scaled.channels() == 4) {
    if (is_rgb) {
      cv::cvtColor(scaled, color, cv::COLOR_RGBA2BGRA);
    } else {
      color = scaled;
    }
  } else {
    return cv::Mat();
  }

  SetAlpha(color, 255);
  if (!mask.empty()) {
    color.setTo(cv::Scalar(0, 0, 0, 0), mask == 0);
  }
  return color;
}

void SetAlpha(cv::Mat & mat, uint8_t alpha)
{
  if (mat.type() == CV_8UC4) {
    for (int r = 0; r < mat.rows; r++) {
      for (int c = 0; c < mat.cols; c++) {
        mat.at<cv::Vec4b>(r, c)[3] = alpha;
      }
    }
  }
}
}  // namespace swri_opencv_util
