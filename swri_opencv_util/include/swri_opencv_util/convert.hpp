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

#ifndef SWRI_OPENCV_UTIL__CONVERT_HPP_
#define SWRI_OPENCV_UTIL__CONVERT_HPP_

#include <cstdint>

#include <opencv2/core.hpp>

namespace swri_opencv_util
{
/**
 * Converts @p mat, with 1, 3 or 4 channels of any depth, to a BGRA image with
 * 8 bits per channel, scaling each value v to a * v + b.
 *
 * @param mask   Optional; pixels where it is 0 are made transparent black.
 * @param is_rgb Whether a color @p mat is in RGB order rather than BGR.
 * @param a      0 to scale the values where @p mask is set to span 0 to 255.
 *
 * @return The converted image, or an empty one for any other number of
 *         channels.
 */
cv::Mat ToBgra8(
  const cv::Mat & mat,
  const cv::Mat & mask = cv::Mat(),
  bool is_rgb = false,
  double a = 0.0,     // assume auto-scaling
  double b = 0.0);

void SetAlpha(cv::Mat & mat, uint8_t alpha);
}  // namespace swri_opencv_util

#endif  // SWRI_OPENCV_UTIL__CONVERT_HPP_
