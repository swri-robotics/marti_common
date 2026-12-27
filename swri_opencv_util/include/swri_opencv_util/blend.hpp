// *****************************************************************************
//
// Copyright (c) 2018-2026, Southwest Research Institute® (SwRI®)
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

#ifndef SWRI_OPENCV_UTIL__BLEND_HPP_
#define SWRI_OPENCV_UTIL__BLEND_HPP_

#include <opencv2/core.hpp>

namespace swri_opencv_util
{

cv::Mat blend(
  const cv::Mat & src1,
  const cv::Mat & alpha1,
  const cv::Mat & src2,
  const cv::Mat & alpha2);

cv::Mat blend(
  const cv::Mat & overlay,
  const cv::Mat & base,
  double aplha);

/**
 * Overlays @p color on @p src wherever @p mask is set, with an opacity of
 * @p alpha from 0 to 1.
 *
 * @param src   An 8-bit, 16-bit or floating point image, with 1 or 3 channels.
 *              Its channel order sets the order of @p color.
 *
 * @return A CV_8UC3 image, or an empty image for any other type of @p src.
 */
cv::Mat overlayColor(
  const cv::Mat & src,
  const cv::Mat & mask,
  const cv::Scalar & color,
  double alpha);
}  // namespace swri_opencv_util

#endif  // SWRI_OPENCV_UTIL__BLEND_HPP_
