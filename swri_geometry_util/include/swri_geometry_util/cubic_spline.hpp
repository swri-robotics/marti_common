// *****************************************************************************
//
// Copyright (c) 2015-2026, Southwest Research Institute® (SwRI®)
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

#ifndef SWRI_GEOMETRY_UTIL__CUBIC_SPLINE_HPP_
#define SWRI_GEOMETRY_UTIL__CUBIC_SPLINE_HPP_

#include <vector>

#include <opencv2/core.hpp>
#include <tf2/LinearMath/Vector3.hpp>

namespace swri_geometry_util
{
/**
   * Fit a smooth curve through a list of points.
   *
   * The curve is a natural cubic spline over the distance along the path between
   * the points.
   *
   * @param[in]   points   The points that the curve goes through.  Points that
   *                       repeat the one before them don't change the curve.
   * @param[in]   delta    The approximate distance between interpolated points.
   *                       It has to be positive.
   * @param[out]  splines  The points on the curve between each pair of
   *                       consecutive points, including both of the pair.  It is
   *                       empty if there are fewer than two points.
   *
   * @returns False if @p delta isn't positive, or if a point isn't finite.
   */
bool CubicSplineInterpolation(
  const std::vector<cv::Vec2d> & points,
  double delta,
  std::vector<std::vector<cv::Vec2d>> & splines);

/// Fit a smooth curve through a list of 3D points, in the same way as in 2D.
bool CubicSplineInterpolation(
  const std::vector<tf2::Vector3> & points,
  double delta,
  std::vector<std::vector<tf2::Vector3>> & splines);
}  // namespace swri_geometry_util

#endif  // SWRI_GEOMETRY_UTIL__CUBIC_SPLINE_HPP_
