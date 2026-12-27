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

#ifndef SWRI_OPENCV_UTIL__MODEL_FIT_HPP_
#define SWRI_OPENCV_UTIL__MODEL_FIT_HPP_

#include <cstdint>
#include <vector>

#include <opencv2/core.hpp>

#include "swri_math_util/random.hpp"
#include "swri_math_util/ransac.hpp"

#include "swri_opencv_util/models.hpp"

namespace swri_opencv_util
{
// The functions in this file take lists of 2D or 3D points with CV_32F
// coordinates, in any of these layouts:
//
//   - A single row or column, with a channel for each coordinate.
//   - A single channel, with a row for each point and a column for each
//     coordinate.
//
// Lists of matching points have to be in the same layout as each other.  Inliers
// are returned in the layout of the points that they came from.  The result is
// an empty matrix, or a model that is all zeros, if the input isn't a list of
// points.

template<class Model>
cv::Mat FindModel2d(
  const cv::Mat & points1,
  const cv::Mat & points2,
  cv::Mat & inliers1,
  cv::Mat & inliers2,
  std::vector<uint32_t> & good_points,
  int32_t & iterations,
  double max_error = 1.0,
  double confidence = 0.9,
  int32_t max_iterations = 1000,
  swri_math_util::RandomGeneratorPtr rng = swri_math_util::RandomGeneratorPtr())
{
  cv::Mat model;
  good_points.clear();
  iterations = 0;

  // Put data into the expected format.
  cv::Mat correspondences;
  if (!ZipCorrespondences(points1, points2, correspondences)) {
    return model;
  }

  // Run RANSAC to robustly fit a rigid transform model to the set of
  // corresponding points.
  swri_math_util::Ransac<Model> ransac(rng);

  Model fit_model(correspondences);
  model = ransac.FitModel(
    fit_model, max_error, confidence, 1, max_iterations, good_points, iterations);

  if (good_points.empty()) {
    return model;
  }

  // Populate output data.
  inliers1 = SelectPoints(points1, 2, good_points);
  inliers2 = SelectPoints(points2, 2, good_points);

  return model;
}

cv::Mat FindTranslation2d(
  const cv::Mat & points1,
  const cv::Mat & points2,
  cv::Mat & inliers1,
  cv::Mat & inliers2,
  std::vector<uint32_t> & good_points,
  int32_t & iterations,
  double max_error = 1.0,
  double confidence = 0.9,
  int32_t max_iterations = 1000,
  swri_math_util::RandomGeneratorPtr rng = swri_math_util::RandomGeneratorPtr());

cv::Mat FindRigidTransform2d(
  const cv::Mat & points1,
  const cv::Mat & points2,
  cv::Mat & inliers1,
  cv::Mat & inliers2,
  std::vector<uint32_t> & good_points,
  int32_t & iterations,
  double max_error = 1.0,
  double confidence = 0.9,
  int32_t max_iterations = 1000,
  swri_math_util::RandomGeneratorPtr rng = swri_math_util::RandomGeneratorPtr());

// Returns a 2x3 transform that can be applied to points1 to align them to
// points2.
cv::Mat FitRigidTransform2d(const cv::Mat & points1, const cv::Mat & points2);

// Calculate 3x3 rotation matrix that can be applied to points1 to align them
// to points2.
cv::Mat FitRotation3d(const cv::Mat & points1, const cv::Mat & points2);

cv::Mat FindAffineTransform2d(
  const cv::Mat & points1,
  const cv::Mat & points2,
  cv::Mat & inliers1,
  cv::Mat & inliers2,
  std::vector<uint32_t> & good_points,
  int32_t & iterations,
  double max_error = 1.0,
  double confidence = 0.9,
  int32_t max_iterations = 1000,
  swri_math_util::RandomGeneratorPtr rng = swri_math_util::RandomGeneratorPtr());

/**
 * Finds the affine transform that best maps @p points1 onto @p points2, in
 * the least squares sense.
 *
 * @param points1 2D points, in any of the layouts above.
 * @param points2 The matching points, in the same layout.
 *
 * @return A 2 by 3 CV_32F transform, or an empty matrix if there are fewer
 *         than three points, they all lie on one line, or the inputs don't
 *         match.
 */
cv::Mat FitAffineTransform2d(const cv::Mat & points1, const cv::Mat & points2);

cv::Mat FindHomography(
  const cv::Mat & points1,
  const cv::Mat & points2,
  cv::Mat & inliers1,
  cv::Mat & inliers2,
  std::vector<uint32_t> & good_points,
  int32_t & iterations,
  double max_error = 1.0,
  double confidence = 0.9,
  int32_t max_iterations = 1000,
  swri_math_util::RandomGeneratorPtr rng = swri_math_util::RandomGeneratorPtr());

/**
 * Finds the plane through a point that has the most points near it, out of the
 * planes that are perpendicular to an axis.
 *
 * @param point_on_plane The point that the plane goes through.
 * @param perp_axis The axis.  The normal of the plane points along it.
 * @param max_angle_from_perp The largest angle between the normal and the axis,
 *                            in radians.
 * @param points At least two 3D points, in any of the layouts above.
 * @param inliers The points that are within @p max_error of the plane.
 * @param good_points The indices of the inliers.
 * @param iterations The number of samples that it tried.
 */
PlaneModel FindPerpendicularPlaneWithPoint(
  const cv::Vec3f & point_on_plane,
  const cv::Vec3f & perp_axis,
  double max_angle_from_perp,
  const cv::Mat & points,
  cv::Mat & inliers,
  std::vector<uint32_t> & good_points,
  int32_t & iterations,
  double max_error,
  double confidence,
  int32_t min_iterations,
  int32_t max_iterations,
  swri_math_util::RandomGeneratorPtr rng = swri_math_util::RandomGeneratorPtr());

PlaneModel FindPlane(
  const cv::Mat & points,
  cv::Mat & inliers,
  std::vector<uint32_t> & good_points,
  int32_t & iterations,
  double max_error = 1.0,
  double confidence = 0.9,
  int32_t min_iterations = 1,
  int32_t max_iterations = 1000,
  swri_math_util::RandomGeneratorPtr rng = swri_math_util::RandomGeneratorPtr());

PlaneModel FitPlane(const cv::Mat & points);

LineModel3d FindLine3d(
  const cv::Mat & points,
  cv::Mat & inliers,
  std::vector<uint32_t> & good_points,
  int32_t & iterations,
  double max_error = 1.0,
  double confidence = 0.9,
  int32_t min_iterations = 1,
  int32_t max_iterations = 1000,
  swri_math_util::RandomGeneratorPtr rng = swri_math_util::RandomGeneratorPtr());

LineModel3d FindOrthoLine3d(
  const cv::Mat & points,
  const LineModel3d & ortho,
  cv::Mat & inliers,
  std::vector<uint32_t> & good_points,
  int32_t & iterations,
  double max_error = 1.0,
  double confidence = 0.9,
  int32_t min_iterations = 1,
  int32_t max_iterations = 1000,
  swri_math_util::RandomGeneratorPtr rng = swri_math_util::RandomGeneratorPtr());

LineModel3d FitLine3d(const cv::Mat & points);

CrossModel3d FindCross3d(
  const cv::Mat & points,
  cv::Mat & inliers,
  std::vector<uint32_t> & good_points,
  int32_t & iterations,
  double max_error = 1.0,
  double confidence = 0.9,
  int32_t min_iterations = 1,
  int32_t max_iterations = 1000,
  swri_math_util::RandomGeneratorPtr rng = swri_math_util::RandomGeneratorPtr());
}  // namespace swri_opencv_util

#endif  // SWRI_OPENCV_UTIL__MODEL_FIT_HPP_
