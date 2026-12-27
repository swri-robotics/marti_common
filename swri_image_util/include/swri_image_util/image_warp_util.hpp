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

#ifndef SWRI_IMAGE_UTIL__IMAGE_WARP_UTIL_HPP_
#define SWRI_IMAGE_UTIL__IMAGE_WARP_UTIL_HPP_

#include <cstddef>
#include <string>
#include <vector>

// OpenCV Libraries
#include <opencv2/core.hpp>
#include <opencv2/stitching.hpp>

#include <rclcpp/rclcpp.hpp>

namespace swri_image_util
{
/**
   * Warps an image to correct for the pitch and roll of the camera
   *
   * @param[in]  image  The image to warp
   * @param[in]  roll   The roll used to warp the image, in radians
   * @param[in]  pitch  The pitch used to warp the image, in radians
   * @param[in]  focal_length  The camera's focal length, in pixels. The angles
   *             are only the camera's real angles if this is too. The default
   *             of 1 exaggerates them by hundreds or thousands of times.
   *
   * @return     The warped image, which can have a different size
   *
   * @throws cv::Exception if the warped image would be 32767 pixels or more on
   *         a side.  It's infinitely large if a corner is on the horizon.
   * @throws cv::Exception if the focal length isn't positive and finite
   */
cv::Mat WarpImage(
  const cv::Mat & image,
  double roll,
  double pitch,
  double focal_length = 1.0);

/**
   * Warps a matrix of points (in the same form as the inliers)
   *
   * @param[in]  pitch      The pitch used to warp the point
   * @param[in]  roll       The roll used to warp the point
   * @param[in]  image_size The size of the (unwarped) image
   * @param[in]  pts_in     The points to warp
   * @param[out] pts_out    The warped points
   * @param[in]  focal_length  The camera's focal length, in pixels, which is
   *                        the same as for WarpImage()
   *
   * @throws cv::Exception if the focal length isn't positive and finite
   */
void WarpPoints(
  double pitch,
  double roll,
  const cv::Size & image_size,
  const cv::Mat & pts_in,
  cv::Mat & pts_out,
  double focal_length = 1.0);

/**
   * Warps a matrix of points (in the same form as the inliers)
   *
   * @param[in]  pitch      The pitch used to warp the point
   * @param[in]  roll       The roll used to warp the point
   * @param[in]  image_size The size of the (unwarped) image
   * @param[in]  pts_in     The points to warp
   * @param[out] pts_out    The warped points
   * @param[in]  focal_length  The camera's focal length, in pixels, which is
   *                        the same as for WarpImage()
   *
   * @throws cv::Exception if the focal length isn't positive and finite
   */
void WarpPoints(
  double pitch,
  double roll,
  const cv::Size & image_size,
  const std::vector<cv::KeyPoint> & pts_in,
  std::vector<cv::KeyPoint> & pts_out,
  double focal_length = 1.0);

/**
   * @brief      Gets the rotation matrix associated with the specified pitch
   *             and roll values
   *
   * @param[in]  pitch    The pitch value
   * @param[in]  roll     The roll value
   * @param[in]  yaw      The yaw value (default = 0.0);
   *
   * @retval     Returns the appropriately formatted rotation matrix
   */
cv::Mat GetR(double pitch, double roll, double yaw = 0.0);


/**
   * @brief      A class for estimating image warping based on perspective
   *             distortion.  Primarily intended for use with downward-facing
   *             camera methods.
   */
class PitchAndRollEstimator
{
public:
  /**
   * @brief      Constructor
   */
  PitchAndRollEstimator() {}


  /**
   * @brief      Estimates the nominal pitch and roll of the camera (from
   *             perfectly vertical) from two overlapping images.
   *
   * Implemented in swri_image_util::swri_image_util_display, because
   * show_image_diff displays the result with HighGUI.
   *
   * @return     Returns the rotation matrix for the computed pitch and roll
   */
  cv::Mat EstimateNominalAngle(
    double & nominal_pitch,
    double & nominal_roll,
    bool show_image_diff,
    rclcpp::Logger logger = rclcpp::get_logger("swri_image_util"));


  /**
   * @brief      Estimates the nominal pitch and roll of the camera (from
   *             perfectly vertical) from two overlapping images.
   *
   * This searches angles of up to about 0.01 degrees for each pixel of the focal
   * length, and no more than about 30 degrees. The estimate is more sensitive to
   * errors in the points if the focal length is long compared to the image.
   *
   * @param[in]  points1       Points from the first image
   * @param[in]  points2       The corresponding points from the second image
   * @param[in]  image_size    The size of the images
   * @param[out] nominal_pitch The pitch, in radians, or 0 if there is no estimate
   * @param[out] nominal_roll  The roll, in radians, or 0 if there is no estimate
   * @param[in]  focal_length  The camera's focal length, in pixels. The estimate
   *                           is only the camera's real angles if this is too,
   *                           and only suits functions that are given the same
   *                           focal length.
   *
   * @return     Returns the rigid transform between the warped points, which is
   *             empty if there is no estimate
   *
   * @throws cv::Exception if the focal length isn't positive and finite
   */
  static cv::Mat EstimateNominalAngle(
    const cv::Mat & points1,
    const cv::Mat & points2,
    const cv::Size & image_size,
    double & nominal_pitch,
    double & nominal_roll,
    double focal_length = 1.0);

private:
  cv::Mat im1_;
  cv::Mat im2_;

  cv::Mat K_;
  cv::Mat T_;

  std::vector<cv::KeyPoint> kp1_;
  std::vector<cv::KeyPoint> kp2_;
  cv::Mat descriptors1_;
  cv::Mat descriptors2_;

  cv::Mat kp1_matched_;
  cv::Mat kp2_matched_;

  cv::detail::PlaneWarper warper_;

  /**
   * @brief      Matches keypoints using loose geometric constraints and
   *             stores them in kp1_matched_ and kp2_matched_
   *
   * @retval     Returns false if unable to find valid matches
   */
  bool ComputeGeometricMatches(rclcpp::Logger logger = rclcpp::get_logger("swri_image_util"));


  /**
   * @brief      Estimates the "nearest" rigid, and corresponding full affine
   *             transformation for a set of matching points
   *
   * @param[in]  pts1
   * @param[in]  pts2
   * @param[out] T_affine
   * @param[out] T_rigid
   * @param[out] rms_error    The RMS (distance) error for inlier points using
   *                          the rigid transform
   *
   * @retval     Returns false if unable to find enough valid matches
   */
  static bool EstimateTransforms(
    cv::Mat & pts1,
    cv::Mat & pts2,
    cv::Mat & T_affine,
    cv::Mat & T_rigid,
    double & rms_error);

  /**
   * @brief      Warps a matrix of points (in the same form as the inliers)
   *
   * @param[in]  pitch      The pitch used to warp the point
   * @param[in]  roll       The roll used to warp the point
   * @param[in]  pts_in     The points to warp
   * @param[out] pts_out    The warped points
   */
  void WarpPoints(
    double pitch,
    double roll,
    const cv::Mat & pts_in,
    cv::Mat & pts_out,
    rclcpp::Logger logger = rclcpp::get_logger("swri_image_util"));

  /**
   * @brief      Warps a matrix of points (in the same form as the inliers)
   *
   * @param[in]  T          The 2D rigid transform to use for warping
   * @param[in]  pts_in     The points to warp
   * @param[out] pts_out    The warped points
   */
  void WarpAffinePoints(
    const cv::Mat & T,
    const cv::Mat & pts_in,
    cv::Mat & pts_out);
};

/**
   * @brief      A class for estimating image warping based on perspective
   *             distortion.  Primarily intended for use with downward-facing
   *             camera methods.
   */
class PitchAndRollEstimatorQueue
{
public:
  /**
   * @brief      Constructor
   */
  PitchAndRollEstimatorQueue();

  ~PitchAndRollEstimatorQueue() {}

  /**
   * @brief      Sets the circular buffer capacity for computing statistics,
   *             keeping the newest samples that fit
   *
   * @param[in]  buff_size    The desired size of the buffer, at least 1
   */
  void SetBufferSize(size_t buff_size = 50);

  /**
   * @brief      Clears the buffer
   */
  void Clear();

  /**
   * @brief      Warps points based on the stored estimated pitch and roll
   *
   * @param[in]  points_in      The input points matrix
   * @param[out] points_out     The output points matrix
   * @param[in]  image_size     The corresponding image size
   * @param[in]  use_median     Specify whether to use median or mean values,
   *                            default is use_median = true
   * @param[in]  focal_length   The camera's focal length, in pixels, which must
   *                            be the one that the estimates were made with
   */
  void WarpPoints(
    const cv::Mat & points_in,
    cv::Mat & points_out,
    const cv::Size & image_size,
    bool use_median = true,
    double focal_length = 1.0);

  /**
   * @brief      Estimates pitch and roll from corresponding points and loads
   *             the pitch and roll data onto the buffer
   *
   * @param[in]  points1      Points from first image
   * @param[in]  points2      Corresponding points from second image
   * @param[in]  image_size   The size of the image
   * @param[in]  focal_length The camera's focal length, in pixels
   */
  void GenerateNewEstimate(
    const cv::Mat & points1,
    const cv::Mat & points2,
    const cv::Size & image_size,
    double focal_length = 1.0);

  /**
   * @brief      Loads new pitch and roll data directly onto the buffer
   *
   * @param[in]  new_pitch    New pitch data
   * @param[in]  new_roll     New roll data
   */
  void LoadNewData(
    double new_pitch,
    double new_roll);

  /**
   * @brief      Computes the mean pitch and roll
   *
   * @param[out] pitch    The computed mean pitch (will be zero if buffer is
   *                      empty)
   * @param[out] roll     The computed mean roll  (will be zero if buffer is
   *                      empty)
   *
   * @retval     Returns false if the buffer is empty
   */
  bool GetMeanPitchAndRoll(
    double & pitch,
    double & roll);


  /**
   * @brief      Computes the median pitch and roll
   *
   * @param[out] pitch    The computed median pitch (will be zero if buffer is
   *                      empty)
   * @param[out] roll     The computed median roll (will be zero if buffer is
   *                      empty)
   *
   * @retval     Returns false if the buffer is empty
   */
  bool GetMedianPitchAndRoll(
    double & pitch,
    double & roll);

private:
  std::vector<double> pitches_;
  std::vector<double> rolls_;
  size_t filter_idx_;
  size_t num_elements_;

  double mean_pitch_;
  double mean_roll_;
  double median_pitch_;
  double median_roll_;

  /**
   * @brief      Computes the statistics on the data in the buffers
   */
  void ComputeStats();
};
}  // namespace swri_image_util

#endif  // SWRI_IMAGE_UTIL__IMAGE_WARP_UTIL_HPP_
