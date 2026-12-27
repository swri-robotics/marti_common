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

#include "swri_geometry_util/cubic_spline.hpp"

#include <cmath>
#include <cstddef>
#include <cstdint>

#include <Eigen/Dense>  // NOLINT(build/include_order)

namespace swri_geometry_util
{
namespace
{
template<int N>
bool InterpolateSplines(
  const std::vector<cv::Vec<double, N>> & points,
  double delta,
  std::vector<std::vector<cv::Vec<double, N>>> & splines)
{
  splines.clear();

  // This is written so that a NaN fails it.
  if (!(delta > 0)) {
    return false;
  }

  if (points.empty()) {
    return true;
  }

  const size_t num_points = points.size();

  // Accumulated distance along linear path.
  std::vector<double> s(num_points, 0.0);
  for (size_t i = 1; i < num_points; i++) {
    s[i] = s[i - 1] + cv::norm(points[i] - points[i - 1]);
  }

  const double total_distance = s.back();
  if (!std::isfinite(total_distance)) {
    return false;
  }

  // Normalize s to be [0:1]
  if (total_distance > 0) {
    for (double & distance : s) {
      distance /= total_distance;
    }
  }

  // The indices of the points that the splines are fit to.  This leaves out
  // points that repeat the one before them, since there is no distance between
  // them to divide by.
  std::vector<size_t> knots = {0};
  for (size_t i = 1; i < num_points; i++) {
    if (s[i] > s[knots.back()]) {
      knots.push_back(i);
    }
  }
  const Eigen::Index num_knots = static_cast<Eigen::Index>(knots.size());

  // Solve Az = u for the second derivatives, which are 0 at both ends.
  typedef Eigen::Matrix<double, Eigen::Dynamic, N> MatrixXNd;
  Eigen::MatrixXd A = Eigen::MatrixXd::Zero(num_knots, num_knots);
  MatrixXNd u = MatrixXNd::Zero(num_knots, N);
  A(0, 0) = 1;
  A(num_knots - 1, num_knots - 1) = 1;
  for (Eigen::Index k = 1; k < num_knots - 1; k++) {
    const size_t previous = knots[k - 1];
    const size_t current = knots[k];
    const size_t next = knots[k + 1];
    const double hi = s[next] - s[current];
    const double himl = s[current] - s[previous];

    A(k, k - 1) = himl;
    A(k, k) = 2 * (himl + hi);
    A(k, k + 1) = hi;
    for (int axis = 0; axis < N; axis++) {
      u(k, axis) = 6.0 * (
        (points[next][axis] - points[current][axis]) / hi -
        (points[current][axis] - points[previous][axis]) / himl);
    }
  }
  const MatrixXNd z = A.colPivHouseholderQr().solve(u);

  splines.resize(num_points - 1);
  Eigen::Index k = 0;
  for (size_t i = 0; i < num_points - 1; i++) {
    std::vector<cv::Vec<double, N>> & spline = splines[i];
    const cv::Vec<double, N> & start = points[i];
    const cv::Vec<double, N> & end = points[i + 1];

    spline.push_back(start);

    // There is nothing to add between repeated points.
    if (k + 1 < num_knots && knots[k + 1] == i + 1) {
      const double hi = s[i + 1] - s[i];
      const int32_t num_to_add = static_cast<int32_t>(cv::norm(end - start) / delta);
      const double normalized_delta = hi / (num_to_add + 1);

      // Add the additional points between waypoints
      for (int32_t j = 1; j <= num_to_add; j++) {
        const double si = s[i] + j * normalized_delta;
        const double from_start = si - s[i];
        const double to_end = s[i + 1] - si;

        cv::Vec<double, N> point;
        for (int axis = 0; axis < N; axis++) {
          const double z0 = z(k, axis);
          const double z1 = z(k + 1, axis);
          point[axis] =
            (z1 * std::pow(from_start, 3) + z0 * std::pow(to_end, 3)) / (6.0 * hi) +
            (end[axis] / hi - hi * z1 / 6.0) * from_start +
            (start[axis] / hi - hi * z0 / 6.0) * to_end;
        }
        spline.push_back(point);
      }
      k++;
    }

    spline.push_back(end);
  }

  return true;
}
}  // namespace

bool CubicSplineInterpolation(
  const std::vector<cv::Vec2d> & points,
  double delta,
  std::vector<std::vector<cv::Vec2d>> & splines)
{
  return InterpolateSplines(points, delta, splines);
}

bool CubicSplineInterpolation(
  const std::vector<tf2::Vector3> & points,
  double delta,
  std::vector<std::vector<tf2::Vector3>> & splines)
{
  std::vector<cv::Vec3d> cv_points(points.size());
  for (size_t i = 0; i < points.size(); i++) {
    cv_points[i] = cv::Vec3d(points[i].x(), points[i].y(), points[i].z());
  }

  std::vector<std::vector<cv::Vec3d>> cv_splines;
  bool result = InterpolateSplines(cv_points, delta, cv_splines);

  splines.resize(cv_splines.size());
  for (size_t i = 0; i < cv_splines.size(); i++) {
    splines[i].resize(cv_splines[i].size());
    for (size_t j = 0; j < cv_splines[i].size(); j++) {
      const cv::Vec3d & point = cv_splines[i][j];
      splines[i][j] = tf2::Vector3(point[0], point[1], point[2]);
    }
  }

  return result;
}
}  // namespace swri_geometry_util
