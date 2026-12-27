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

#ifndef SWRI_GEOMETRY_UTIL__INTERSECTION_HPP_
#define SWRI_GEOMETRY_UTIL__INTERSECTION_HPP_

#include <vector>

#include <opencv2/core.hpp>

#define HAVE_INT64_T_64  // Prevents conflict with OpenCV typedef of int64
#include <geos_c.h>  // NOLINT(build/include_order)
#undef HAVE_INT64_T_64

namespace swri_geometry_util
{
GEOSContextHandle_t GetContext();

/**
   * Calculate the instersection between two lines defined by 4 points.
   *
   * @param[in]   p1   First point of line segment 1.
   * @param[in]   p2   Second point of line segment 1.
   * @param[in]   p3   First point of line segment 2.
   * @param[in]   p4   Second point of line segment 2.
   * @param[out]  c    The intersection point.
   *
   * @returns True if the lines are not parallel.
   */
bool LineIntersection(
  const cv::Vec2d & p1,
  const cv::Vec2d & p2,
  const cv::Vec2d & p3,
  const cv::Vec2d & p4,
  cv::Vec2d & c);

/**
   * Calculate the instersection between two line segments defined by 4 points.
   *
   * In the case of parallel overlapping segments, the intersection point
   * closest to p1 is returned.
   *
   * Parallel segments can be up to about 1e-7 away from each other, to allow for
   * rounding.
   *
   * @param[in]   p1   First point of line segment 1.
   * @param[in]   p2   Second point of line segment 1.
   * @param[in]   p3   First point of line segment 2.
   * @param[in]   p4   Second point of line segment 2.
   * @param[out]  c    The intersection point.
   *
   * @returns True if the line segments intersect.
   */
bool LineSegmentIntersection(
  const cv::Vec2d & p1,
  const cv::Vec2d & p2,
  const cv::Vec2d & p3,
  const cv::Vec2d & p4,
  cv::Vec2d & c);

/**
   * Check if a point is on a line segment.
   *
   * The point can be up to about 1e-7 away from the line segment, to allow for
   * rounding.
   *
   * @param[in]   p1   The point.
   * @param[in]   p2   First point of the line segment.
   * @param[in]   p3   Second point of the line segment.
   *
   * @returns True if the point is on the line segment.
   */
bool PointOnLineSegment(
  const cv::Vec2d & p1,
  const cv::Vec2d & p2,
  const cv::Vec2d & p3);

/**
   * Check if any part of a line segment is in a polygon.
   *
   * This includes line segments that are completely inside of the polygon, and
   * ones that only touch its boundary.
   *
   * @param[in]   polygon  The vertices of the polygon, in order.
   * @param[in]   start    First point of the line segment.
   * @param[in]   end      Second point of the line segment.
   *
   * @returns True if any part of the line segment is in the polygon.
   */
bool LineSegmentIntersectsPolygon(
  const std::vector<cv::Vec2d> & polygon,
  const cv::Vec2d & start,
  const cv::Vec2d & end);

/**
   * Check if two polygons intersect.
   *
   * @param[in]   a    The vertices of the first polygon, in order.
   * @param[in]   b    The vertices of the second polygon, in order.
   *
   * @returns True if the polygons intersect.  This is false if either one has
   *          fewer than 3 vertices, or a coordinate that is NaN.
   */
bool PolygonsIntersect(
  const std::vector<cv::Vec2d> & a,
  const std::vector<cv::Vec2d> & b);

/**
   * Check if two polygons intersect.
   *
   * @param[in]   a    The vertices of the first polygon, in order.
   * @param[in]   b    The vertices of the second polygon, in order.
   * @param[in]   ctx  A context from GetContext().
   *
   * @returns True if the polygons intersect.  This is false if either one has
   *          fewer than 3 vertices, or a coordinate that is NaN.
   */
bool PolygonsIntersect(
  const std::vector<cv::Vec2d> & a,
  const std::vector<cv::Vec2d> & b,
  GEOSContextHandle_t & ctx);

/**
   * Calculate the area of the intersection of two polygons.
   *
   * @param[in]   a    The vertices of the first polygon, in order.
   * @param[in]   b    The vertices of the second polygon, in order.
   *
   * @returns The area.  This is 0 if either polygon has fewer than 3 vertices or
   *          a coordinate that is NaN, or if GEOS can't calculate it, which can
   *          happen if a polygon's edges cross each other.
   */
double PolygonIntersectionArea(
  const std::vector<cv::Vec2d> & a,
  const std::vector<cv::Vec2d> & b);

/**
   * Calculate the area of the intersection of two polygons.
   *
   * @param[in]   a    The vertices of the first polygon, in order.
   * @param[in]   b    The vertices of the second polygon, in order.
   * @param[in]   ctx  A context from GetContext().
   *
   * @returns The area.  This is 0 if either polygon has fewer than 3 vertices or
   *          a coordinate that is NaN, or if GEOS can't calculate it, which can
   *          happen if a polygon's edges cross each other.
   */
double PolygonIntersectionArea(
  const std::vector<cv::Vec2d> & a,
  const std::vector<cv::Vec2d> & b,
  GEOSContextHandle_t & ctx);

void ReleaseContext(GEOSContextHandle_t & ctx);
}  // namespace swri_geometry_util

#endif  // SWRI_GEOMETRY_UTIL__INTERSECTION_HPP_
