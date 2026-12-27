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

#include "swri_geometry_util/intersection.hpp"

#include <stdarg.h> /* for va_list */
#include <stdio.h>  /* for printf */

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <exception>
#include <limits>
#include <vector>

#include <opencv2/core.hpp>

#include "swri_geometry_util/geometry_util.hpp"
#include "util.hpp"

#define HAVE_INT64_T_64  // Prevents conflict with OpenCV typedef of int64
#include <geos_c.h>  // NOLINT(build/include_order)
#undef HAVE_INT64_T_64

namespace swri_geometry_util
{
// The distance between points that count as touching, to allow for the rounding
// of the coordinates.
static constexpr double kTolerance = std::numeric_limits<float>::epsilon();

static void geos_msg_handler(const char * fmt, ...)
{
  va_list ap;
  va_start(ap, fmt);
  vprintf(fmt, ap);
  va_end(ap);
}

GEOSContextHandle_t GetContext()
{
  GEOSContextHandle_t ctx = GEOS_init_r();
  GEOSContext_setNoticeHandler_r(ctx, geos_msg_handler);
  GEOSContext_setErrorHandler_r(ctx, geos_msg_handler);
  return ctx;
}

bool LineIntersection(
  const cv::Vec2d & p1,
  const cv::Vec2d & p2,
  const cv::Vec2d & p3,
  const cv::Vec2d & p4,
  cv::Vec2d & c)
{
  double d = (p1[0] - p2[0]) * (p3[1] - p4[1]) - (p1[1] - p2[1]) * (p3[0] - p4[0]);
  if (d == 0) {
    return false;
  }

  double n_a = (p1[0] * p2[1] - p1[1] * p2[0]) * (p3[0] - p4[0]) - (p1[0] - p2[0]) *
    (p3[0] * p4[1] - p3[1] * p4[0]);
  double n_b = (p1[0] * p2[1] - p1[1] * p2[0]) * (p3[1] - p4[1]) - (p1[1] - p2[1]) *
    (p3[0] * p4[1] - p3[1] * p4[0]);

  c[0] = n_a / d;
  c[1] = n_b / d;

  return true;
}

bool LineSegmentIntersection(
  const cv::Vec2d & p1,
  const cv::Vec2d & p2,
  const cv::Vec2d & p3,
  const cv::Vec2d & p4,
  cv::Vec2d & c)
{
  // See: "Intersection of two lines in three-space"
  //      by Ronald Goldman from Graphics Gems

  const cv::Point2d r(p2 - p1);
  const cv::Point2d s(p4 - p3);
  const cv::Point2d qp(p3 - p1);

  // The cross product is the length of the longer segment times the distance that
  // the shorter one moves away from it.  The segments are parallel if that
  // distance is within the tolerance, which it also is if either is a point.
  const double rs = r.cross(s);
  if (std::fabs(rs) > kTolerance * std::max(cv::norm(r), cv::norm(s))) {
    const double t = qp.cross(s) / rs;
    const double u = qp.cross(r) / rs;

    // The lines intersect, but it may be outside of the line segments.
    if (u >= 0 && t >= 0 && u <= 1.0 && t <= 1.0) {
      c = p1 + cv::Vec2d(r.x * t, r.y * t);
      return true;
    }
    return false;
  }

  // Parallel line segments intersect if an end of one is on the other.  Find
  // the closest one to p1.
  bool intersects = false;
  cv::Vec2d closest;
  const auto check_end = [&](const cv::Vec2d & end, const cv::Vec2d & a, const cv::Vec2d & b) {
      if (PointOnLineSegment(end, a, b) &&
        (!intersects || cv::norm(end - p1) < cv::norm(closest - p1)))
      {
        closest = end;
        intersects = true;
      }
    };
  check_end(p1, p3, p4);
  check_end(p2, p3, p4);
  check_end(p3, p1, p2);
  check_end(p4, p1, p2);

  if (intersects) {
    c = closest;
  }
  return intersects;
}

bool PointOnLineSegment(
  const cv::Vec2d & p1,
  const cv::Vec2d & p2,
  const cv::Vec2d & p3)
{
  return DistanceFromLineSegment(p2, p3, p1) <= kTolerance;
}

bool LineSegmentIntersectsPolygon(
  const std::vector<cv::Vec2d> & polygon,
  const cv::Vec2d & start,
  const cv::Vec2d & end)
{
  if (PointInPolygon(polygon, start) || PointInPolygon(polygon, end)) {
    return true;
  }

  for (size_t i = 0; i < polygon.size(); i++) {
    const cv::Vec2d & next = polygon[(i + 1) % polygon.size()];
    cv::Vec2d intersection;
    if (LineSegmentIntersection(polygon[i], next, start, end, intersection)) {
      return true;
    }
  }

  return false;
}

/// Checks that GEOS can make a polygon from vertices.  It can't if the first one
/// has a NaN, because the ring isn't closed then, and it ignores the others.
static bool IsPolygon(const std::vector<cv::Vec2d> & vertices)
{
  return vertices.size() >= 3 &&
         std::none_of(
    vertices.begin(), vertices.end(), [](const cv::Vec2d & vertex) {
      return std::isnan(vertex[0]) || std::isnan(vertex[1]);
    });
}

bool PolygonsIntersect(
  const std::vector<cv::Vec2d> & a,
  const std::vector<cv::Vec2d> & b)
{
  if (!IsPolygon(a) || !IsPolygon(b)) {
    return 0;
  }
  initGEOS(geos_msg_handler, geos_msg_handler);

  // Create GEOS polygon from vertices in vector a.
  GEOSGeometry * a_polygon = VectorToPolygon(a);
  GEOSNormalize(a_polygon);
  GEOSGeometry * b_polygon = VectorToPolygon(b);
  GEOSNormalize(b_polygon);

  bool intersects = (GEOSIntersects(a_polygon, b_polygon) == 1);

  // Free polygon objects.
  GEOSGeom_destroy(a_polygon);
  GEOSGeom_destroy(b_polygon);

  finishGEOS();
  return intersects;
}

bool PolygonsIntersect(
  const std::vector<cv::Vec2d> & a,
  const std::vector<cv::Vec2d> & b,
  GEOSContextHandle_t & ctx)
{
  if (!IsPolygon(a) || !IsPolygon(b)) {
    return 0;
  }

  // Create GEOS polygon from vertices in vector a.
  GEOSGeometry * a_polygon = VectorToPolygon(a, ctx);
  GEOSNormalize_r(ctx, a_polygon);
  GEOSGeometry * b_polygon = VectorToPolygon(b, ctx);
  GEOSNormalize_r(ctx, b_polygon);

  bool intersects = (GEOSIntersects_r(ctx, a_polygon, b_polygon) == 1);

  // Free polygon objects.
  GEOSGeom_destroy_r(ctx, a_polygon);
  GEOSGeom_destroy_r(ctx, b_polygon);

  return intersects;
}

double PolygonIntersectionArea(
  const std::vector<cv::Vec2d> & a,
  const std::vector<cv::Vec2d> & b)
{
  if (!IsPolygon(a) || !IsPolygon(b)) {
    return 0;
  }

  initGEOS(geos_msg_handler, geos_msg_handler);
  double area = 0;
  GEOSGeometry * a_polygon = VectorToPolygon(a);
  GEOSNormalize(a_polygon);
  GEOSGeometry * b_polygon = VectorToPolygon(b);
  GEOSNormalize(b_polygon);
  GEOSGeometry * intersection = 0;

  try {
    intersection = GEOSIntersection(a_polygon, b_polygon);

    if (intersection != 0) {
      // Returns 1 on success, 0 on exception
      if (GEOSArea(intersection, &area) == 0) {
        area = 0;
      }
    }
  } catch (const std::exception & e) {
    // GEOS throws a geos::util::TopologyException (derived from
    // std::exception) when the input polygons are self-intersecting or
    // otherwise invalid. Treat these as having no overlapping area rather
    // than letting the exception propagate.
    area = 0;
  }

  // Free polygon objects
  GEOSGeom_destroy(a_polygon);
  GEOSGeom_destroy(b_polygon);
  GEOSGeom_destroy(intersection);

  finishGEOS();
  return area;
}

double PolygonIntersectionArea(
  const std::vector<cv::Vec2d> & a,
  const std::vector<cv::Vec2d> & b,
  GEOSContextHandle_t & ctx)
{
  if (!IsPolygon(a) || !IsPolygon(b)) {
    return 0;
  }

  double area = 0;
  GEOSGeometry * a_polygon = VectorToPolygon(a, ctx);
  GEOSNormalize_r(ctx, a_polygon);
  GEOSGeometry * b_polygon = VectorToPolygon(b, ctx);
  GEOSNormalize_r(ctx, b_polygon);
  GEOSGeometry * intersection = 0;

  try {
    intersection = GEOSIntersection_r(ctx, a_polygon, b_polygon);

    if (intersection != 0) {
      // Returns 1 on success, 0 on exception
      if (GEOSArea_r(ctx, intersection, &area) == 0) {
        area = 0;
      }
    }
  } catch (const std::exception & e) {
    // GEOS throws a geos::util::TopologyException (derived from
    // std::exception) when the input polygons are self-intersecting or
    // otherwise invalid. Treat these as having no overlapping area rather
    // than letting the exception propagate.
    area = 0;
  }

  // Free polygon objects
  GEOSGeom_destroy_r(ctx, a_polygon);
  GEOSGeom_destroy_r(ctx, b_polygon);
  GEOSGeom_destroy_r(ctx, intersection);

  return area;
}

void ReleaseContext(GEOSContextHandle_t & ctx)
{
  GEOS_finish_r(ctx);
}

GEOSGeometry * VectorToPolygon(const std::vector<cv::Vec2d> & v)
{
  // Create GEOS polygon from vector of verticies. Allocate one extra
  // element so first and last coordinate are the same, closing the polygon. Assumes
  // calling function has already created context.
  GEOSCoordSequence * coords = GEOSCoordSeq_create(v.size() + 1, 2);

  for (size_t i = 0; i < v.size(); i++) {
    GEOSCoordSeq_setX(coords, i, v.at(i)[0]);
    GEOSCoordSeq_setY(coords, i, v.at(i)[1]);
  }

  // Make the first and last coordinate the same to define a closed polygon
  GEOSCoordSeq_setX(coords, v.size(), v.front()[0]);
  GEOSCoordSeq_setY(coords, v.size(), v.front()[1]);


  GEOSGeometry * ring = GEOSGeom_createLinearRing(coords);
  GEOSGeometry * polygon = GEOSGeom_createPolygon(ring, 0, 0);
  GEOSNormalize(polygon);

  return polygon;
}

GEOSGeometry * VectorToPolygon(
  const std::vector<cv::Vec2d> & v,
  GEOSContextHandle_t & ctx)
{
  // Create GEOS polygon from vector of verticies. Allocate one extra
  // element so first and last coordinate are the same, closing the polygon. Assumes
  // calling function has already created context.
  GEOSCoordSequence * coords = GEOSCoordSeq_create_r(ctx, v.size() + 1, 2);

  for (size_t i = 0; i < v.size(); i++) {
    GEOSCoordSeq_setX_r(ctx, coords, i, v.at(i)[0]);
    GEOSCoordSeq_setY_r(ctx, coords, i, v.at(i)[1]);
  }

  // Make the first and last coordinate the same to define a closed polygon
  GEOSCoordSeq_setX_r(ctx, coords, v.size(), v.front()[0]);
  GEOSCoordSeq_setY_r(ctx, coords, v.size(), v.front()[1]);


  GEOSGeometry * ring = GEOSGeom_createLinearRing_r(ctx, coords);
  GEOSGeometry * polygon = GEOSGeom_createPolygon_r(ctx, ring, 0, 0);
  GEOSNormalize_r(ctx, polygon);

  return polygon;
}
}  // namespace swri_geometry_util
