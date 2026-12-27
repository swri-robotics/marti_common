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
#include <cmath>
#include <cstddef>
#include <initializer_list>
#include <limits>
#include <string>
#include <vector>

#include <marti_nav_msgs/msg/route_position.hpp>
#include <tf2/LinearMath/Quaternion.hpp>
#include <tf2/LinearMath/Vector3.hpp>

#include "gtest/gtest.h"
#include "swri_route_util/route.hpp"
#include "swri_route_util/route_point.hpp"
#include "swri_route_util/util.hpp"

namespace sru = swri_route_util;

namespace
{
/// A route along the x axis with a point at each of @p xs, named by @p ids.
sru::Route Line(const std::vector<double> & xs, const std::vector<std::string> & ids)
{
  sru::Route route;
  for (size_t i = 0; i < xs.size(); ++i) {
    sru::RoutePoint point;
    point.setPosition(tf2::Vector3(xs[i], 0.0, 0.0));
    point.setId(ids[i]);
    route.points.push_back(point);
  }
  return route;
}

marti_nav_msgs::msg::RoutePosition Position(const std::string & id, double distance)
{
  marti_nav_msgs::msg::RoutePosition position;
  position.id = id;
  position.distance = distance;
  return position;
}

/// The x of the point interpolated at @p position, or NaN if there is none.
double InterpolatedX(
  const sru::Route & route, const marti_nav_msgs::msg::RoutePosition & position,
  bool allow_extrapolation = true)
{
  sru::RoutePoint point;
  if (!sru::interpolateRoutePosition(point, route, position, allow_extrapolation)) {
    return std::nan("");
  }
  return point.position().x();
}

/// The position @p route projects the point (@p x, @p y) onto, as "id distance".
std::string Projected(
  const sru::Route & route, double x, double y,
  bool extrapolate_before_start, bool extrapolate_past_end)
{
  marti_nav_msgs::msg::RoutePosition position;
  if (!sru::projectOntoRoute(
      position, route, tf2::Vector3(x, y, 0.0),
      extrapolate_before_start, extrapolate_past_end))
  {
    return "none";
  }
  return position.id + " " + std::to_string(position.distance);
}

/// The position the point (@p x, @p y) projects onto in @p route, within the
/// window from @p start to @p end, as "id distance".
std::string ProjectedInWindow(
  const sru::Route & route, double x, double y,
  const marti_nav_msgs::msg::RoutePosition & start,
  const marti_nav_msgs::msg::RoutePosition & end)
{
  marti_nav_msgs::msg::RoutePosition position;
  if (!sru::projectOntoRouteWindow(position, route, tf2::Vector3(x, y, 0.0), start, end)) {
    return "none";
  }
  return position.id + " " + std::to_string(position.distance);
}

/// A U-shaped route: right along y = 0, up, then back left along y = 10.
sru::Route UShape()
{
  sru::Route route;
  const std::vector<std::vector<double>> xys =
  {{0.0, 0.0}, {10.0, 0.0}, {10.0, 10.0}, {0.0, 10.0}};
  const std::vector<std::string> ids = {"a", "b", "c", "d"};
  for (size_t i = 0; i < xys.size(); ++i) {
    sru::RoutePoint point;
    point.setPosition(tf2::Vector3(xys[i][0], xys[i][1], 0.0));
    point.setId(ids[i]);
    route.points.push_back(point);
  }
  return route;
}

/// A route through @p points, each given as {x, y}.
sru::Route Through(const std::vector<std::vector<double>> & points)
{
  sru::Route route;
  for (const auto & xy : points) {
    sru::RoutePoint point;
    point.setPosition(tf2::Vector3(xy[0], xy[1], 0.0));
    route.points.push_back(point);
  }
  return route;
}

/// The directions of @p route's points: 'x', 'y', or '?' for any other.
std::string Directions(const sru::Route & route)
{
  std::string directions;
  for (const auto & point : route.points) {
    const tf2::Vector3 forward = tf2::quatRotate(point.orientation(), tf2::Vector3(1.0, 0.0, 0.0));
    directions += forward.distance(tf2::Vector3(1.0, 0.0, 0.0)) < 1e-6 ? 'x' :
      forward.distance(tf2::Vector3(0.0, 1.0, 0.0)) < 1e-6 ? 'y' : '?';
  }
  return directions;
}
/// The ids of @p route's points, in order.
std::string Ids(const sru::Route & route)
{
  std::string ids;
  for (const auto & point : route.points) {
    ids += point.id();
  }
  return ids;
}
}  // namespace

TEST(FillOrientations, RepeatedPointsTakeTheNearestDirection)
{
  // Along x to a stop at (10, 0), then along y.  The repeated points have no
  // direction of their own.
  sru::Route route = Through(
    {{0, 0}, {10, 0}, {10, 0}, {10, 0}, {10, 0}, {10, 0}, {10, 0}, {10, 10}});
  sru::fillOrientations(route);
  EXPECT_EQ("xxxxyyyy", Directions(route));

  // With an odd number of them, the middle one takes the later direction.
  route = Through({{0, 0}, {10, 0}, {10, 0}, {10, 0}, {10, 0}, {10, 0}, {10, 10}});
  sru::fillOrientations(route);
  EXPECT_EQ("xxxyyyy", Directions(route));
}

TEST(FillOrientations, RepeatedPointsAtAnEndTakeTheOnlyDirection)
{
  sru::Route route = Through({{0, 0}, {0, 0}, {0, 0}, {10, 0}});
  sru::fillOrientations(route);
  EXPECT_EQ("xxxx", Directions(route));

  route = Through({{0, 0}, {0, 10}, {0, 10}, {0, 10}, {0, 10}});
  sru::fillOrientations(route);
  EXPECT_EQ("yyyyy", Directions(route));
}

TEST(FillOrientations, FinishesALongRouteOfRepeatedPoints)
{
  // Each repeated point used to search all of them for each of its neighbors,
  // which for a route this long took hours.
  const size_t size = 50000;
  std::vector<std::vector<double>> points(size, {5.0, 5.0});
  sru::Route route = Through(points);
  sru::fillOrientations(route);
  EXPECT_EQ(std::string(size, '?'), Directions(route));

  points.push_back({15.0, 5.0});
  route = Through(points);
  sru::fillOrientations(route);
  EXPECT_EQ(std::string(size + 1, 'x'), Directions(route));
}

TEST(InterpolateRoutePosition, InterpolatesWithinASegment)
{
  const sru::Route route = Line({0.0, 10.0, 20.0}, {"a", "b", "c"});
  EXPECT_DOUBLE_EQ(4.0, InterpolatedX(route, Position("a", 4.0)));
  EXPECT_DOUBLE_EQ(14.0, InterpolatedX(route, Position("a", 14.0)));
  EXPECT_DOUBLE_EQ(6.0, InterpolatedX(route, Position("b", -4.0)));
}

TEST(InterpolateRoutePosition, FindsTheLastPoint)
{
  // There is no segment after the last point, and one used to be read from
  // past the end of the route's points.
  const sru::Route route = Line({0.0, 10.0, 20.0}, {"a", "b", "c"});
  EXPECT_DOUBLE_EQ(20.0, InterpolatedX(route, Position("c", 0.0)));
  EXPECT_DOUBLE_EQ(20.0, InterpolatedX(route, Position("b", 10.0)));
  EXPECT_DOUBLE_EQ(20.0, InterpolatedX(route, Position("c", 0.0), false));
}

TEST(InterpolateRoutePosition, ExtrapolatesOnlyWhenAllowed)
{
  const sru::Route route = Line({0.0, 10.0, 20.0}, {"a", "b", "c"});
  EXPECT_DOUBLE_EQ(25.0, InterpolatedX(route, Position("c", 5.0)));
  EXPECT_DOUBLE_EQ(-5.0, InterpolatedX(route, Position("a", -5.0)));
  EXPECT_TRUE(std::isnan(InterpolatedX(route, Position("c", 5.0), false)));
  EXPECT_TRUE(std::isnan(InterpolatedX(route, Position("a", -5.0), false)));
}

TEST(InterpolateRoutePosition, FindsTheOnlyPointOfARouteOfOne)
{
  const sru::Route route = Line({3.0}, {"a"});
  EXPECT_DOUBLE_EQ(3.0, InterpolatedX(route, Position("a", 0.0)));
  EXPECT_TRUE(std::isnan(InterpolatedX(route, Position("a", 1.0))));
  EXPECT_TRUE(std::isnan(InterpolatedX(route, Position("a", -1.0))));
}

TEST(InterpolateRoutePosition, RejectsADistanceThatIsNotFinite)
{
  // A NaN distance stays on the last point, and used to read past the end of
  // the route's points.
  const sru::Route route = Line({0.0, 10.0, 20.0}, {"a", "b", "c"});
  const double inf = std::numeric_limits<double>::infinity();
  for (const std::string id : {"a", "c"}) {
    SCOPED_TRACE(id);
    EXPECT_TRUE(std::isnan(InterpolatedX(route, Position(id, std::nan("")))));
    EXPECT_TRUE(std::isnan(InterpolatedX(route, Position(id, inf))));
    EXPECT_TRUE(std::isnan(InterpolatedX(route, Position(id, -inf))));
  }
}

TEST(InterpolateRoutePosition, StaysOnTheSegmentItFoundWhenIdsRepeat)
{
  // Normalizing "a" 15 lands 5 along the segment from the first "b".  Looking
  // "b" up again found the second "b", the last point, and extrapolated 5
  // past it.
  const sru::Route route = Line({0.0, 10.0, 20.0}, {"a", "b", "b"});
  EXPECT_DOUBLE_EQ(15.0, InterpolatedX(route, Position("a", 15.0)));
}

TEST(InterpolateRoutePosition, RejectsAnUnknownId)
{
  const sru::Route route = Line({0.0, 10.0}, {"a", "b"});
  EXPECT_TRUE(std::isnan(InterpolatedX(route, Position("z", 0.0))));
}

TEST(ProjectOntoRoute, KeepsTheDistanceOnTheLastSegment)
{
  const sru::Route route = Line({0.0, 10.0, 20.0}, {"a", "b", "c"});
  EXPECT_EQ("b 5.000000", Projected(route, 15.0, 1.0, false, false));
  EXPECT_EQ("b 5.000000", Projected(route, 15.0, 1.0, false, true));
  EXPECT_EQ("a 5.000000", Projected(route, 5.0, 1.0, false, false));
}

TEST(ProjectOntoRoute, KeepsTheDistanceOnTheOnlySegment)
{
  const sru::Route route = Line({0.0, 10.0}, {"a", "b"});
  EXPECT_EQ("a 5.000000", Projected(route, 5.0, 1.0, false, false));
  EXPECT_EQ("a 5.000000", Projected(route, 5.0, 1.0, true, false));
}

TEST(ProjectOntoRoute, ExtrapolatesPastTheEndOnlyWhenAllowed)
{
  const sru::Route route = Line({0.0, 10.0, 20.0}, {"a", "b", "c"});
  EXPECT_EQ("c 5.000000", Projected(route, 25.0, 1.0, false, true));
  EXPECT_EQ("c 0.000000", Projected(route, 25.0, 1.0, false, false));

  const sru::Route segment = Line({0.0, 10.0}, {"a", "b"});
  EXPECT_EQ("b 5.000000", Projected(segment, 15.0, 1.0, true, true));
  EXPECT_EQ("b 0.000000", Projected(segment, 15.0, 1.0, true, false));
}

TEST(ProjectOntoRoute, ExtrapolatesBeforeTheStartOnlyWhenAllowed)
{
  const sru::Route route = Line({0.0, 10.0, 20.0}, {"a", "b", "c"});
  EXPECT_EQ("a -5.000000", Projected(route, -5.0, 1.0, true, false));
  EXPECT_EQ("a 0.000000", Projected(route, -5.0, 1.0, false, false));
}

TEST(ProjectOntoRouteWindow, IgnoresTheFirstSegmentBeforeTheWindow)
{
  // The point is nearest the start of the first segment, but the window only
  // has that segment's end, so the nearest point in it is on the last one.
  const auto start = Position("a", 8.0);
  const auto end = Position("c", 9.0);
  EXPECT_EQ("c 9.000000", ProjectedInWindow(UShape(), 1.0, 4.0, start, end));
}

TEST(ProjectOntoRouteWindow, IgnoresTheLastSegmentPastTheWindow)
{
  const auto start = Position("a", 0.0);
  const auto end = Position("c", 2.0);
  EXPECT_EQ("a 1.000000", ProjectedInWindow(UShape(), 1.0, 6.0, start, end));
}

TEST(ProjectOntoRouteWindow, StopsAtTheWindowBoundaries)
{
  const sru::Route route = UShape();
  const auto a8 = Position("a", 8.0);
  const auto a0 = Position("a", 0.0);
  const auto c2 = Position("c", 2.0);
  EXPECT_EQ("a 8.000000", ProjectedInWindow(route, 1.0, -1.0, a8, Position("c", 9.0)));
  EXPECT_EQ("c 2.000000", ProjectedInWindow(route, -1.0, 11.0, a0, c2));
  EXPECT_EQ("b 5.000000", ProjectedInWindow(route, 12.0, 5.0, a0, c2));
}

TEST(ProjectOntoRouteWindow, StopsAtTheBoundariesOfAWindowInOneSegment)
{
  const sru::Route route = Line({0.0, 10.0, 20.0}, {"a", "b", "c"});
  const auto start = Position("b", 2.0);
  const auto end = Position("b", 6.0);
  EXPECT_EQ("b 2.000000", ProjectedInWindow(route, 0.0, 1.0, start, end));
  EXPECT_EQ("b 4.000000", ProjectedInWindow(route, 14.0, 1.0, start, end));
  EXPECT_EQ("b 6.000000", ProjectedInWindow(route, 20.0, 1.0, start, end));
}

TEST(ProjectOntoRouteWindow, ExtrapolatesToAWindowPastTheRoute)
{
  const sru::Route route = Line({0.0, 10.0, 20.0}, {"a", "b", "c"});
  const auto start = Position("a", -5.0);
  const auto end = Position("c", 5.0);
  EXPECT_EQ("a -3.000000", ProjectedInWindow(route, -3.0, 1.0, start, end));
  EXPECT_EQ("c 3.000000", ProjectedInWindow(route, 23.0, 1.0, start, end));
  EXPECT_EQ("c 5.000000", ProjectedInWindow(route, 30.0, 1.0, start, end));
}

TEST(ProjectOntoRouteWindow, SetsTheRouteIdForAWindowOfOnePosition)
{
  sru::Route route = Line({0.0, 10.0, 20.0}, {"a", "b", "c"});
  route.setGuid("route");
  marti_nav_msgs::msg::RoutePosition start = Position("b", 2.0);
  start.route_id = "other";

  marti_nav_msgs::msg::RoutePosition position;
  ASSERT_TRUE(sru::projectOntoRouteWindow(position, route, tf2::Vector3(), start, start));
  EXPECT_EQ("route", position.route_id);
  EXPECT_EQ("b", position.id);
  EXPECT_DOUBLE_EQ(2.0, position.distance);
}

TEST(ExtractSubroute, ReplacesExistingPoints)
{
  const sru::Route route = Line({0.0, 10.0, 20.0, 30.0}, {"a", "b", "c", "d"});
  sru::Route sub_route = Line({0.0, 1.0}, {"x", "y"});
  ASSERT_TRUE(sru::extractSubroute(sub_route, route, Position("b", 0.0), Position("c", 0.0)));
  EXPECT_EQ("bc", Ids(sub_route));

  size_t index;
  EXPECT_FALSE(sub_route.findPointId(index, "x"));
  ASSERT_TRUE(sub_route.findPointId(index, "c"));
  EXPECT_EQ(1u, index);
}

TEST(ExtractSubroute, ClearsExistingPointsForAnEmptySubroute)
{
  const sru::Route route = Line({0.0, 10.0, 20.0}, {"a", "b", "c"});
  sru::Route sub_route = Line({0.0, 1.0}, {"x", "y"});
  ASSERT_TRUE(sru::extractSubroute(sub_route, route, Position("c", 0.0), Position("a", 0.0)));
  EXPECT_EQ("", Ids(sub_route));
}

TEST(ExtractSubroute, CanReplaceTheRouteItself)
{
  sru::Route route = Line({0.0, 10.0, 20.0, 30.0}, {"a", "b", "c", "d"});
  ASSERT_TRUE(sru::extractSubroute(route, route, Position("b", 0.0), Position("c", 5.0)));
  EXPECT_EQ("bcd", Ids(route));
}
