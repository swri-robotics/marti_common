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
#include <cstring>
#include <new>
#include <ostream>
#include <string>

#include <marti_nav_msgs/msg/route.hpp>
#include <tf2/LinearMath/Quaternion.hpp>
#include <tf2/LinearMath/Vector3.hpp>

#include "gtest/gtest.h"
#include "swri_route_util/route.hpp"
#include "swri_route_util/route_point.hpp"

// Print tf2 vectors and quaternions in failed checks, instead of their bytes.
namespace tf2
{
void PrintTo(const Vector3 & v, std::ostream * os)
{
  *os << "(" << v.x() << ", " << v.y() << ", " << v.z() << ")";
}

void PrintTo(const Quaternion & q, std::ostream * os)
{
  *os << "(" << q.x() << ", " << q.y() << ", " << q.z() << ", " << q.w() << ")";
}
}  // namespace tf2

namespace sru = swri_route_util;

namespace
{
/// A default route point, built on top of garbage so that any member the
/// constructor leaves alone shows up.
sru::RoutePoint DefaultPoint()
{
  alignas(sru::RoutePoint) unsigned char buffer[sizeof(sru::RoutePoint)];
  std::memset(buffer, 0xff, sizeof(buffer));
  sru::RoutePoint * point = new (buffer) sru::RoutePoint();
  sru::RoutePoint copy = *point;
  point->~RoutePoint();
  return copy;
}
}  // namespace

TEST(RoutePoint, DefaultsToTheOriginWithNoStop)
{
  const sru::RoutePoint point = DefaultPoint();
  EXPECT_EQ(tf2::Vector3(0.0, 0.0, 0.0), point.position());
  EXPECT_EQ(tf2::Quaternion::getIdentity(), point.orientation());
  EXPECT_FALSE(point.stopPoint());
  EXPECT_EQ(0.0, point.stopPointDelay());
}

TEST(Route, PublishesNoDelayForADefaultPoint)
{
  sru::Route route;
  route.points.push_back(DefaultPoint());
  marti_nav_msgs::msg::Route msg;
  route.toMsg(msg);
  ASSERT_EQ(1u, msg.route_points.size());

  std::string delay = "missing";
  for (const auto & property : msg.route_points[0].properties) {
    if (property.key == "stop_point_delay") {
      delay = property.value;
    }
  }
  EXPECT_EQ("0.000000", delay);
}
