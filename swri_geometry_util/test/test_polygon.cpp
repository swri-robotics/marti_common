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

#include <cstddef>
#include <vector>

#include "gtest/gtest.h"

#include "swri_geometry_util/polygon.hpp"

namespace sgu = swri_geometry_util;

namespace
{
/// A rectangle around a point.
sgu::Polygon Rectangle(double x, double y, double half_width, double half_height)
{
  double xs[] = {x - half_width, x - half_width, x + half_width, x + half_width};
  double ys[] = {y - half_height, y + half_height, y + half_height, y - half_height};
  return sgu::Polygon(xs, ys, 4);
}

std::vector<sgu::Vertex> Vertices(sgu::Polygon & polygon)
{
  std::vector<sgu::Vertex> vertices;
  for (int i = 0; i < polygon.GetNumVerticies(); ++i) {
    vertices.push_back({polygon.GetXVerticie(i), polygon.GetYVerticie(i)});
  }
  return vertices;
}

void ExpectSameVertices(const std::vector<sgu::Vertex> & expected, sgu::Polygon & polygon)
{
  const std::vector<sgu::Vertex> actual = Vertices(polygon);
  ASSERT_EQ(expected.size(), actual.size());
  for (size_t i = 0; i < expected.size(); ++i) {
    EXPECT_EQ(expected[i].x, actual[i].x) << i;
    EXPECT_EQ(expected[i].y, actual[i].y) << i;
  }
}
}  // namespace

// This is only a wrapper for LineSegmentIntersectsPolygon().
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
TEST(Polygon, LineOverlapsPolygon)
{
  sgu::Polygon polygon = Rectangle(1, 2, 3, 4);
  EXPECT_TRUE(polygon.LineOverlapsPolygon({1, -9}, {1, 9}));
  EXPECT_TRUE(polygon.LineOverlapsPolygon({1, 2}, {2, 3}));
  EXPECT_FALSE(polygon.LineOverlapsPolygon({5, -9}, {5, 9}));
  sgu::Polygon empty;
  EXPECT_FALSE(empty.LineOverlapsPolygon({0, 0}, {1, 1}));
}
#pragma GCC diagnostic pop

// The sanitizer build checks that these don't leak.
TEST(Polygon, CopiesAndAssignsPolygons)
{
  sgu::Polygon empty;
  sgu::Polygon small = Rectangle(1, 2, 3, 4);
  double xs[] = {0, 1, 3, 4, 2};
  double ys[] = {0, 5, 6, 2, -1};
  sgu::Polygon large(xs, ys, 5);

  const std::vector<sgu::Polygon *> polygons = {&empty, &small, &large};
  for (sgu::Polygon * from : polygons) {
    sgu::Polygon copy(*from);
    ExpectSameVertices(Vertices(*from), copy);
    // Replace a copy of each polygon, and one that wasn't copied.
    for (sgu::Polygon * to : polygons) {
      sgu::Polygon assigned(*to);
      assigned = *from;
      ExpectSameVertices(Vertices(*from), assigned);
      assigned = *to;
      ExpectSameVertices(Vertices(*to), assigned);
    }
    sgu::Polygon assigned;
    assigned = *from;
    ExpectSameVertices(Vertices(*from), assigned);
  }
}

TEST(Polygon, AssigningToItselfKeepsTheVertices)
{
  sgu::Polygon polygon = Rectangle(1, 2, 3, 4);
  const std::vector<sgu::Vertex> vertices = Vertices(polygon);
  sgu::Polygon & same = polygon;
  polygon = same;
  ExpectSameVertices(vertices, polygon);
}
