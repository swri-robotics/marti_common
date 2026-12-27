// *****************************************************************************
//
// Copyright (c) 2017-2026, Southwest Research Institute® (SwRI®)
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
#include <limits>
#include <string>
#include <vector>

#include "gtest/gtest.h"

#include <opencv2/core.hpp>

#include "swri_geometry_util/intersection.hpp"

TEST(IntersectionTests, Intersects_0)
{
  auto ctx = swri_geometry_util::GetContext();
  std::vector<cv::Vec2d> b1 = {
    cv::Vec2d(-2, -2),
    cv::Vec2d(2, -2),
    cv::Vec2d(2, 2),
    cv::Vec2d(-2, 2)};

  std::vector<cv::Vec2d> b2 = {
    cv::Vec2d(-1, -1),
    cv::Vec2d(1, -1),
    cv::Vec2d(1, 1),
    cv::Vec2d(-1, 1)};

  EXPECT_TRUE(swri_geometry_util::PolygonsIntersect(b1, b2, ctx));
  EXPECT_TRUE(swri_geometry_util::PolygonsIntersect(b2, b1, ctx));

  swri_geometry_util::ReleaseContext(ctx);
}

TEST(IntersectionTests, Intersects_1)
{
  auto ctx = swri_geometry_util::GetContext();
  std::vector<cv::Vec2d> b1 = {
    cv::Vec2d(-2, -2),
    cv::Vec2d(2, -2),
    cv::Vec2d(2, 2),
    cv::Vec2d(-2, 2)};

  std::vector<cv::Vec2d> b2 = {
    cv::Vec2d(-4, -4),
    cv::Vec2d(-4, -1.5),
    cv::Vec2d(-1.5, -1.5),
    cv::Vec2d(-1.5, -4)};

  EXPECT_TRUE(swri_geometry_util::PolygonsIntersect(b1, b2, ctx));
  EXPECT_TRUE(swri_geometry_util::PolygonsIntersect(b2, b1, ctx));

  swri_geometry_util::ReleaseContext(ctx);
}

TEST(IntersectionTests, Intersects_2)
{
  auto ctx = swri_geometry_util::GetContext();
  std::vector<cv::Vec2d> b1 = {
    cv::Vec2d(-2, -2),
    cv::Vec2d(2, -2),
    cv::Vec2d(2, 2),
    cv::Vec2d(-2, 2)};

  std::vector<cv::Vec2d> b2 = {
    cv::Vec2d(1.5, 1.5),
    cv::Vec2d(1.5, 7.5),
    cv::Vec2d(7.5, 7.5),
    cv::Vec2d(7.5, 1.5)};

  EXPECT_TRUE(swri_geometry_util::PolygonsIntersect(b1, b2));
  EXPECT_TRUE(swri_geometry_util::PolygonsIntersect(b2, b1));

  swri_geometry_util::ReleaseContext(ctx);
}

TEST(IntersectionTests, Intersects_3)
{
  auto ctx = swri_geometry_util::GetContext();

  std::vector<cv::Vec2d> b1 = {
    cv::Vec2d(-2, -2),
    cv::Vec2d(2, -2),
    cv::Vec2d(2, 2),
    cv::Vec2d(-2, 2)};

  std::vector<cv::Vec2d> b2 = {
    cv::Vec2d(4, 4),
    cv::Vec2d(4, 10),
    cv::Vec2d(10, 10),
    cv::Vec2d(10, 4)};

  EXPECT_FALSE(swri_geometry_util::PolygonsIntersect(b1, b2));
  EXPECT_FALSE(swri_geometry_util::PolygonsIntersect(b2, b1));

  swri_geometry_util::ReleaseContext(ctx);
}

TEST(IntersectionTests, Intersects_4)
{
  auto ctx = swri_geometry_util::GetContext();

  std::vector<cv::Vec2d> b1 = {
    cv::Vec2d(-1, -1),
    cv::Vec2d(-1, 1),
    cv::Vec2d(1, 1),
    cv::Vec2d(1, -1)};

  std::vector<cv::Vec2d> b2 = {
    cv::Vec2d(-4, -4),
    cv::Vec2d(-4, -1.5),
    cv::Vec2d(-1.5, -1.5),
    cv::Vec2d(-1.5, -4)};

  EXPECT_FALSE(swri_geometry_util::PolygonsIntersect(b1, b2));
  EXPECT_FALSE(swri_geometry_util::PolygonsIntersect(b2, b1));

  swri_geometry_util::ReleaseContext(ctx);
}

TEST(IntersectionTests, Intersects_5)
{
  auto ctx = swri_geometry_util::GetContext();
  std::vector<cv::Vec2d> b1 = {
    cv::Vec2d(-1, -1),
    cv::Vec2d(-1, 1),
    cv::Vec2d(1, 1),
    cv::Vec2d(1, -1)};

  std::vector<cv::Vec2d> b2 = {
    cv::Vec2d(1.5, 1.5),
    cv::Vec2d(1.5, 7.5),
    cv::Vec2d(7.5, 7.5),
    cv::Vec2d(7.5, 1.5)};

  EXPECT_FALSE(swri_geometry_util::PolygonsIntersect(b1, b2));
  EXPECT_FALSE(swri_geometry_util::PolygonsIntersect(b2, b1));
  swri_geometry_util::ReleaseContext(ctx);
}

TEST(IntersectionTests, Intersects_6)
{
  auto ctx = swri_geometry_util::GetContext();
  std::vector<cv::Vec2d> b1 = {
    cv::Vec2d(-1, -1),
    cv::Vec2d(-1, 1),
    cv::Vec2d(1, 1),
    cv::Vec2d(1, -1)};

  std::vector<cv::Vec2d> b2 = {
    cv::Vec2d(4, 4),
    cv::Vec2d(4, 10),
    cv::Vec2d(10, 10),
    cv::Vec2d(10, 4)};

  EXPECT_FALSE(swri_geometry_util::PolygonsIntersect(b1, b2));
  EXPECT_FALSE(swri_geometry_util::PolygonsIntersect(b2, b1));
  swri_geometry_util::ReleaseContext(ctx);
}

TEST(IntersectionTests, Intersects_7)
{
  auto ctx = swri_geometry_util::GetContext();
  std::vector<cv::Vec2d> b1 = {
    cv::Vec2d(-4, -4),
    cv::Vec2d(-4, -1.5),
    cv::Vec2d(-1.5, -1.5),
    cv::Vec2d(-1.5, -4)};

  std::vector<cv::Vec2d> b2 = {
    cv::Vec2d(1.5, 1.5),
    cv::Vec2d(1.5, 7.5),
    cv::Vec2d(7.5, 7.5),
    cv::Vec2d(7.5, 1.5)};

  EXPECT_FALSE(swri_geometry_util::PolygonsIntersect(b1, b2));
  EXPECT_FALSE(swri_geometry_util::PolygonsIntersect(b2, b1));
  swri_geometry_util::ReleaseContext(ctx);
}

TEST(IntersectionTests, Intersects_8)
{
  auto ctx = swri_geometry_util::GetContext();
  std::vector<cv::Vec2d> b1 = {
    cv::Vec2d(-4, -4),
    cv::Vec2d(-4, -1.5),
    cv::Vec2d(-1.5, -1.5),
    cv::Vec2d(-1.5, -4)};

  std::vector<cv::Vec2d> b2 = {
    cv::Vec2d(4, 4),
    cv::Vec2d(4, 10),
    cv::Vec2d(10, 10),
    cv::Vec2d(10, 4)};

  EXPECT_FALSE(swri_geometry_util::PolygonsIntersect(b1, b2));
  EXPECT_FALSE(swri_geometry_util::PolygonsIntersect(b2, b1));
  swri_geometry_util::ReleaseContext(ctx);
}

TEST(IntersectionTests, Intersects_9)
{
  auto ctx = swri_geometry_util::GetContext();
  std::vector<cv::Vec2d> b1 = {
    cv::Vec2d(1.5, 1.5),
    cv::Vec2d(1.5, 7.5),
    cv::Vec2d(7.5, 7.5),
    cv::Vec2d(7.5, 1.5)};

  std::vector<cv::Vec2d> b2 = {
    cv::Vec2d(4, 4),
    cv::Vec2d(4, 10),
    cv::Vec2d(10, 10),
    cv::Vec2d(10, 4)};

  EXPECT_TRUE(swri_geometry_util::PolygonsIntersect(b1, b2));
  EXPECT_TRUE(swri_geometry_util::PolygonsIntersect(b2, b1));
  swri_geometry_util::ReleaseContext(ctx);
}

TEST(IntersectionTests, GetOverlappingArea_0)
{
  auto ctx = swri_geometry_util::GetContext();
  std::vector<cv::Vec2d> b1 = {
    cv::Vec2d(-5, -5),
    cv::Vec2d(-5, 5),
    cv::Vec2d(5, 5),
    cv::Vec2d(5, -5)};

  std::vector<cv::Vec2d> b2 = {
    cv::Vec2d(-5, -5),
    cv::Vec2d(-5, 5),
    cv::Vec2d(5, 5),
    cv::Vec2d(5, -5)};

  EXPECT_FLOAT_EQ(100, swri_geometry_util::PolygonIntersectionArea(b1, b2));
  swri_geometry_util::ReleaseContext(ctx);
}

TEST(IntersectionTests, GetOverlappingArea_1)
{
  auto ctx = swri_geometry_util::GetContext();
  std::vector<cv::Vec2d> b1 = {
    cv::Vec2d(-5, -5),
    cv::Vec2d(-5, 5),
    cv::Vec2d(5, 5),
    cv::Vec2d(5, -5)};

  std::vector<cv::Vec2d> b2 = {
    cv::Vec2d(0, 0),
    cv::Vec2d(0, 5),
    cv::Vec2d(5, 5),
    cv::Vec2d(5, 0)};

  EXPECT_FLOAT_EQ(25, swri_geometry_util::PolygonIntersectionArea(b1, b2));
  swri_geometry_util::ReleaseContext(ctx);
}

TEST(IntersectionTests, GetOverlappingArea_2)
{
  auto ctx = swri_geometry_util::GetContext();
  std::vector<cv::Vec2d> b1 = {
    cv::Vec2d(-5, -5),
    cv::Vec2d(-5, 5),
    cv::Vec2d(5, 5),
    cv::Vec2d(5, -5)};

  std::vector<cv::Vec2d> b2 = {
    cv::Vec2d(0, 0),
    cv::Vec2d(0, -5),
    cv::Vec2d(-5, -5),
    cv::Vec2d(-5, 0)};

  EXPECT_FLOAT_EQ(25, swri_geometry_util::PolygonIntersectionArea(b1, b2));
  swri_geometry_util::ReleaseContext(ctx);
}

TEST(IntersectionTests, GetOverlappingArea_3)
{
  auto ctx = swri_geometry_util::GetContext();
  std::vector<cv::Vec2d> b1 = {
    cv::Vec2d(-5, -5),
    cv::Vec2d(-5, 5),
    cv::Vec2d(5, 5),
    cv::Vec2d(5, -5)};

  std::vector<cv::Vec2d> b2 = {
    cv::Vec2d(0, 0),
    cv::Vec2d(0, 5),
    cv::Vec2d(-5, 5),
    cv::Vec2d(-5, 0)};

  EXPECT_FLOAT_EQ(25, swri_geometry_util::PolygonIntersectionArea(b1, b2));
  swri_geometry_util::ReleaseContext(ctx);
}

TEST(IntersectionTests, GetOverlappingArea_4)
{
  auto ctx = swri_geometry_util::GetContext();
  std::vector<cv::Vec2d> b1 = {
    cv::Vec2d(-5, -5),
    cv::Vec2d(-5, 5),
    cv::Vec2d(5, 5),
    cv::Vec2d(5, -5)};

  std::vector<cv::Vec2d> b2 = {
    cv::Vec2d(0, 0),
    cv::Vec2d(0, -5),
    cv::Vec2d(5, -5),
    cv::Vec2d(5, 0)};

  EXPECT_FLOAT_EQ(25, swri_geometry_util::PolygonIntersectionArea(b1, b2));
  swri_geometry_util::ReleaseContext(ctx);
}

TEST(IntersectionTests, GetOverlappingArea_5)
{
  auto ctx = swri_geometry_util::GetContext();
  std::vector<cv::Vec2d> b1 = {
    cv::Vec2d(-5, -5),
    cv::Vec2d(-5, 5),
    cv::Vec2d(5, 5),
    cv::Vec2d(5, -5)};

  std::vector<cv::Vec2d> b2 = {
    cv::Vec2d(-1, 1),
    cv::Vec2d(-1, -1),
    cv::Vec2d(1, -1),
    cv::Vec2d(1, 1)};

  EXPECT_FLOAT_EQ(4, swri_geometry_util::PolygonIntersectionArea(b1, b2));
  swri_geometry_util::ReleaseContext(ctx);
}

TEST(IntersectionTests, GetOverlappingArea_6)
{
  auto ctx = swri_geometry_util::GetContext();
  std::vector<cv::Vec2d> b1 = {
    cv::Vec2d(-5, -5),
    cv::Vec2d(-5, 5),
    cv::Vec2d(5, 5),
    cv::Vec2d(5, -5)};

  std::vector<cv::Vec2d> b2 = {
    cv::Vec2d(-10, -10),
    cv::Vec2d(-10, 10),
    cv::Vec2d(10, 10),
    cv::Vec2d(10, -10)};

  EXPECT_FLOAT_EQ(100, swri_geometry_util::PolygonIntersectionArea(b1, b2));
  swri_geometry_util::ReleaseContext(ctx);
}

TEST(IntersectionTests, GetOverlappingArea_7)
{
  auto ctx = swri_geometry_util::GetContext();
  std::vector<cv::Vec2d> b1 = {
    cv::Vec2d(-5, -5),
    cv::Vec2d(-5, 5),
    cv::Vec2d(5, 5),
    cv::Vec2d(5, -5)};

  std::vector<cv::Vec2d> b2 = {
    cv::Vec2d(5, 5),
    cv::Vec2d(15, 5),
    cv::Vec2d(15, 15),
    cv::Vec2d(5, 15)};

  EXPECT_FLOAT_EQ(0, swri_geometry_util::PolygonIntersectionArea(b1, b2));
  swri_geometry_util::ReleaseContext(ctx);
}

TEST(IntersectionTests, GetOverlappingArea_SelfIntersecting)
{
  // A "bowtie" polygon whose edges cross itself. GEOS throws a
  // geos::util::TopologyException while computing the intersection of an
  // invalid polygon; PolygonIntersectionArea must handle it and return 0
  // rather than letting the exception propagate.
  std::vector<cv::Vec2d> bowtie = {
    cv::Vec2d(0, 0),
    cv::Vec2d(2, 2),
    cv::Vec2d(2, 0),
    cv::Vec2d(0, 2)};

  std::vector<cv::Vec2d> square = {
    cv::Vec2d(-5, -5),
    cv::Vec2d(-5, 5),
    cv::Vec2d(5, 5),
    cv::Vec2d(5, -5)};

  EXPECT_NO_THROW(
  {
    swri_geometry_util::PolygonIntersectionArea(bowtie, square);
  });
  EXPECT_NO_THROW(
  {
    swri_geometry_util::PolygonIntersectionArea(square, bowtie);
  });
  EXPECT_NO_THROW(
  {
    swri_geometry_util::PolygonIntersectionArea(bowtie, bowtie);
  });
}

TEST(IntersectionTests, GetOverlappingArea_SelfIntersecting_Reentrant)
{
  auto ctx = swri_geometry_util::GetContext();

  std::vector<cv::Vec2d> bowtie = {
    cv::Vec2d(0, 0),
    cv::Vec2d(2, 2),
    cv::Vec2d(2, 0),
    cv::Vec2d(0, 2)};

  std::vector<cv::Vec2d> square = {
    cv::Vec2d(-5, -5),
    cv::Vec2d(-5, 5),
    cv::Vec2d(5, 5),
    cv::Vec2d(5, -5)};

  EXPECT_NO_THROW(
  {
    swri_geometry_util::PolygonIntersectionArea(bowtie, square, ctx);
  });
  EXPECT_NO_THROW(
  {
    swri_geometry_util::PolygonIntersectionArea(square, bowtie, ctx);
  });
  EXPECT_NO_THROW(
  {
    swri_geometry_util::PolygonIntersectionArea(bowtie, bowtie, ctx);
  });

  swri_geometry_util::ReleaseContext(ctx);
}

TEST(IntersectionTests, PolygonsWithNan)
{
  // GEOS can't make a polygon if the first vertex has a NaN, and ignores the
  // other vertices that have one.
  const std::vector<cv::Vec2d> square = {
    cv::Vec2d(0, 0),
    cv::Vec2d(10, 0),
    cv::Vec2d(10, 10),
    cv::Vec2d(0, 10)};

  auto ctx = swri_geometry_util::GetContext();
  for (size_t i = 0; i < square.size(); ++i) {
    for (int axis = 0; axis < 2; ++axis) {
      SCOPED_TRACE(testing::Message() << "vertex " << i << ", axis " << axis);
      std::vector<cv::Vec2d> invalid = square;
      invalid[i][axis] = std::numeric_limits<double>::quiet_NaN();

      EXPECT_FALSE(swri_geometry_util::PolygonsIntersect(invalid, square));
      EXPECT_FALSE(swri_geometry_util::PolygonsIntersect(square, invalid));
      EXPECT_FALSE(swri_geometry_util::PolygonsIntersect(invalid, square, ctx));
      EXPECT_FALSE(swri_geometry_util::PolygonsIntersect(square, invalid, ctx));

      EXPECT_EQ(0, swri_geometry_util::PolygonIntersectionArea(invalid, square));
      EXPECT_EQ(0, swri_geometry_util::PolygonIntersectionArea(square, invalid));
      EXPECT_EQ(0, swri_geometry_util::PolygonIntersectionArea(invalid, square, ctx));
      EXPECT_EQ(0, swri_geometry_util::PolygonIntersectionArea(square, invalid, ctx));
    }
  }

  // The context still works afterward.
  EXPECT_TRUE(swri_geometry_util::PolygonsIntersect(square, square, ctx));
  EXPECT_FLOAT_EQ(100, swri_geometry_util::PolygonIntersectionArea(square, square, ctx));
  swri_geometry_util::ReleaseContext(ctx);
}

TEST(IntersectionTests, PolygonsWithInfinity)
{
  const std::vector<cv::Vec2d> square = {
    cv::Vec2d(0, 0),
    cv::Vec2d(10, 0),
    cv::Vec2d(10, 10),
    cv::Vec2d(0, 10)};

  // Everything to the right of x.
  const auto half_plane = [](double x) {
      const double infinity = std::numeric_limits<double>::infinity();
      return std::vector<cv::Vec2d> {
      cv::Vec2d(x, -infinity),
      cv::Vec2d(infinity, -infinity),
      cv::Vec2d(infinity, infinity),
      cv::Vec2d(x, infinity)};
    };
  EXPECT_TRUE(swri_geometry_util::PolygonsIntersect(half_plane(5), square));
  EXPECT_FALSE(swri_geometry_util::PolygonsIntersect(half_plane(20), square));

  auto ctx = swri_geometry_util::GetContext();
  EXPECT_TRUE(swri_geometry_util::PolygonsIntersect(square, half_plane(5), ctx));
  EXPECT_FALSE(swri_geometry_util::PolygonsIntersect(square, half_plane(20), ctx));
  swri_geometry_util::ReleaseContext(ctx);
}

TEST(IntersectionTests, PolygonsWithTooFewVertices)
{
  const std::vector<cv::Vec2d> square = {
    cv::Vec2d(0, 0),
    cv::Vec2d(10, 0),
    cv::Vec2d(10, 10),
    cv::Vec2d(0, 10)};

  auto ctx = swri_geometry_util::GetContext();
  for (size_t count = 0; count < 3; ++count) {
    SCOPED_TRACE(testing::Message() << count << " vertices");
    const std::vector<cv::Vec2d> partial(square.begin(), square.begin() + count);
    EXPECT_FALSE(swri_geometry_util::PolygonsIntersect(partial, square));
    EXPECT_FALSE(swri_geometry_util::PolygonsIntersect(square, partial, ctx));
    EXPECT_EQ(0, swri_geometry_util::PolygonIntersectionArea(square, partial));
    EXPECT_EQ(0, swri_geometry_util::PolygonIntersectionArea(partial, square, ctx));
  }
  swri_geometry_util::ReleaseContext(ctx);
}

TEST(IntersectionTests, Intersects)
{
  cv::Vec2d c;
  ASSERT_TRUE(
    swri_geometry_util::LineIntersection(
      cv::Vec2d(0, 5),
      cv::Vec2d(10, 5),
      cv::Vec2d(5, 0),
      cv::Vec2d(5, 10),
      c));

  EXPECT_FLOAT_EQ(5.0, c[0]);
  EXPECT_FLOAT_EQ(5.0, c[1]);

  ASSERT_TRUE(
    swri_geometry_util::LineIntersection(
      cv::Vec2d(0, 6),
      cv::Vec2d(10, 6),
      cv::Vec2d(5, 0),
      cv::Vec2d(5, 10),
      c));

  EXPECT_FLOAT_EQ(5.0, c[0]);
  EXPECT_FLOAT_EQ(6.0, c[1]);

  ASSERT_TRUE(
    swri_geometry_util::LineIntersection(
      cv::Vec2d(10, 6),
      cv::Vec2d(0, 6),
      cv::Vec2d(5, 10),
      cv::Vec2d(5, 0),
      c));

  EXPECT_FLOAT_EQ(5.0, c[0]);
  EXPECT_FLOAT_EQ(6.0, c[1]);

  ASSERT_TRUE(
    swri_geometry_util::LineIntersection(
      cv::Vec2d(5, 10),
      cv::Vec2d(5, 0),
      cv::Vec2d(10, 6),
      cv::Vec2d(0, 6),
      c));

  EXPECT_FLOAT_EQ(5.0, c[0]);
  EXPECT_FLOAT_EQ(6.0, c[1]);

  ASSERT_TRUE(
    swri_geometry_util::LineIntersection(
      cv::Vec2d(10, 10),
      cv::Vec2d(0, 0),
      cv::Vec2d(0, 10),
      cv::Vec2d(10, 0),
      c));

  EXPECT_FLOAT_EQ(5.0, c[0]);
  EXPECT_FLOAT_EQ(5.0, c[1]);

  ASSERT_TRUE(
    swri_geometry_util::LineIntersection(
      cv::Vec2d(-10, -10),
      cv::Vec2d(0, 0),
      cv::Vec2d(0, -10),
      cv::Vec2d(-10, 0),
      c));

  EXPECT_FLOAT_EQ(-5.0, c[0]);
  EXPECT_FLOAT_EQ(-5.0, c[1]);

  ASSERT_TRUE(
    swri_geometry_util::LineIntersection(
      cv::Vec2d(0, 5),
      cv::Vec2d(-10, 5),
      cv::Vec2d(5, 0),
      cv::Vec2d(5, -10),
      c));

  EXPECT_FLOAT_EQ(5.0, c[0]);
  EXPECT_FLOAT_EQ(5.0, c[1]);
}

TEST(IntersectionTests, Parallel)
{
  cv::Vec2d c;
  EXPECT_FALSE(
    swri_geometry_util::LineIntersection(
      cv::Vec2d(0, 0),
      cv::Vec2d(0, 0),
      cv::Vec2d(0, 0),
      cv::Vec2d(0, 0),
      c));

  EXPECT_FALSE(
    swri_geometry_util::LineIntersection(
      cv::Vec2d(0, 0),
      cv::Vec2d(10, 0),
      cv::Vec2d(0, 0),
      cv::Vec2d(10, 0),
      c));

  EXPECT_FALSE(
    swri_geometry_util::LineIntersection(
      cv::Vec2d(0, 0),
      cv::Vec2d(10, 0),
      cv::Vec2d(25, 0),
      cv::Vec2d(15, 0),
      c));

  EXPECT_FALSE(
    swri_geometry_util::LineIntersection(
      cv::Vec2d(0, 0),
      cv::Vec2d(10, 0),
      cv::Vec2d(0, -1),
      cv::Vec2d(10, -1),
      c));
}

TEST(IntersectionTests, SegmentsIntersect)
{
  cv::Vec2d c;
  ASSERT_TRUE(
    swri_geometry_util::LineSegmentIntersection(
      cv::Vec2d(0, 5),
      cv::Vec2d(10, 5),
      cv::Vec2d(5, 0),
      cv::Vec2d(5, 10),
      c));

  EXPECT_FLOAT_EQ(5.0, c[0]);
  EXPECT_FLOAT_EQ(5.0, c[1]);

  ASSERT_TRUE(
    swri_geometry_util::LineSegmentIntersection(
      cv::Vec2d(0, 6),
      cv::Vec2d(10, 6),
      cv::Vec2d(5, 0),
      cv::Vec2d(5, 10),
      c));

  EXPECT_FLOAT_EQ(5.0, c[0]);
  EXPECT_FLOAT_EQ(6.0, c[1]);

  ASSERT_TRUE(
    swri_geometry_util::LineSegmentIntersection(
      cv::Vec2d(10, 6),
      cv::Vec2d(0, 6),
      cv::Vec2d(5, 10),
      cv::Vec2d(5, 0),
      c));

  EXPECT_FLOAT_EQ(5.0, c[0]);
  EXPECT_FLOAT_EQ(6.0, c[1]);

  ASSERT_TRUE(
    swri_geometry_util::LineSegmentIntersection(
      cv::Vec2d(5, 10),
      cv::Vec2d(5, 0),
      cv::Vec2d(10, 6),
      cv::Vec2d(0, 6),
      c));

  EXPECT_FLOAT_EQ(5.0, c[0]);
  EXPECT_FLOAT_EQ(6.0, c[1]);

  ASSERT_TRUE(
    swri_geometry_util::LineSegmentIntersection(
      cv::Vec2d(10, 10),
      cv::Vec2d(0, 0),
      cv::Vec2d(0, 10),
      cv::Vec2d(10, 0),
      c));

  EXPECT_FLOAT_EQ(5.0, c[0]);
  EXPECT_FLOAT_EQ(5.0, c[1]);

  ASSERT_TRUE(
    swri_geometry_util::LineSegmentIntersection(
      cv::Vec2d(-10, -10),
      cv::Vec2d(0, 0),
      cv::Vec2d(0, -10),
      cv::Vec2d(-10, 0),
      c));

  EXPECT_FLOAT_EQ(-5.0, c[0]);
  EXPECT_FLOAT_EQ(-5.0, c[1]);


  ASSERT_TRUE(
    swri_geometry_util::LineSegmentIntersection(
      cv::Vec2d(0, 2),
      cv::Vec2d(2, 0),
      cv::Vec2d(0, 0),
      cv::Vec2d(2, 2),
      c));

  EXPECT_FLOAT_EQ(1.0, c[0]);
  EXPECT_FLOAT_EQ(1.0, c[1]);

  ASSERT_TRUE(
    swri_geometry_util::LineSegmentIntersection(
      cv::Vec2d(0, 2),
      cv::Vec2d(2, 0),
      cv::Vec2d(0, 0),
      cv::Vec2d(2, 0),
      c));

  EXPECT_FLOAT_EQ(2.0, c[0]);
  EXPECT_FLOAT_EQ(0.0, c[1]);

  ASSERT_TRUE(
    swri_geometry_util::LineSegmentIntersection(
      cv::Vec2d(3, 0),
      cv::Vec2d(0, 0),
      cv::Vec2d(0, 2),
      cv::Vec2d(2, 0),
      c));
  EXPECT_FLOAT_EQ(2.0, c[0]);
  EXPECT_FLOAT_EQ(0.0, c[1]);

  ASSERT_TRUE(
    swri_geometry_util::LineSegmentIntersection(
      cv::Vec2d(0, 2),
      cv::Vec2d(2, 0),
      cv::Vec2d(0, 0),
      cv::Vec2d(3, 0),
      c));
  EXPECT_FLOAT_EQ(2.0, c[0]);
  EXPECT_FLOAT_EQ(0.0, c[1]);

  ASSERT_TRUE(
    swri_geometry_util::LineSegmentIntersection(
      cv::Vec2d(0, 2),
      cv::Vec2d(2, 0),
      cv::Vec2d(3, 0),
      cv::Vec2d(0, 0),
      c));
  EXPECT_FLOAT_EQ(2.0, c[0]);
  EXPECT_FLOAT_EQ(0.0, c[1]);

  ASSERT_TRUE(
    swri_geometry_util::LineSegmentIntersection(
      cv::Vec2d(0, 2),
      cv::Vec2d(2, 0),
      cv::Vec2d(2, 0),
      cv::Vec2d(0, 0),
      c));
  EXPECT_FLOAT_EQ(2.0, c[0]);
  EXPECT_FLOAT_EQ(0.0, c[1]);

  ASSERT_TRUE(
    swri_geometry_util::LineSegmentIntersection(
      cv::Vec2d(0, 2),
      cv::Vec2d(2, 0),
      cv::Vec2d(0, 2),
      cv::Vec2d(0, 0),
      c));

  EXPECT_FLOAT_EQ(0.0, c[0]);
  EXPECT_FLOAT_EQ(2.0, c[1]);

  ASSERT_TRUE(
    swri_geometry_util::LineSegmentIntersection(
      cv::Vec2d(0, 2),
      cv::Vec2d(2, 0),
      cv::Vec2d(1, 1),
      cv::Vec2d(0, 0),
      c));

  EXPECT_FLOAT_EQ(1.0, c[0]);
  EXPECT_FLOAT_EQ(1.0, c[1]);

  ASSERT_TRUE(
    swri_geometry_util::LineSegmentIntersection(
      cv::Vec2d(200, 0),
      cv::Vec2d(0, 0),
      cv::Vec2d(33.3, 0),
      cv::Vec2d(10, 10),
      c));
  EXPECT_FLOAT_EQ(33.3, c[0]);
  EXPECT_FLOAT_EQ(0.0, c[1]);

  ASSERT_TRUE(
    swri_geometry_util::LineSegmentIntersection(
      cv::Vec2d(0, 0),
      cv::Vec2d(0, 0),
      cv::Vec2d(0, 0),
      cv::Vec2d(0, 0),
      c));
  EXPECT_FLOAT_EQ(0.0, c[0]);
  EXPECT_FLOAT_EQ(0.0, c[1]);

  ASSERT_TRUE(
    swri_geometry_util::LineSegmentIntersection(
      cv::Vec2d(0, 2),
      cv::Vec2d(2, 0),
      cv::Vec2d(1, 1),
      cv::Vec2d(1, 1),
      c));
  EXPECT_FLOAT_EQ(1.0, c[0]);
  EXPECT_FLOAT_EQ(1.0, c[1]);

  ASSERT_TRUE(
    swri_geometry_util::LineSegmentIntersection(
      cv::Vec2d(1, 1),
      cv::Vec2d(1, 1),
      cv::Vec2d(0, 2),
      cv::Vec2d(2, 0),
      c));
  EXPECT_FLOAT_EQ(1.0, c[0]);
  EXPECT_FLOAT_EQ(1.0, c[1]);

  ASSERT_TRUE(
    swri_geometry_util::LineSegmentIntersection(
      cv::Vec2d(1065.8687582537791058712173253, -1053.2999883795632740657310933),
      cv::Vec2d(1065.5686875431010776082985103, -1051.8000590902413478033849970),
      cv::Vec2d(1066.1686875431009866588283330, -1053.0000590902413932781200856),
      cv::Vec2d(1065.5686875431010776082985103, -1051.8000590902413478033849970),
      c));
  EXPECT_FLOAT_EQ(1065.5686875431010776082985103, c[0]);
  EXPECT_FLOAT_EQ(-1051.8000590902413478033849970, c[1]);
}

TEST(IntersectionTests, SegmentsDontIntersect)
{
  cv::Vec2d c;
  ASSERT_FALSE(
    swri_geometry_util::LineSegmentIntersection(
      cv::Vec2d(0, 5),
      cv::Vec2d(-10, 5),
      cv::Vec2d(5, 0),
      cv::Vec2d(5, -10),
      c));

  ASSERT_FALSE(
    swri_geometry_util::LineSegmentIntersection(
      cv::Vec2d(0, 2),
      cv::Vec2d(2, 0),
      cv::Vec2d(2, 1),
      cv::Vec2d(5, 2),
      c));

  ASSERT_FALSE(
    swri_geometry_util::LineSegmentIntersection(
      cv::Vec2d(0, 2),
      cv::Vec2d(2, 0),
      cv::Vec2d(0, 0),
      cv::Vec2d(-5, -5),
      c));

  ASSERT_FALSE(
    swri_geometry_util::LineSegmentIntersection(
      cv::Vec2d(0, 2),
      cv::Vec2d(2, 0),
      cv::Vec2d(0.999, 0.999),
      cv::Vec2d(0, 0),
      c));

  ASSERT_FALSE(
    swri_geometry_util::LineSegmentIntersection(
      cv::Vec2d(200, 0),
      cv::Vec2d(0, 0),
      cv::Vec2d(33.3, 0.0000001),
      cv::Vec2d(10, 10),
      c));

  ASSERT_FALSE(
    swri_geometry_util::LineSegmentIntersection(
      cv::Vec2d(1.00001, 1.00001),
      cv::Vec2d(1.00001, 1.00001),
      cv::Vec2d(0, 2),
      cv::Vec2d(2, 0),
      c));

  ASSERT_FALSE(
    swri_geometry_util::LineSegmentIntersection(
      cv::Vec2d(0, 2),
      cv::Vec2d(2, 0),
      cv::Vec2d(1.00001, 1.00001),
      cv::Vec2d(1.00001, 1.00001),
      c));
}

TEST(IntersectionTests, ParallelSegments)
{
  cv::Vec2d c;
  EXPECT_TRUE(
    swri_geometry_util::LineSegmentIntersection(
      cv::Vec2d(0, 0),
      cv::Vec2d(10, 0),
      cv::Vec2d(0, 0),
      cv::Vec2d(10, 0),
      c));
  EXPECT_FLOAT_EQ(0.0, c[0]);
  EXPECT_FLOAT_EQ(0.0, c[1]);

  EXPECT_TRUE(
    swri_geometry_util::LineSegmentIntersection(
      cv::Vec2d(0, 0),
      cv::Vec2d(10, 0),
      cv::Vec2d(10, 0),
      cv::Vec2d(0, 0),
      c));
  EXPECT_FLOAT_EQ(0.0, c[0]);
  EXPECT_FLOAT_EQ(0.0, c[1]);

  EXPECT_TRUE(
    swri_geometry_util::LineSegmentIntersection(
      cv::Vec2d(10, 0),
      cv::Vec2d(0, 0),
      cv::Vec2d(10, 0),
      cv::Vec2d(0, 0),
      c));
  EXPECT_FLOAT_EQ(10.0, c[0]);
  EXPECT_FLOAT_EQ(0.0, c[1]);

  EXPECT_TRUE(
    swri_geometry_util::LineSegmentIntersection(
      cv::Vec2d(10, 0),
      cv::Vec2d(0, 0),
      cv::Vec2d(0, 0),
      cv::Vec2d(10, 0),
      c));
  EXPECT_FLOAT_EQ(10.0, c[0]);
  EXPECT_FLOAT_EQ(0.0, c[1]);

  EXPECT_TRUE(
    swri_geometry_util::LineSegmentIntersection(
      cv::Vec2d(10, 0),
      cv::Vec2d(0, 0),
      cv::Vec2d(10, 0),
      cv::Vec2d(20, 0),
      c));
  EXPECT_FLOAT_EQ(10.0, c[0]);
  EXPECT_FLOAT_EQ(0.0, c[1]);

  EXPECT_TRUE(
    swri_geometry_util::LineSegmentIntersection(
      cv::Vec2d(10, 0),
      cv::Vec2d(0, 0),
      cv::Vec2d(5, 0),
      cv::Vec2d(10, 0),
      c));
  EXPECT_FLOAT_EQ(10.0, c[0]);
  EXPECT_FLOAT_EQ(0.0, c[1]);

  EXPECT_TRUE(
    swri_geometry_util::LineSegmentIntersection(
      cv::Vec2d(10, 0),
      cv::Vec2d(0, 0),
      cv::Vec2d(10, 0),
      cv::Vec2d(5, 0),
      c));
  EXPECT_FLOAT_EQ(10.0, c[0]);
  EXPECT_FLOAT_EQ(0.0, c[1]);

  EXPECT_TRUE(
    swri_geometry_util::LineSegmentIntersection(
      cv::Vec2d(0, 0),
      cv::Vec2d(10, 0),
      cv::Vec2d(5, 0),
      cv::Vec2d(10, 0),
      c));
  EXPECT_FLOAT_EQ(5.0, c[0]);
  EXPECT_FLOAT_EQ(0.0, c[1]);

  EXPECT_TRUE(
    swri_geometry_util::LineSegmentIntersection(
      cv::Vec2d(0, 0),
      cv::Vec2d(10, 0),
      cv::Vec2d(10, 0),
      cv::Vec2d(5, 0),
      c));
  EXPECT_FLOAT_EQ(5.0, c[0]);
  EXPECT_FLOAT_EQ(0.0, c[1]);

  EXPECT_TRUE(
    swri_geometry_util::LineSegmentIntersection(
      cv::Vec2d(0, 0),
      cv::Vec2d(10, 0),
      cv::Vec2d(5, 0),
      cv::Vec2d(6, 0),
      c));
  EXPECT_FLOAT_EQ(5.0, c[0]);
  EXPECT_FLOAT_EQ(0.0, c[1]);

  EXPECT_TRUE(
    swri_geometry_util::LineSegmentIntersection(
      cv::Vec2d(0, 0),
      cv::Vec2d(10, 0),
      cv::Vec2d(6, 0),
      cv::Vec2d(5, 0),
      c));
  EXPECT_FLOAT_EQ(5.0, c[0]);
  EXPECT_FLOAT_EQ(0.0, c[1]);

  EXPECT_TRUE(
    swri_geometry_util::LineSegmentIntersection(
      cv::Vec2d(10, 0),
      cv::Vec2d(0, 0),
      cv::Vec2d(5, 0),
      cv::Vec2d(6, 0),
      c));
  EXPECT_FLOAT_EQ(6.0, c[0]);
  EXPECT_FLOAT_EQ(0.0, c[1]);

  EXPECT_TRUE(
    swri_geometry_util::LineSegmentIntersection(
      cv::Vec2d(10, 0),
      cv::Vec2d(0, 0),
      cv::Vec2d(6, 0),
      cv::Vec2d(5, 0),
      c));
  EXPECT_FLOAT_EQ(6.0, c[0]);
  EXPECT_FLOAT_EQ(0.0, c[1]);

  EXPECT_FALSE(
    swri_geometry_util::LineSegmentIntersection(
      cv::Vec2d(0, 0),
      cv::Vec2d(10, 0),
      cv::Vec2d(0, 1),
      cv::Vec2d(10, 1),
      c));

  EXPECT_FALSE(
    swri_geometry_util::LineSegmentIntersection(
      cv::Vec2d(0, 0),
      cv::Vec2d(10, 0),
      cv::Vec2d(0, .00001),
      cv::Vec2d(10, .00001),
      c));

  EXPECT_FALSE(
    swri_geometry_util::LineSegmentIntersection(
      cv::Vec2d(0, 0),
      cv::Vec2d(10, 0),
      cv::Vec2d(11, 0),
      cv::Vec2d(20, 0),
      c));

  EXPECT_FALSE(
    swri_geometry_util::LineSegmentIntersection(
      cv::Vec2d(0, 0),
      cv::Vec2d(10, 0),
      cv::Vec2d(10.00001, 0),
      cv::Vec2d(20, 0),
      c));
}

namespace
{
// Segments that start near the origin, and at coordinates the size of UTM ones.
const std::vector<cv::Vec2d> kStarts = {{0, 0}, {-3, 7}, {512345.6, 4123456.7}};

// Unit vectors that are spread around a circle.
std::vector<cv::Vec2d> Directions()
{
  std::vector<cv::Vec2d> directions = {{1, 0}, {0, 1}, {-1, 0}, {0, -1}};
  for (int i = 0; i < 36; ++i) {
    directions.emplace_back(std::cos(0.17 * i), std::sin(0.17 * i));
  }
  return directions;
}

// Checks both orders of the points on the segment.
void ExpectOnLineSegment(
  bool expected, const cv::Vec2d & point, const cv::Vec2d & start, const cv::Vec2d & end)
{
  EXPECT_EQ(expected, swri_geometry_util::PointOnLineSegment(point, start, end))
    << point << " on " << start << " to " << end;
  EXPECT_EQ(expected, swri_geometry_util::PointOnLineSegment(point, end, start))
    << point << " on " << end << " to " << start;
}
}  // namespace

TEST(IntersectionTests, PointOnLineSegment)
{
  for (const cv::Vec2d & start : kStarts) {
    for (const cv::Vec2d & direction : Directions()) {
      for (const double length : {0.001, 1.0, 5000.0}) {
        const cv::Vec2d end = start + direction * length;
        for (const double t : {0.0, 0.1, 1.0 / 3.0, 0.5, 0.9, 1.0}) {
          ExpectOnLineSegment(true, start + (end - start) * t, start, end);
        }
      }
    }
  }
}

TEST(IntersectionTests, PointNotOnLineSegment)
{
  for (const cv::Vec2d & start : kStarts) {
    for (const cv::Vec2d & direction : Directions()) {
      const cv::Vec2d side(-direction[1], direction[0]);
      for (const double length : {0.001, 1.0, 5000.0}) {
        const cv::Vec2d end = start + direction * length;
        // On either side of the line.
        for (const double distance : {1e-5, 0.1, 100.0}) {
          for (const double t : {0.0, 0.5, 1.0}) {
            const cv::Vec2d point = start + (end - start) * t;
            ExpectOnLineSegment(false, point + side * distance, start, end);
            ExpectOnLineSegment(false, point - side * distance, start, end);
          }
          // On the line, but past the ends of the segment.
          ExpectOnLineSegment(false, start - direction * distance, start, end);
          ExpectOnLineSegment(false, end + direction * distance, start, end);
        }
      }
    }
  }
}

TEST(IntersectionTests, PointOnLineSegmentWithoutALength)
{
  for (const cv::Vec2d & start : kStarts) {
    ExpectOnLineSegment(true, start, start, start);
    for (const cv::Vec2d & direction : Directions()) {
      ExpectOnLineSegment(false, start + direction * 1e-5, start, start);
      ExpectOnLineSegment(false, start + direction * 100.0, start, start);
    }
  }
}

TEST(IntersectionTests, SegmentWithoutALengthIntersects)
{
  const cv::Vec2d start(1, 2);
  const cv::Vec2d end(7, 5);
  const cv::Vec2d on(3, 3);
  cv::Vec2d c;
  EXPECT_TRUE(swri_geometry_util::LineSegmentIntersection(on, on, start, end, c));
  EXPECT_EQ(on, c);
  c = cv::Vec2d();
  EXPECT_TRUE(swri_geometry_util::LineSegmentIntersection(start, end, on, on, c));
  EXPECT_EQ(on, c);

  for (const cv::Vec2d & off : {cv::Vec2d(3, 4), cv::Vec2d(3, 2), cv::Vec2d(9, 6)}) {
    EXPECT_FALSE(swri_geometry_util::LineSegmentIntersection(off, off, start, end, c)) << off;
    EXPECT_FALSE(swri_geometry_util::LineSegmentIntersection(start, end, off, off, c)) << off;
  }
}

namespace
{
struct SegmentPair
{
  cv::Vec2d p1, p2, p3, p4;
  // Where the segments intersect, starting from p1.
  cv::Vec2d intersection;
};

const std::vector<SegmentPair> kIntersecting = {
  // Crossing each other.
  {{0, 0}, {2, 2}, {0, 2}, {2, 0}, {1, 1}},
  {{0, 0}, {4, 0}, {1, -1}, {3, 3}, {1.5, 0}},
  // Overlapping, in the same direction and in opposite ones.
  {{0, 0}, {4, 0}, {1, 0}, {6, 0}, {1, 0}},
  {{0, 0}, {4, 0}, {6, 0}, {1, 0}, {1, 0}},
  {{2, 0}, {4, 0}, {1, 0}, {6, 0}, {2, 0}},
  {{0, 0}, {4, 0}, {3, 0}, {1, 0}, {1, 0}},
  {{0, 0}, {4, 0}, {4, 0}, {0, 0}, {0, 0}},
  // Parallel and touching at one end.
  {{0, 0}, {4, 0}, {4, 0}, {6, 0}, {4, 0}},
  {{0, 0}, {4, 0}, {-2, 0}, {0, 0}, {0, 0}}};

const std::vector<SegmentPair> kNotIntersecting = {
  // Next to each other.
  {{0, 0}, {4, 0}, {0, 1}, {4, 1}, {}},
  {{0, 0}, {4, 0}, {3, -0.5}, {1, -0.5}, {}},
  // On the same line, with a gap between them.
  {{0, 0}, {4, 0}, {4.5, 0}, {6, 0}, {}},
  {{0, 0}, {4, 0}, {-1, 0}, {-3, 0}, {}},
  // On lines that cross each other past the ends of the segments.
  {{0, 0}, {4, 0}, {2, 0.5}, {2, 3}, {}},
  {{0, 0}, {4, 0}, {5, -1}, {5, 1}, {}},
  {{0, 0}, {4, 0}, {5, 1}, {8, 1.5}, {}}};

// Calls a function with a function that scales, rotates and moves points.
template<class Function>
void ForEachPlacement(const Function & function)
{
  for (const cv::Vec2d & offset : kStarts) {
    for (const cv::Vec2d & direction : Directions()) {
      for (const double scale : {1e-5, 1e-3, 1.0, 1000.0}) {
        const cv::Matx22d rotation(direction[0], -direction[1], direction[1], direction[0]);
        function(
          [ = ](const cv::Vec2d & point) {
            return cv::Vec2d(offset + rotation * (point * scale));
          });
      }
    }
  }
}
}  // namespace

TEST(IntersectionTests, SegmentsOfAnySizeIntersect)
{
  ForEachPlacement(
    [](const auto & place) {
      for (size_t i = 0; i < kIntersecting.size(); ++i) {
        SCOPED_TRACE(i);
        const SegmentPair & pair = kIntersecting[i];
        cv::Vec2d c;
        ASSERT_TRUE(
          swri_geometry_util::LineSegmentIntersection(
            place(pair.p1), place(pair.p2), place(pair.p3), place(pair.p4), c));
        EXPECT_LT(cv::norm(c - place(pair.intersection)), 1e-7);
      }
    });
}

TEST(IntersectionTests, SegmentsOfAnySizeDontIntersect)
{
  ForEachPlacement(
    [](const auto & place) {
      for (size_t i = 0; i < kNotIntersecting.size(); ++i) {
        SCOPED_TRACE(i);
        const SegmentPair & pair = kNotIntersecting[i];
        const cv::Vec2d p1 = place(pair.p1);
        const cv::Vec2d p2 = place(pair.p2);
        const cv::Vec2d p3 = place(pair.p3);
        const cv::Vec2d p4 = place(pair.p4);
        cv::Vec2d c;
        EXPECT_FALSE(swri_geometry_util::LineSegmentIntersection(p1, p2, p3, p4, c)) << p1 << p2;
        EXPECT_FALSE(swri_geometry_util::LineSegmentIntersection(p3, p4, p1, p2, c)) << p1 << p2;
      }
    });
}

TEST(IntersectionTests, ShortSegmentIntersectsALongOne)
{
  for (const cv::Vec2d & start : kStarts) {
    for (const cv::Vec2d & direction : Directions()) {
      SCOPED_TRACE(direction);
      const cv::Vec2d side(-direction[1], direction[0]);
      const cv::Vec2d end = start + direction * 5000.0;
      const cv::Vec2d middle = start + direction * 2500.0;
      const double length = 0.001;
      cv::Vec2d c;
      // Along the long segment.
      EXPECT_TRUE(
        swri_geometry_util::LineSegmentIntersection(
          start, end, middle, middle + direction * length, c));
      EXPECT_LT(cv::norm(c - middle), 1e-6);
      EXPECT_FALSE(
        swri_geometry_util::LineSegmentIntersection(
          start, end, middle + side * length, middle + side * length + direction * length, c));
      // Across it.
      EXPECT_TRUE(
        swri_geometry_util::LineSegmentIntersection(
          start, end, middle - side * length, middle + side * length, c));
      EXPECT_LT(cv::norm(c - middle), 1e-6);
      EXPECT_FALSE(
        swri_geometry_util::LineSegmentIntersection(
          start, end, middle + side * length, middle + side * (2 * length), c));
    }
  }
}

namespace
{
// Checks both directions of the line segment, and both of the polygon.
void ExpectIntersectsPolygon(
  bool expected, const std::vector<cv::Vec2d> & polygon, const cv::Vec2d & start,
  const cv::Vec2d & end)
{
  const std::vector<cv::Vec2d> reversed(polygon.rbegin(), polygon.rend());
  for (const std::vector<cv::Vec2d> & vertices : {polygon, reversed}) {
    EXPECT_EQ(expected, swri_geometry_util::LineSegmentIntersectsPolygon(vertices, start, end))
      << start << " to " << end;
    EXPECT_EQ(expected, swri_geometry_util::LineSegmentIntersectsPolygon(vertices, end, start))
      << end << " to " << start;
  }
}
}  // namespace

TEST(IntersectionTests, LineSegmentIntersectsPolygon)
{
  // The coordinate -999 isn't special.
  for (const double center : {0.0, 5.0, -999.0}) {
    SCOPED_TRACE(center);
    const cv::Vec2d c(center, center);
    const auto at = [&](double x, double y) {return cv::Vec2d(c + cv::Vec2d(x, y));};
    const std::vector<cv::Vec2d> square = {at(-4, -4), at(-4, 4), at(4, 4), at(4, -4)};
    // Through the square.
    ExpectIntersectsPolygon(true, square, at(0, -9), at(0, 9));
    ExpectIntersectsPolygon(true, square, at(-9, 0), at(9, 0));
    ExpectIntersectsPolygon(true, square, at(-9, -8), at(9, 8));
    // With one end or both ends in it.
    ExpectIntersectsPolygon(true, square, at(0, 0), at(0, 9));
    ExpectIntersectsPolygon(true, square, at(0, 0), at(1, 1));
    ExpectIntersectsPolygon(true, square, at(1, 1), at(1, 1));
    // Along each edge, and touching a corner.
    ExpectIntersectsPolygon(true, square, at(-1, 4), at(1, 4));
    ExpectIntersectsPolygon(true, square, at(-1, -4), at(1, -4));
    ExpectIntersectsPolygon(true, square, at(4, -1), at(4, 1));
    ExpectIntersectsPolygon(true, square, at(-4, -1), at(-4, 1));
    ExpectIntersectsPolygon(true, square, at(8, 0), at(0, 8));
    // Outside of it.
    ExpectIntersectsPolygon(false, square, at(0, 5), at(0, 9));
    ExpectIntersectsPolygon(false, square, at(-9, 0), at(-5, 0));
    ExpectIntersectsPolygon(false, square, at(-9, 5), at(9, 5));
    ExpectIntersectsPolygon(false, square, at(9, 0), at(0, 9));
    ExpectIntersectsPolygon(false, square, at(5, 5), at(5, 5));
  }
}

TEST(IntersectionTests, LineSegmentIntersectsConcavePolygon)
{
  // A U shape, with a gap from x = 1 to x = 3 above y = 1.
  const std::vector<cv::Vec2d> polygon = {
    {0, 0}, {0, 4}, {1, 4}, {1, 1}, {3, 1}, {3, 4}, {4, 4}, {4, 0}};
  ExpectIntersectsPolygon(false, polygon, {2, 2}, {2, 5});
  ExpectIntersectsPolygon(false, polygon, {1.5, 2}, {2.5, 3});
  ExpectIntersectsPolygon(true, polygon, {2, 2}, {2, 0.5});
  ExpectIntersectsPolygon(true, polygon, {2, 2}, {5, 2});
  // Both ends are in the polygon, but the middle isn't.
  ExpectIntersectsPolygon(true, polygon, {0.5, 3}, {3.5, 3});
}

TEST(IntersectionTests, LineSegmentDoesNotIntersectAnEmptyPolygon)
{
  ExpectIntersectsPolygon(false, {}, {0, 0}, {1, 1});
}

// Run all the tests that were declared with TEST()
int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);

  return RUN_ALL_TESTS();
}
