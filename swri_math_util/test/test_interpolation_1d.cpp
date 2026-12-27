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
#include <cstdint>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include "gtest/gtest.h"
#include "swri_math_util/interpolation_1d.hpp"

namespace smu = swri_math_util;

typedef std::vector<double> Doubles;
typedef std::vector<std::pair<double, double>> Points;

class ReadFromParameter : public testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  /// Makes a node with parameters that are set the way that a file sets them.
  static std::shared_ptr<rclcpp::Node> Node(
    const std::vector<rclcpp::Parameter> & overrides, bool declare = false)
  {
    return std::make_shared<rclcpp::Node>(
      "read_from_parameter_test",
      rclcpp::NodeOptions().parameter_overrides(overrides)
      .automatically_declare_parameters_from_overrides(declare));
  }

  static void ExpectPoints(const Points & expected, const smu::Interpolation1D & curve)
  {
    ASSERT_EQ(expected.size(), curve.numPoints());
    for (size_t i = 0; i < expected.size(); ++i) {
      EXPECT_EQ(expected[i], curve.getPoint(i)) << i;
    }
  }

  /// Checks that a curve doesn't load, and isn't left with some of the points.
  static void ExpectFails(const std::vector<rclcpp::Parameter> & overrides)
  {
    const auto node = Node(overrides);
    smu::Interpolation1D curve(*node);
    curve.appendPoint(1, 2);
    EXPECT_FALSE(curve.readFromParameter("curve"));
    EXPECT_EQ(0u, curve.numPoints());
  }
};

TEST_F(ReadFromParameter, ReadsTheCurveWithTheName)
{
  const std::vector<rclcpp::Parameter> overrides = {
    {"first.x", Doubles{0, 1.5, 4}}, {"first.y", Doubles{10, 20, 5}},
    {"first.interpolation_type", "linear"},
    {"group.second.x", Doubles{-1, 1}}, {"group.second.y", Doubles{3, 4}},
    {"group.second.interpolation_type", "zero_order_hold"}};
  // Whether or not the node has declared the parameters already.
  for (const bool declare : {false, true}) {
    SCOPED_TRACE(declare);
    const auto node = Node(overrides, declare);
    smu::Interpolation1D first(*node);
    ASSERT_TRUE(first.readFromParameter("first"));
    ExpectPoints({{0, 10}, {1.5, 20}, {4, 5}}, first);
    EXPECT_EQ(smu::Interpolation1D::LINEAR, first.interpolationType());
    EXPECT_DOUBLE_EQ(15, first.eval(0.75));

    smu::Interpolation1D second(*node);
    ASSERT_TRUE(second.readFromParameter("group.second"));
    ExpectPoints({{-1, 3}, {1, 4}}, second);
    EXPECT_EQ(smu::Interpolation1D::ZERO_ORDER_HOLD, second.interpolationType());
  }
}

TEST_F(ReadFromParameter, DefaultsToAZeroOrderHold)
{
  const auto node = Node({{"curve.x", Doubles{0, 1}}, {"curve.y", Doubles{2, 3}}});
  smu::Interpolation1D curve(*node);
  curve.setInterpolationType(smu::Interpolation1D::LINEAR);
  ASSERT_TRUE(curve.readFromParameter("curve"));
  EXPECT_EQ(smu::Interpolation1D::ZERO_ORDER_HOLD, curve.interpolationType());
}

TEST_F(ReadFromParameter, CoordinatesCanBeIntegers)
{
  const auto node = Node(
    {{"curve.x", std::vector<int64_t>{0, 1, 2}}, {"curve.y", Doubles{0.5, 1.5, 2.5}}});
  smu::Interpolation1D curve(*node);
  ASSERT_TRUE(curve.readFromParameter("curve"));
  ExpectPoints({{0, 0.5}, {1, 1.5}, {2, 2.5}}, curve);
}

TEST_F(ReadFromParameter, ReplacesTheCurve)
{
  const auto node = Node({{"curve.x", Doubles{0, 1}}, {"curve.y", Doubles{2, 3}}});
  smu::Interpolation1D curve(*node);
  curve.appendPoint(-5, 6);
  curve.appendPoint(0.5, 7);
  // Reading it again gives the same curve.
  for (int i = 0; i < 2; ++i) {
    ASSERT_TRUE(curve.readFromParameter("curve"));
    ExpectPoints({{0, 2}, {1, 3}}, curve);
  }
  // It reads the current values of the parameters.
  node->set_parameter({"curve.y", Doubles{8, 9}});
  ASSERT_TRUE(curve.readFromParameter("curve"));
  ExpectPoints({{0, 8}, {1, 9}}, curve);
}

TEST_F(ReadFromParameter, FailsWithoutAValidCurve)
{
  const Doubles two = {0, 1};
  ExpectFails({});
  ExpectFails({{"other.x", two}, {"other.y", two}});
  ExpectFails({{"value.x", two}, {"value.y", two}});
  ExpectFails({{"curve.y", two}});
  ExpectFails({{"curve.x", two}});
  ExpectFails({{"curve.x", two}, {"curve.y", Doubles{0, 1, 2}}});
  ExpectFails({{"curve.x", Doubles{0, 1, 1}}, {"curve.y", Doubles{0, 1, 2}}});
  ExpectFails({{"curve.x", Doubles{0, 2, 1}}, {"curve.y", Doubles{0, 1, 2}}});
  ExpectFails({{"curve.x", "0, 1"}, {"curve.y", two}});
  ExpectFails({{"curve.x", two}, {"curve.y", two}, {"curve.interpolation_type", "cubic"}});
  ExpectFails({{"curve.x", two}, {"curve.y", two}, {"curve.interpolation_type", 1}});
}
