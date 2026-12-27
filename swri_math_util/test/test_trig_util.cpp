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

#include <cmath>
#include <limits>
#include <string>

#include "gtest/gtest.h"

#include "swri_math_util/constants.hpp"
#include "swri_math_util/trig_util.hpp"

TEST(TrigUtilTests, WrapRadians)
{
  // Test values wrapped between [-pi, pi]
  EXPECT_FLOAT_EQ(0, swri_math_util::WrapRadians(0, 0));
  EXPECT_FLOAT_EQ(swri_math_util::_pi, swri_math_util::WrapRadians(swri_math_util::_pi, 0));
  EXPECT_FLOAT_EQ(swri_math_util::_pi, swri_math_util::WrapRadians(swri_math_util::_pi * 3.0, 0));
  EXPECT_FLOAT_EQ(
    swri_math_util::_pi * -0.5,
    swri_math_util::WrapRadians(swri_math_util::_pi * 1.5, 0));
  EXPECT_FLOAT_EQ(
    swri_math_util::_pi * 0.5,
    swri_math_util::WrapRadians(swri_math_util::_pi * -1.5, 0));

  // Test values wrapped between [0, 2pi]
  EXPECT_FLOAT_EQ(0, swri_math_util::WrapRadians(0, swri_math_util::_pi));
  EXPECT_FLOAT_EQ(
    swri_math_util::_pi,
    swri_math_util::WrapRadians(swri_math_util::_pi, swri_math_util::_pi));
  EXPECT_FLOAT_EQ(
    swri_math_util::_pi,
    swri_math_util::WrapRadians(swri_math_util::_pi * 3.0, swri_math_util::_pi));
  EXPECT_FLOAT_EQ(
    swri_math_util::_pi,
    swri_math_util::WrapRadians(-swri_math_util::_pi, swri_math_util::_pi));
  EXPECT_FLOAT_EQ(
    swri_math_util::_pi,
    swri_math_util::WrapRadians(swri_math_util::_pi * -3.0, swri_math_util::_pi));
  EXPECT_FLOAT_EQ(
    swri_math_util::_pi * 0.5,
    swri_math_util::WrapRadians(swri_math_util::_pi * 2.5, swri_math_util::_pi));
  EXPECT_FLOAT_EQ(
    swri_math_util::_pi * 1.5,
    swri_math_util::WrapRadians(swri_math_util::_pi * 3.5, swri_math_util::_pi));
}

TEST(TrigUtilTests, WrapRadiansKeepsAnglesInTheRange)
{
  for (const double center : {0.0, 1.0, -2.5, 100.0}) {
    for (const double offset : {-3.14159, -1.0, 0.0, 1e-9, 2.0, 3.14159}) {
      EXPECT_EQ(center + offset, swri_math_util::WrapRadians(center + offset, center))
        << center << ", " << offset;
    }
  }
}

TEST(TrigUtilTests, WrapRadiansFindsAnEquivalentAngle)
{
  for (const double center : {0.0, 1.0, -2.5, 100.0}) {
    for (double angle = -1000.0; angle <= 1000.0; angle += 0.37) {
      const double wrapped = swri_math_util::WrapRadians(angle, center);
      EXPECT_LE(std::fabs(wrapped - center), 3.14159265358980) << angle << ", " << center;
      EXPECT_NEAR(std::sin(angle), std::sin(wrapped), 1e-11) << angle << ", " << center;
      EXPECT_NEAR(std::cos(angle), std::cos(wrapped), 1e-11) << angle << ", " << center;
    }
  }
}

// These used to take a very long time, or never finish.
TEST(TrigUtilTests, WrapRadiansWrapsLargeAngles)
{
  for (const double angle : {1e12, 1e16, 1e17, 1e100, std::numeric_limits<double>::max()}) {
    for (const double center : {0.0, 1.0, -2.5, 100.0}) {
      EXPECT_LE(
        std::fabs(swri_math_util::WrapRadians(angle, center) - center), 3.14159265358980)
        << angle << ", " << center;
      EXPECT_LE(
        std::fabs(swri_math_util::WrapRadians(-angle, center) - center), 3.14159265358980)
        << -angle << ", " << center;
    }
  }
}

TEST(TrigUtilTests, WrapRadiansReturnsNanForAnglesThatAreNotFinite)
{
  const double infinity = std::numeric_limits<double>::infinity();
  const double nan = std::numeric_limits<double>::quiet_NaN();
  for (const double value : {infinity, -infinity, nan}) {
    EXPECT_TRUE(std::isnan(swri_math_util::WrapRadians(value, 0))) << value;
    EXPECT_TRUE(std::isnan(swri_math_util::WrapRadians(0, value))) << value;
    EXPECT_TRUE(std::isnan(swri_math_util::WrapRadians(value, value))) << value;
  }
}

// Run all the tests that were declared with TEST()
int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);

  return RUN_ALL_TESTS();
}
