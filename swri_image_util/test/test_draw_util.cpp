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
#include <string>

#include "gtest/gtest.h"
#include "swri_image_util/draw_util.h"

namespace
{
/// The color @p value maps to, from @p min to @p max, as "r g b".
std::string Jet(float value, float min, float max)
{
  unsigned char r, g, b;
  swri_image_util::JetColorMap(r, g, b, value, min, max);
  return std::to_string(r) + " " + std::to_string(g) + " " + std::to_string(b);
}
}  // namespace

TEST(JetColorMap, RunsFromDarkBlueToRed)
{
  EXPECT_EQ("0 0 144", Jet(0.0F, 0.0F, 20.0F));
  EXPECT_EQ("0 0 255", Jet(5.0F, 0.0F, 20.0F));
  EXPECT_EQ("0 255 255", Jet(10.0F, 0.0F, 20.0F));
  EXPECT_EQ("255 255 0", Jet(15.0F, 0.0F, 20.0F));
  EXPECT_EQ("255 127 0", Jet(17.5F, 0.0F, 20.0F));
  EXPECT_EQ("255 0 0", Jet(20.0F, 0.0F, 20.0F));
}

TEST(JetColorMap, ClampsValuesOutsideTheRange)
{
  EXPECT_EQ("0 0 0", Jet(-1.0F, 0.0F, 20.0F));
  EXPECT_EQ("255 0 0", Jet(25.0F, 0.0F, 20.0F));
  EXPECT_EQ("0 0 0", Jet(9.0F, 10.0F, 20.0F));
  EXPECT_EQ("255 0 0", Jet(25.0F, 10.0F, 20.0F));
  EXPECT_EQ("255 0 0", Jet(5.0F, -10.0F, 0.0F));
}

TEST(JetColorMap, GivesTheSameColorsForAnyStartOfTheRange)
{
  for (float value = 0.0F; value <= 20.0F; value += 0.5F) {
    const std::string expected = Jet(value, 0.0F, 20.0F);
    EXPECT_EQ(expected, Jet(value + 10.0F, 10.0F, 30.0F)) << "at " << value;
    EXPECT_EQ(expected, Jet(value - 10.0F, -10.0F, 10.0F)) << "at " << value;
  }
}
