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

#include <cstdint>
#include <limits>
#include <random>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "gtest/gtest.h"

#include "swri_math_util/random.hpp"

TEST(RandomTests, GetUniformRandomSample)
{
  std::mt19937 gen;

  std::vector<int32_t> sample;
  swri_math_util::GetUniformRandomSample<std::mt19937>(gen, 0, 100, 10, sample);

  EXPECT_EQ(10, sample.size());

  swri_math_util::GetUniformRandomSample<std::mt19937>(gen, 0, 100, 90, sample);
  EXPECT_EQ(90, sample.size());
}

TEST(RandomTests, RandomGenerator)
{
  swri_math_util::RandomGenerator gen;

  std::vector<int32_t> sample;
  gen.GetUniformRandomSample(0, 100, 10, sample);

  EXPECT_EQ(10, sample.size());

  gen.GetUniformRandomSample(0, 100, 90, sample);
  EXPECT_EQ(90, sample.size());
}

TEST(RandomTests, SamplesFromLargeRanges)
{
  constexpr int32_t kMin = std::numeric_limits<int32_t>::min();
  constexpr int32_t kMax = std::numeric_limits<int32_t>::max();
  const std::vector<std::pair<int32_t, int32_t>> ranges = {
    {kMin, kMax}, {0, kMax}, {-1, kMax}, {kMin, 0}, {kMin, -1}, {kMax - 20, kMax}};
  std::mt19937 gen;
  for (const auto & range : ranges) {
    SCOPED_TRACE(testing::Message() << range.first << " to " << range.second);
    std::vector<int32_t> sample;
    // The ends of the range can be in either order.
    swri_math_util::GetUniformRandomSample(gen, range.first, range.second, 10, sample);
    std::vector<int32_t> reversed;
    swri_math_util::GetUniformRandomSample(gen, range.second, range.first, 10, reversed);
    for (const std::vector<int32_t> & values : {sample, reversed}) {
      EXPECT_EQ(10u, values.size());
      EXPECT_EQ(10u, std::set<int32_t>(values.begin(), values.end()).size());
      for (const int32_t value : values) {
        EXPECT_GE(value, range.first);
        EXPECT_LE(value, range.second);
      }
    }
  }
}

TEST(RandomTests, SamplesTheWholeRangeIfItIsTooSmall)
{
  std::mt19937 gen;
  std::vector<int32_t> sample;
  swri_math_util::GetUniformRandomSample(gen, -1, 2, 10, sample);
  EXPECT_EQ((std::set<int32_t>{-1, 0, 1, 2}), std::set<int32_t>(sample.begin(), sample.end()));
  EXPECT_EQ(4u, sample.size());

  swri_math_util::GetUniformRandomSample(gen, 5, 5, 10, sample);
  EXPECT_EQ(std::vector<int32_t>{5}, sample);

  for (const int32_t count : {0, -1}) {
    sample = {1, 2};
    swri_math_util::GetUniformRandomSample(gen, 0, 10, count, sample);
    EXPECT_TRUE(sample.empty()) << count;
  }
}

// Run all the tests that were declared with TEST()
int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);

  return RUN_ALL_TESTS();
}
