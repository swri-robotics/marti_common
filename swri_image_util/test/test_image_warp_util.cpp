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
#include <initializer_list>
#include <string>

#include "gtest/gtest.h"
#include "swri_image_util/image_warp_util.h"

namespace siu = swri_image_util;

namespace
{
/// Load each of @p values into @p queue as both its pitch and its roll.
void Load(siu::PitchAndRollEstimatorQueue & queue, std::initializer_list<double> values)
{
  for (const double value : values) {
    queue.LoadNewData(value, -value);
  }
}

/// The queue's mean and median pitch, as "mean median", or "empty".
std::string Stats(siu::PitchAndRollEstimatorQueue & queue)
{
  double mean_pitch, mean_roll, median_pitch, median_roll;
  const bool has_mean = queue.GetMeanPitchAndRoll(mean_pitch, mean_roll);
  const bool has_median = queue.GetMedianPitchAndRoll(median_pitch, median_roll);
  EXPECT_EQ(has_mean, has_median);
  EXPECT_EQ(-mean_pitch, mean_roll);
  EXPECT_EQ(-median_pitch, median_roll);
  if (!has_mean) {
    EXPECT_EQ(0.0, mean_pitch);
    EXPECT_EQ(0.0, median_pitch);
    return "empty";
  }
  return std::to_string(mean_pitch) + " " + std::to_string(median_pitch);
}
}  // namespace

TEST(PitchAndRollEstimatorQueue, StartsEmpty)
{
  siu::PitchAndRollEstimatorQueue queue;
  EXPECT_EQ("empty", Stats(queue));
}

TEST(PitchAndRollEstimatorQueue, UsesEverySample)
{
  siu::PitchAndRollEstimatorQueue queue;
  Load(queue, {4.0});
  EXPECT_EQ("4.000000 4.000000", Stats(queue));
  Load(queue, {1.0});
  EXPECT_EQ("2.500000 2.500000", Stats(queue));
  Load(queue, {7.0});
  EXPECT_EQ("4.000000 4.000000", Stats(queue));
}

TEST(PitchAndRollEstimatorQueue, KeepsTheNewestSamplesWhenFull)
{
  siu::PitchAndRollEstimatorQueue queue;
  queue.SetBufferSize(3);
  Load(queue, {1.0, 2.0, 3.0, 4.0, 8.0});
  EXPECT_EQ("5.000000 4.000000", Stats(queue));
}

TEST(PitchAndRollEstimatorQueue, KeepsTheNewestSamplesWhenResized)
{
  siu::PitchAndRollEstimatorQueue queue;
  queue.SetBufferSize(3);
  Load(queue, {1.0, 2.0, 3.0, 4.0, 8.0});

  // Growing keeps 3, 4 and 8, and makes room for more.
  queue.SetBufferSize(5);
  EXPECT_EQ("5.000000 4.000000", Stats(queue));
  Load(queue, {9.0});
  EXPECT_EQ("6.000000 6.000000", Stats(queue));

  // Shrinking keeps the newest, 8 and 9.
  queue.SetBufferSize(2);
  EXPECT_EQ("8.500000 8.500000", Stats(queue));
  Load(queue, {1.0});
  EXPECT_EQ("5.000000 5.000000", Stats(queue));
}

TEST(PitchAndRollEstimatorQueue, KeepsOneSampleForASizeOfZero)
{
  siu::PitchAndRollEstimatorQueue queue;
  queue.SetBufferSize(0);
  Load(queue, {1.0, 2.0});
  EXPECT_EQ("2.000000 2.000000", Stats(queue));
}

TEST(PitchAndRollEstimatorQueue, CanBeReusedAfterClearing)
{
  siu::PitchAndRollEstimatorQueue queue;
  Load(queue, {1.0, 2.0});
  queue.Clear();
  EXPECT_EQ("empty", Stats(queue));
  Load(queue, {6.0});
  EXPECT_EQ("6.000000 6.000000", Stats(queue));
}
