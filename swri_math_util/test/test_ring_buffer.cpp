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

#include <algorithm>
#include <cmath>
#include <cstring>
#include <new>
#include <string>
#include <vector>

#include "gtest/gtest.h"
#include "swri_math_util/generic_ring_buffer.h"
#include "swri_math_util/stat_buffer.h"

namespace smu = swri_math_util;

namespace
{
/// Loads the numbers from @p first to @p last.
void Load(smu::GenRingBuffer<int> & buffer, int first, int last)
{
  for (int i = first; i <= last; ++i) {
    buffer.load(i);
  }
}

/// Checks the elements of a buffer from the oldest to the newest one, and that
/// there is nothing past either end.
template<class T>
void ExpectElements(const std::vector<T> & expected, smu::GenRingBuffer<T> & buffer)
{
  const int size = static_cast<int>(expected.size());
  ASSERT_EQ(size, buffer.size());
  for (int i = 0; i < size; ++i) {
    SCOPED_TRACE(i);
    ASSERT_NE(nullptr, buffer.get(i));
    EXPECT_EQ(expected[i], *buffer.get(i));
    EXPECT_EQ(buffer.get(i), buffer[i]);
    // This counts from the newest one.
    ASSERT_NE(nullptr, buffer.getTail(i));
    EXPECT_EQ(expected[size - 1 - i], *buffer.getTail(i));
  }
  for (const int i : {-100, -1, size, size + 100}) {
    SCOPED_TRACE(i);
    EXPECT_FALSE(buffer.indexValid(i));
    EXPECT_EQ(nullptr, buffer.get(i));
    EXPECT_EQ(nullptr, buffer[i]);
    EXPECT_EQ(nullptr, buffer.getTail(i));
  }
}
}  // namespace

TEST(GenRingBuffer, KeepsTheNewestElements)
{
  smu::GenRingBuffer<int> buffer(3);
  EXPECT_EQ(3, buffer.MaxSize());
  ExpectElements({}, buffer);
  Load(buffer, 1, 2);
  ExpectElements({1, 2}, buffer);
  Load(buffer, 3, 5);
  ExpectElements({3, 4, 5}, buffer);
  EXPECT_EQ(3, *buffer.pop());
  ExpectElements({4, 5}, buffer);
  buffer.clear();
  ExpectElements({}, buffer);
  EXPECT_EQ(nullptr, buffer.pop());
}

TEST(GenRingBuffer, ChecksRawIndices)
{
  smu::GenRingBuffer<int> buffer(3);
  EXPECT_EQ(nullptr, buffer.getRaw(-1));
  EXPECT_NE(nullptr, buffer.getRaw(0));
  EXPECT_NE(nullptr, buffer.getRaw(2));
  EXPECT_EQ(nullptr, buffer.getRaw(3));
}

TEST(GenRingBuffer, KeepsItsElementsWhenItGrows)
{
  // The number of elements to load first, so that the oldest one is in a
  // different place each time.
  for (int loaded = 0; loaded < 8; ++loaded) {
    SCOPED_TRACE(loaded);
    smu::GenRingBuffer<int> buffer(3);
    Load(buffer, 1, loaded);
    std::vector<int> expected;
    for (int i = std::max(1, loaded - 2); i <= loaded; ++i) {
      expected.push_back(i);
    }

    buffer.ResizeBuffer(5);
    EXPECT_EQ(5, buffer.MaxSize());
    ExpectElements(expected, buffer);
    for (int i = loaded + 1; i < loaded + 8; ++i) {
      buffer.load(i);
      expected.push_back(i);
      if (expected.size() > 5) {
        expected.erase(expected.begin());
      }
      ExpectElements(expected, buffer);
    }
  }
}

TEST(GenRingBuffer, HoldsFewerElementsWhenItShrinks)
{
  smu::GenRingBuffer<int> buffer(5);
  Load(buffer, 1, 2);
  // They still fit.
  buffer.ResizeBuffer(3);
  ExpectElements({1, 2}, buffer);
  Load(buffer, 3, 4);
  ExpectElements({2, 3, 4}, buffer);

  buffer.ResizeBuffer(2);
  EXPECT_EQ(2, buffer.size());
  Load(buffer, 5, 6);
  ExpectElements({5, 6}, buffer);
  Load(buffer, 7, 7);
  ExpectElements({6, 7}, buffer);
}

// BEGIN COPY
TEST(GenRingBuffer, CopiesBuffers)
{
  smu::GenRingBuffer<std::string> buffer(3);
  for (const char * element : {"a", "b", "c", "d"}) {
    buffer.load(element);
  }

  const smu::GenRingBuffer<std::string> & source = buffer;
  smu::GenRingBuffer<std::string> copy(source);
  EXPECT_EQ(3, copy.MaxSize());
  ExpectElements<std::string>({"b", "c", "d"}, copy);

  // They don't share any elements.
  copy.load("e");
  ExpectElements<std::string>({"c", "d", "e"}, copy);
  ExpectElements<std::string>({"b", "c", "d"}, buffer);

  smu::GenRingBuffer<std::string> empty(2);
  smu::GenRingBuffer<std::string> empty_copy(empty);
  EXPECT_EQ(2, empty_copy.MaxSize());
  ExpectElements<std::string>({}, empty_copy);
}

TEST(GenRingBuffer, AssignsBuffers)
{
  for (const int size : {1, 3, 6}) {
    SCOPED_TRACE(size);
    smu::GenRingBuffer<int> buffer(3);
    Load(buffer, 1, 5);
    smu::GenRingBuffer<int> assigned(size);
    Load(assigned, 10, 20);
    assigned = buffer;
    EXPECT_EQ(3, assigned.MaxSize());
    ExpectElements({3, 4, 5}, assigned);
    Load(assigned, 6, 6);
    ExpectElements({4, 5, 6}, assigned);
    ExpectElements({3, 4, 5}, buffer);
  }
}

TEST(GenRingBuffer, AssigningToItselfKeepsTheElements)
{
  smu::GenRingBuffer<int> buffer(3);
  Load(buffer, 1, 5);
  const smu::GenRingBuffer<int> & same = buffer;
  buffer = same;
  ExpectElements({3, 4, 5}, buffer);
}

TEST(StatBuffer, CopiesBuffers)
{
  smu::StatBuffer<double> buffer(3);
  for (const double value : {100, 1, 2, 6}) {
    buffer.load(value);
  }
  ASSERT_TRUE(buffer.UpdateStats());

  smu::StatBuffer<double> copy(buffer);
  EXPECT_DOUBLE_EQ(3, copy.reportMean());
  copy.load(10);
  ASSERT_TRUE(copy.UpdateStats());
  EXPECT_DOUBLE_EQ(6, copy.reportMean());
  EXPECT_DOUBLE_EQ(3, buffer.reportMean());
}
// END COPY

TEST(StatBuffer, ReportsStatsAfterItGrows)
{
  smu::StatBuffer<double> buffer(2);
  for (const double value : {100, 1, 2}) {
    buffer.load(value);
  }
  buffer.modifyBufferSize(4);
  buffer.load(6);
  ASSERT_TRUE(buffer.UpdateStats());
  EXPECT_DOUBLE_EQ(1, buffer.reportMin());
  EXPECT_DOUBLE_EQ(6, buffer.reportMax());
  EXPECT_DOUBLE_EQ(3, buffer.reportMean());
  EXPECT_DOUBLE_EQ(2, buffer.reportMedian());
  EXPECT_DOUBLE_EQ(4, buffer.reportPartialMean(2));
}

TEST(StatBuffer, ReportsZerosBeforeTheFirstUpdate)
{
  // Build the buffer on top of garbage, so that any value the constructor
  // leaves alone shows up.
  typedef smu::StatBuffer<double> Buffer;
  alignas(Buffer) unsigned char memory[sizeof(Buffer)];
  std::memset(memory, 0x55, sizeof(memory));
  Buffer * buffer = new (memory) Buffer(3);
  EXPECT_FALSE(buffer->UpdateStats());
  EXPECT_FALSE(buffer->UpdateDiffStats());
  EXPECT_EQ(0, buffer->reportMean());
  EXPECT_EQ(0, buffer->reportMedian());
  EXPECT_EQ(0, buffer->reportMin());
  EXPECT_EQ(0, buffer->reportMax());
  EXPECT_EQ(0, buffer->reportStd());
  EXPECT_EQ(0, buffer->reportVar());
  EXPECT_EQ(0, buffer->reportDiffMean());
  EXPECT_EQ(0, buffer->reportDiffMedian());
  EXPECT_EQ(0, buffer->reportDiffMin());
  EXPECT_EQ(0, buffer->reportDiffMax());
  EXPECT_EQ(0, buffer->reportPartialMean(2));
  buffer->~Buffer();
}

TEST(StatBuffer, ReportsStats)
{
  smu::StatBuffer<double> buffer(4);
  // The buffer only holds the last four.
  for (const double value : {100, 2, 4, 4, 6}) {
    buffer.load(value);
  }
  ASSERT_TRUE(buffer.UpdateStats());
  EXPECT_DOUBLE_EQ(4, buffer.reportMean());
  EXPECT_DOUBLE_EQ(4, buffer.reportMedian());
  EXPECT_DOUBLE_EQ(2, buffer.reportMin());
  EXPECT_DOUBLE_EQ(6, buffer.reportMax());
  EXPECT_DOUBLE_EQ(8.0 / 3, buffer.reportVar());
  EXPECT_DOUBLE_EQ(std::sqrt(8.0 / 3), buffer.reportStd());
}

// BEGIN RETAINED
TEST(StatBuffer, ReportsAllOfTheRetainedStats)
{
  smu::StatBuffer<double> buffer(4);
  for (const double value : {1, 2, 9}) {
    buffer.load(value);
  }
  ASSERT_TRUE(buffer.UpdateStats());
  const smu::StatBuffer<double>::StatPack stats = buffer.reportRetainedStats();
  EXPECT_DOUBLE_EQ(4, stats.mean);
  EXPECT_DOUBLE_EQ(2, stats.median);
  EXPECT_DOUBLE_EQ(1, stats.min);
  EXPECT_DOUBLE_EQ(9, stats.max);
  EXPECT_DOUBLE_EQ(19, stats.variance);
  EXPECT_DOUBLE_EQ(std::sqrt(19), stats.std);
}
// END RETAINED

TEST(StatBuffer, ReportsStatsOfTheDifferences)
{
  smu::StatBuffer<double> buffer(5);
  buffer.load(1);
  EXPECT_FALSE(buffer.UpdateDiffStats());

  buffer.load(4);
  ASSERT_TRUE(buffer.UpdateDiffStats());
  EXPECT_DOUBLE_EQ(3, buffer.reportDiffMean());
  EXPECT_DOUBLE_EQ(3, buffer.reportDiffMedian());

  // The differences are 3, 5, -2 and 6.
  for (const double value : {9, 7, 13}) {
    buffer.load(value);
  }
  ASSERT_TRUE(buffer.UpdateDiffStats());
  EXPECT_DOUBLE_EQ(3, buffer.reportDiffMean());
  EXPECT_DOUBLE_EQ(4, buffer.reportDiffMedian());
  EXPECT_DOUBLE_EQ(-2, buffer.reportDiffMin());
  EXPECT_DOUBLE_EQ(6, buffer.reportDiffMax());
}

TEST(StatBuffer, ReportsPartialMeans)
{
  smu::StatBuffer<double> buffer(5);
  smu::StatBuffer<int> integers(5);
  for (const int value : {1, 2, 3, 10}) {
    buffer.load(value);
    integers.load(value);
  }
  EXPECT_DOUBLE_EQ(10, buffer.reportPartialMean(1));
  EXPECT_DOUBLE_EQ(5, buffer.reportPartialMean(3));
  // It averages all of them if there are fewer than that.
  EXPECT_DOUBLE_EQ(4, buffer.reportPartialMean(100));
  EXPECT_EQ(4, integers.reportPartialMean(100));
  // The mean of nothing is 0, as it is for an empty buffer.
  for (const int count : {0, -1, -100}) {
    EXPECT_EQ(0, buffer.reportPartialMean(count)) << count;
    EXPECT_EQ(0, integers.reportPartialMean(count)) << count;
  }
}
