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
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <deque>
#include <limits>
#include <memory>
#include <new>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

#include "gtest/gtest.h"
#include "swri_math_util/generic_ring_buffer.hpp"
#include "swri_math_util/stat_buffer.hpp"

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

/// Generates the same numbers everywhere, unlike the standard distributions.
class RandomNumbers
{
public:
  /// Returns a number from 0 up to, but not including, @p count.
  int operator()(int count)
  {
    state_ = state_ * 1103515245u + 12345u;
    return static_cast<int>((state_ >> 16) % static_cast<unsigned int>(count));
  }

private:
  unsigned int state_ = 1;
};

/// Counts how many of these exist, and how they are copied and moved.
struct Counted
{
  explicit Counted(int new_value = 0)
  : value(new_value) {++alive;}
  Counted(const Counted & other)
  : value(other.value) {++alive; ++copies;}
  Counted(Counted && other) noexcept
  : value(std::exchange(other.value, -1)) {++alive; ++moves;}
  Counted & operator=(const Counted & other)
  {
    value = other.value;
    ++copies;
    return *this;
  }
  Counted & operator=(Counted && other) noexcept
  {
    value = std::exchange(other.value, -1);
    ++moves;
    return *this;
  }
  ~Counted() {--alive;}

  static void Reset() {copies = moves = 0;}

  int value;
  static int alive;
  static int copies;
  static int moves;
};
int Counted::alive = 0;
int Counted::copies = 0;
int Counted::moves = 0;

/// Throws an exception after it is copied a number of times.
struct ThrowsWhenCopied
{
  ThrowsWhenCopied() = default;
  explicit ThrowsWhenCopied(int new_value)
  : value(new_value) {}
  ThrowsWhenCopied(const ThrowsWhenCopied & other)
  : value(other.value) {Count();}
  ThrowsWhenCopied & operator=(const ThrowsWhenCopied & other)
  {
    Count();
    value = other.value;
    return *this;
  }

  static void Count()
  {
    if (copies_left == 0) {
      throw std::runtime_error("copied too many times");
    }
    --copies_left;
  }

  int value = 0;
  static int copies_left;
};
int ThrowsWhenCopied::copies_left = 0;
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

TEST(GenRingBuffer, HandlesSizesWithNoRoom)
{
  for (const int size : {0, -1, -100}) {
    SCOPED_TRACE(size);
    smu::GenRingBuffer<int> buffer(size);
    EXPECT_EQ(0, buffer.MaxSize());
    Load(buffer, 1, 5);
    ExpectElements({}, buffer);
    EXPECT_EQ(nullptr, buffer.pop());
    EXPECT_EQ(nullptr, buffer.getRaw(0));
    EXPECT_EQ(nullptr, buffer.getLoad());

    buffer.ResizeBuffer(2);
    Load(buffer, 1, 3);
    ExpectElements({2, 3}, buffer);
    buffer.ResizeBuffer(size);
    EXPECT_EQ(0, buffer.MaxSize());
    ExpectElements({}, buffer);
  }
}

TEST(GenRingBuffer, KeepsPoppedElementsUntilTheyAreReplaced)
{
  smu::GenRingBuffer<std::string> buffer(2);
  buffer.load("a");
  buffer.load("b");
  const std::string * popped = buffer.pop();
  ASSERT_NE(nullptr, popped);
  EXPECT_EQ("a", *popped);
  EXPECT_EQ(popped, buffer.getLoad());
  buffer.load("c");
  EXPECT_EQ("c", *popped);
}

TEST(GenRingBuffer, HasADefaultSize)
{
  smu::GenRingBuffer<int> buffer;
  EXPECT_EQ(16, buffer.MaxSize());
  Load(buffer, 1, 20);
  std::vector<int> expected;
  for (int i = 5; i <= 20; ++i) {
    expected.push_back(i);
  }
  ExpectElements(expected, buffer);
}

TEST(GenRingBuffer, HoldsOneElement)
{
  smu::GenRingBuffer<int> buffer(1);
  EXPECT_EQ(1, buffer.MaxSize());
  for (int i = 1; i < 4; ++i) {
    buffer.load(i);
    ExpectElements({i}, buffer);
  }
  EXPECT_EQ(3, *buffer.pop());
  ExpectElements({}, buffer);
  buffer.load(4);
  ExpectElements({4}, buffer);
}

TEST(GenRingBuffer, ReturnsTheOldestElementByDefault)
{
  smu::GenRingBuffer<int> buffer(3);
  Load(buffer, 1, 4);
  EXPECT_EQ(2, *buffer.get());
  EXPECT_EQ(4, *buffer.getTail());
}

TEST(GenRingBuffer, ReusesTheSameMemory)
{
  smu::GenRingBuffer<int> buffer(3);
  std::vector<const int *> places;
  for (int i = 0; i < 3; ++i) {
    places.push_back(buffer.getRaw(i));
    EXPECT_EQ(0, *places.back());
  }

  for (int i = 0; i < 10; ++i) {
    SCOPED_TRACE(i);
    // This is where the next element goes, whether or not the buffer is full.
    EXPECT_EQ(places[i % 3], buffer.getLoad());
    buffer.load(i);
    EXPECT_EQ(places[i % 3], buffer.getTail());
    EXPECT_EQ(i, *buffer.getRaw(i % 3));
  }
}

TEST(GenRingBuffer, ChangesElementsInPlace)
{
  smu::GenRingBuffer<int> buffer(3);
  Load(buffer, 1, 4);
  *buffer.get(0) = 20;
  *buffer[1] = 30;
  *buffer.getTail(0) = 40;
  ExpectElements({20, 30, 40}, buffer);

  const smu::GenRingBuffer<int> & constant = buffer;
  *constant.get(0) = 5;
  ExpectElements({5, 30, 40}, buffer);
}

TEST(GenRingBuffer, ClearsBuffers)
{
  // Clear it with the oldest element in each place, and any number of elements.
  for (int loaded = 0; loaded < 8; ++loaded) {
    SCOPED_TRACE(loaded);
    smu::GenRingBuffer<int> buffer(3);
    Load(buffer, 1, loaded);
    buffer.clear();
    EXPECT_EQ(3, buffer.MaxSize());
    ExpectElements({}, buffer);
    buffer.clear();
    ExpectElements({}, buffer);
    Load(buffer, 11, 14);
    ExpectElements({12, 13, 14}, buffer);
  }
}

TEST(GenRingBuffer, LoadsItsOwnElements)
{
  smu::GenRingBuffer<std::string> buffer(2);
  buffer.load("a");
  buffer.load("b");
  // This replaces the element that it is loading.
  buffer.load(*buffer.get(0));
  ExpectElements<std::string>({"b", "a"}, buffer);
  buffer.load(*buffer.getTail(0));
  ExpectElements<std::string>({"a", "a"}, buffer);
}

TEST(GenRingBuffer, KeepsItsElementsWhenTheSizeIsTheSame)
{
  smu::GenRingBuffer<int> buffer(3);
  Load(buffer, 1, 5);
  buffer.ResizeBuffer(3);
  EXPECT_EQ(3, buffer.MaxSize());
  ExpectElements({3, 4, 5}, buffer);
  Load(buffer, 6, 6);
  ExpectElements({4, 5, 6}, buffer);
}

TEST(GenRingBuffer, KeepsTheNewestElementsWhenItShrinks)
{
  // The number of elements to load first, so that the oldest one is in a
  // different place each time.
  for (int loaded = 2; loaded < 12; ++loaded) {
    SCOPED_TRACE(loaded);
    smu::GenRingBuffer<int> buffer(5);
    Load(buffer, 1, loaded);
    buffer.ResizeBuffer(2);
    EXPECT_EQ(2, buffer.MaxSize());
    ExpectElements({loaded - 1, loaded}, buffer);
    Load(buffer, loaded + 1, loaded + 1);
    ExpectElements({loaded, loaded + 1}, buffer);
  }
}

TEST(StatBuffer, ReportsStatsOfTheNewestElementsAfterItShrinks)
{
  smu::StatBuffer<double> buffer(4);
  for (const double value : {100, 50, 2, 4}) {
    buffer.load(value);
  }
  buffer.modifyBufferSize(2);
  ASSERT_TRUE(buffer.UpdateStats());
  EXPECT_EQ(3, buffer.reportMean());
  EXPECT_EQ(4, buffer.reportMax());
}

TEST(GenRingBuffer, OnlyCopiesElementsWhenItHasTo)
{
  {
    smu::GenRingBuffer<Counted> buffer(3);
    EXPECT_EQ(3, Counted::alive);

    Counted::Reset();
    const Counted element(1);
    buffer.load(element);
    EXPECT_EQ(1, Counted::copies);
    EXPECT_EQ(1, element.value);

    Counted::Reset();
    buffer.load(Counted(2));
    Counted third(3);
    buffer.load(std::move(third));
    EXPECT_EQ(-1, third.value);
    buffer.load1(Counted(4));
    EXPECT_EQ(0, Counted::copies);

    buffer.ResizeBuffer(5);
    EXPECT_EQ(0, Counted::copies);

    Counted::Reset();
    smu::GenRingBuffer<Counted> moved(std::move(buffer));
    buffer = std::move(moved);
    EXPECT_EQ(0, Counted::copies);
    EXPECT_EQ(0, Counted::moves);

    ASSERT_EQ(3, buffer.size());
    for (int i = 0; i < 3; ++i) {
      EXPECT_EQ(i + 2, buffer.get(i)->value);
    }
    // The two that are left here, and the five in the buffer.
    EXPECT_EQ(7, Counted::alive);
  }
  EXPECT_EQ(0, Counted::alive);
}

TEST(GenRingBuffer, ReleasesElementsThatAreReplaced)
{
  const auto element = std::make_shared<int>(1);
  smu::GenRingBuffer<std::shared_ptr<int>> buffer(2);
  buffer.load(element);
  EXPECT_EQ(2, element.use_count());
  buffer.load(nullptr);
  buffer.load(nullptr);
  EXPECT_EQ(1, element.use_count());

  {
    smu::GenRingBuffer<std::shared_ptr<int>> other(2);
    other.load(element);
    const smu::GenRingBuffer<std::shared_ptr<int>> copy(other);
    EXPECT_EQ(3, element.use_count());
  }
  EXPECT_EQ(1, element.use_count());
}

TEST(GenRingBuffer, DoesNotChangeIfCopyingFails)
{
  const auto values = [](const smu::GenRingBuffer<ThrowsWhenCopied> & buffer) {
      std::vector<int> result;
      for (int i = 0; i < buffer.size(); ++i) {
        result.push_back(buffer.get(i)->value);
      }
      return result;
    };

  ThrowsWhenCopied::copies_left = 100;
  smu::GenRingBuffer<ThrowsWhenCopied> buffer(3);
  smu::GenRingBuffer<ThrowsWhenCopied> other(4);
  for (int i = 1; i <= 5; ++i) {
    buffer.load(ThrowsWhenCopied(i));
    other.load(ThrowsWhenCopied(i * 10));
  }

  for (int copies = 0; copies < 3; ++copies) {
    SCOPED_TRACE(copies);
    ThrowsWhenCopied::copies_left = copies;
    EXPECT_THROW(buffer = other, std::runtime_error);
    EXPECT_EQ(3, buffer.MaxSize());
    EXPECT_EQ((std::vector<int>{3, 4, 5}), values(buffer));

    ThrowsWhenCopied::copies_left = copies;
    EXPECT_THROW(buffer.ResizeBuffer(10), std::runtime_error);
    EXPECT_EQ(3, buffer.MaxSize());
    EXPECT_EQ((std::vector<int>{3, 4, 5}), values(buffer));
  }

  ThrowsWhenCopied::copies_left = 0;
  EXPECT_THROW(buffer.load(ThrowsWhenCopied(6)), std::runtime_error);
  EXPECT_EQ((std::vector<int>{3, 4, 5}), values(buffer));

  ThrowsWhenCopied::copies_left = 100;
  buffer = other;
  EXPECT_EQ((std::vector<int>{20, 30, 40, 50}), values(buffer));
}

TEST(GenRingBuffer, CanBeDestroyedThroughAPointerToTheBase)
{
  const auto element = std::make_shared<int>(1);
  struct Derived : public smu::GenRingBuffer<int>
  {
    std::shared_ptr<int> member;
  };
  auto derived = std::make_unique<Derived>();
  derived->member = element;
  std::unique_ptr<smu::GenRingBuffer<int>> base = std::move(derived);
  EXPECT_EQ(2, element.use_count());
  base.reset();
  EXPECT_EQ(1, element.use_count());
}

TEST(GenRingBuffer, HoldsBooleans)
{
  smu::GenRingBuffer<bool> buffer(2);
  buffer.load(true);
  buffer.load(true);
  buffer.load(false);
  ExpectElements<bool>({true, false}, buffer);
}

TEST(GenRingBuffer, MatchesADeque)
{
  RandomNumbers random;
  smu::GenRingBuffer<int> buffer(4);
  std::deque<int> expected;
  size_t max_size = 4;
  for (int i = 0; i < 5000; ++i) {
    SCOPED_TRACE(i);
    const int action = random(20);
    if (action < 13) {
      buffer.load(i);
      expected.push_back(i);
      if (expected.size() > max_size) {
        expected.pop_front();
      }
    } else if (action < 18) {
      const int * popped = buffer.pop();
      ASSERT_EQ(expected.empty(), popped == nullptr);
      if (popped != nullptr) {
        ASSERT_EQ(expected.front(), *popped);
        expected.pop_front();
      }
    } else if (action < 19) {
      max_size = 1 + random(8);
      buffer.ResizeBuffer(static_cast<int>(max_size));
      while (expected.size() > max_size) {
        expected.pop_front();
      }
    } else if (random(5) == 0) {
      buffer.clear();
      expected.clear();
    }
    ASSERT_NO_FATAL_FAILURE(
      ExpectElements(std::vector<int>(expected.begin(), expected.end()), buffer));
  }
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

TEST(GenRingBuffer, MovesBuffers)
{
  smu::GenRingBuffer<std::string> buffer(3);
  for (const char * element : {"a", "b", "c", "d"}) {
    buffer.load(element);
  }
  const std::string * oldest = buffer.get(0);

  smu::GenRingBuffer<std::string> moved(std::move(buffer));
  EXPECT_EQ(3, moved.MaxSize());
  ExpectElements<std::string>({"b", "c", "d"}, moved);
  // The elements themselves are not copied or moved.
  EXPECT_EQ(oldest, moved.get(0));

  // The original can still be used safely.
  EXPECT_EQ(0, buffer.MaxSize());
  ExpectElements<std::string>({}, buffer);
  buffer.load("e");
  ExpectElements<std::string>({}, buffer);
  buffer.ResizeBuffer(2);
  buffer.load("f");
  ExpectElements<std::string>({"f"}, buffer);

  buffer = std::move(moved);
  ExpectElements<std::string>({"b", "c", "d"}, buffer);
  smu::GenRingBuffer<std::string> & same = buffer;
  buffer = std::move(same);
  ExpectElements<std::string>({"b", "c", "d"}, buffer);

  EXPECT_TRUE(std::is_nothrow_move_constructible<smu::GenRingBuffer<std::string>>::value);
  EXPECT_TRUE(std::is_nothrow_move_assignable<smu::GenRingBuffer<std::string>>::value);
  EXPECT_TRUE(std::is_nothrow_move_constructible<smu::StatBuffer<double>>::value);
}

TEST(GenRingBuffer, HoldsElementsThatCannotBeCopied)
{
  smu::GenRingBuffer<std::unique_ptr<int>> buffer(2);
  for (int i = 1; i <= 3; ++i) {
    buffer.load(std::make_unique<int>(i));
  }
  buffer.load1(std::make_unique<int>(4));
  buffer.ResizeBuffer(3);
  ASSERT_EQ(2, buffer.size());
  EXPECT_EQ(3, **buffer.get(0));
  EXPECT_EQ(4, **buffer.get(1));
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

TEST(StatBuffer, ReportsStatsOfLargeIntegers)
{
  const int max = std::numeric_limits<int>::max();
  smu::StatBuffer<int> buffer(4);
  for (const int value : {max, max - 2, max, max - 2}) {
    buffer.load(value);
  }
  ASSERT_TRUE(buffer.UpdateStats());
  EXPECT_EQ(max - 1, buffer.reportMean());
  EXPECT_EQ(max - 1, buffer.reportMedian());
  EXPECT_EQ(max - 1, buffer.reportPartialMean(4));
  ASSERT_TRUE(buffer.UpdateDiffStats());
  EXPECT_EQ(-2, buffer.reportDiffMin());
  EXPECT_EQ(2, buffer.reportDiffMax());
}

TEST(StatBuffer, ReportsTheVarianceOfIntegers)
{
  smu::StatBuffer<int> buffer(3);
  for (const int value : {1, 4, 7}) {
    buffer.load(value);
  }
  buffer.load(10);
  ASSERT_TRUE(buffer.UpdateStats());
  EXPECT_EQ(9, buffer.reportVar());
  EXPECT_EQ(3, buffer.reportStd());

  // The variance is 3, but the standard deviation rounds down to 1.
  smu::StatBuffer<int> rounded(4);
  for (const int value : {0, 0, 3, 3}) {
    rounded.load(value);
  }
  ASSERT_TRUE(rounded.UpdateStats());
  // The mean rounds down to 1, so this is (1 + 1 + 4 + 4) / 3.
  EXPECT_EQ(3, rounded.reportVar());
  EXPECT_EQ(1, rounded.reportStd());
}

/// Loads the smallest and largest numbers, which have the largest standard deviation.
template<class T>
T LargestStandardDeviation(int count)
{
  smu::StatBuffer<T> buffer(count);
  for (int i = 0; i < count; ++i) {
    buffer.load(i % 2 == 0 ? std::numeric_limits<T>::min() : std::numeric_limits<T>::max());
  }
  EXPECT_TRUE(buffer.UpdateStats());
  return buffer.reportStd();
}

TEST(StatBuffer, LimitsStandardDeviationsThatDoNotFit)
{
  // The standard deviation of these is up to 1.41 times the largest number.
  for (const int count : {2, 4, 30}) {
    SCOPED_TRACE(count);
    EXPECT_EQ(127, LargestStandardDeviation<int8_t>(count));
    EXPECT_EQ(32767, LargestStandardDeviation<int16_t>(count));
  }
  const int max = std::numeric_limits<int>::max();
  for (const int count : {2, 4, 30}) {
    // The sum of the squares of these doesn't fit in 64 bits.
    EXPECT_EQ(max, LargestStandardDeviation<int>(count)) << count;
  }

  // Those of unsigned numbers always fit.
  EXPECT_EQ(180, LargestStandardDeviation<uint8_t>(2));
  EXPECT_EQ(46340, LargestStandardDeviation<uint16_t>(2));
}

TEST(StatBuffer, LimitsVariancesThatDoNotFit)
{
  smu::StatBuffer<int16_t> buffer(2);
  buffer.load(-200);
  buffer.load(200);
  ASSERT_TRUE(buffer.UpdateStats());
  // This is 80000, and its square root is 282.8.
  EXPECT_EQ(32767, buffer.reportVar());
  EXPECT_EQ(282, buffer.reportStd());

  // The largest difference doesn't fit in 32 bits, and its square in 63 bits.
  smu::StatBuffer<int> skewed(32);
  skewed.load(std::numeric_limits<int>::max());
  for (int i = 0; i < 31; ++i) {
    skewed.load(std::numeric_limits<int>::min());
  }
  ASSERT_TRUE(skewed.UpdateStats());
  EXPECT_EQ(std::numeric_limits<int>::max(), skewed.reportVar());
  EXPECT_NEAR(4294967295.0 / std::sqrt(32.0), skewed.reportStd(), 1.0);
}

TEST(StatBuffer, HandlesValuesThatAreNotNumbers)
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  smu::StatBuffer<double> buffer(100);
  for (int i = 0; i < 100; ++i) {
    buffer.load(i % 3 == 1 ? nan : i);
  }
  ASSERT_TRUE(buffer.UpdateStats());
  EXPECT_TRUE(std::isnan(buffer.reportMean()));
  EXPECT_TRUE(std::isnan(buffer.reportStd()));
  EXPECT_EQ(0, buffer.reportMin());
  EXPECT_EQ(99, buffer.reportMax());
  // They sort after all of the 67 numbers.
  EXPECT_EQ((74 + 75) / 2.0, buffer.reportMedian());
  ASSERT_TRUE(buffer.UpdateDiffStats());
  EXPECT_TRUE(std::isnan(buffer.reportDiffMean()));
}

TEST(StatBuffer, ReportsStatsOfAConstantBuffer)
{
  smu::StatBuffer<double> buffer(3);
  buffer.load(2);
  buffer.load(4);
  ASSERT_TRUE(buffer.UpdateStats());
  const smu::StatBuffer<double> & constant = buffer;
  EXPECT_DOUBLE_EQ(3, constant.reportMean());
  EXPECT_DOUBLE_EQ(3, constant.reportRetainedStats().median);
  EXPECT_DOUBLE_EQ(4, constant.reportPartialMean(1));
}

TEST(StatBuffer, HasADefaultSize)
{
  smu::StatBuffer<double> buffer;
  EXPECT_EQ(30, buffer.MaxSize());
  EXPECT_EQ(0, buffer.size());
}

TEST(StatBuffer, ReportsStatsOfOneElement)
{
  smu::StatBuffer<double> buffer(3);
  buffer.load(-2.5);
  ASSERT_TRUE(buffer.UpdateStats());
  EXPECT_EQ(-2.5, buffer.reportMean());
  EXPECT_EQ(-2.5, buffer.reportMedian());
  EXPECT_EQ(-2.5, buffer.reportMin());
  EXPECT_EQ(-2.5, buffer.reportMax());
  EXPECT_EQ(0, buffer.reportStd());
  EXPECT_EQ(0, buffer.reportVar());
  EXPECT_FALSE(buffer.UpdateDiffStats());
}

TEST(StatBuffer, OnlyChangesTheStatsWhenTheyAreUpdated)
{
  smu::StatBuffer<double> buffer(3);
  buffer.load(1);
  buffer.load(3);
  ASSERT_TRUE(buffer.UpdateStats());
  ASSERT_TRUE(buffer.UpdateDiffStats());

  buffer.load(20);
  EXPECT_EQ(2, buffer.reportMean());
  EXPECT_EQ(2, buffer.reportDiffMean());

  // Each of these only updates its own stats.
  ASSERT_TRUE(buffer.UpdateStats());
  EXPECT_EQ(8, buffer.reportMean());
  EXPECT_EQ(2, buffer.reportDiffMean());
  ASSERT_TRUE(buffer.UpdateDiffStats());
  EXPECT_EQ(9.5, buffer.reportDiffMean());
  EXPECT_EQ(8, buffer.reportMean());

  // There is nothing to calculate them from, so it keeps the last ones.
  buffer.clear();
  EXPECT_FALSE(buffer.UpdateStats());
  EXPECT_FALSE(buffer.UpdateDiffStats());
  EXPECT_EQ(8, buffer.reportMean());
  EXPECT_EQ(9.5, buffer.reportDiffMean());
  EXPECT_EQ(0, buffer.reportPartialMean(3));
}

TEST(StatBuffer, KeepsTheOrderOfItsElements)
{
  smu::StatBuffer<double> buffer(4);
  for (const double value : {0, 9, 1, 7, 3}) {
    buffer.load(value);
  }
  ASSERT_TRUE(buffer.UpdateStats());
  ASSERT_TRUE(buffer.UpdateDiffStats());
  ExpectElements<double>({9, 1, 7, 3}, buffer);
}

TEST(StatBuffer, MovesAndAssignsBuffers)
{
  smu::StatBuffer<double> buffer(3);
  for (const double value : {100, 1, 2, 6}) {
    buffer.load(value);
  }
  ASSERT_TRUE(buffer.UpdateStats());

  smu::StatBuffer<double> assigned(1);
  assigned = buffer;
  EXPECT_EQ(3, assigned.reportMean());
  ExpectElements<double>({1, 2, 6}, assigned);

  smu::StatBuffer<double> moved(std::move(buffer));
  EXPECT_EQ(3, moved.reportMean());
  ExpectElements<double>({1, 2, 6}, moved);
  moved.load(10);
  ASSERT_TRUE(moved.UpdateStats());
  EXPECT_EQ(6, moved.reportMean());

  // The original can still be used safely.
  EXPECT_FALSE(buffer.UpdateStats());
  buffer.modifyBufferSize(2);
  buffer.load(5);
  ASSERT_TRUE(buffer.UpdateStats());
  EXPECT_EQ(5, buffer.reportMean());
}

TEST(StatBuffer, HandlesSizesWithNoRoom)
{
  smu::StatBuffer<double> buffer(0);
  buffer.load(1);
  EXPECT_EQ(0, buffer.size());
  EXPECT_FALSE(buffer.UpdateStats());
  EXPECT_FALSE(buffer.UpdateDiffStats());
  EXPECT_EQ(0, buffer.reportPartialMean(1));
}

/// Tests that StatBuffer matches a simple calculation for each type of number.
template<class T>
class StatBufferTypes : public testing::Test
{
protected:
  struct Expected
  {
    double mean;
    double min;
    double max;
    double median;
    double variance;
  };

  /// Rounds a number the same way that it is if it is converted to the type.
  static double Round(double value)
  {
    return std::is_integral<T>::value ? std::trunc(value) : value;
  }

  static Expected Calculate(std::vector<double> values)
  {
    const double count = static_cast<double>(values.size());
    double sum = 0;
    for (const double value : values) {
      sum += value;
    }
    Expected expected;
    expected.mean = Round(sum / count);
    double squares = 0;
    for (const double value : values) {
      squares += (value - expected.mean) * (value - expected.mean);
    }
    expected.variance = values.size() > 1 ? Round(squares / (count - 1)) : 0;

    std::sort(values.begin(), values.end());
    expected.min = values.front();
    expected.max = values.back();
    const size_t middle = values.size() / 2;
    expected.median = values.size() % 2 == 1 ? values[middle] :
      Round((values[middle - 1] + values[middle]) / 2);
    return expected;
  }

  static void ExpectNear(double expected, T actual)
  {
    EXPECT_NEAR(expected, static_cast<double>(actual), 1e-5 * (1 + std::abs(expected)));
  }
};

typedef testing::Types<double, float, int, int16_t, int64_t, uint8_t, uint32_t> NumberTypes;
TYPED_TEST_SUITE(StatBufferTypes, NumberTypes);

TYPED_TEST(StatBufferTypes, MatchesASimpleCalculation)
{
  RandomNumbers random;
  for (const int max_size : {1, 2, 3, 4, 7, 16, 33}) {
    SCOPED_TRACE(max_size);
    smu::StatBuffer<TypeParam> buffer(max_size);
    std::deque<double> loaded;
    for (int i = 0; i < 3 * max_size + 5; ++i) {
      SCOPED_TRACE(i);
      // These include many equal values, and enough large ones that their sum
      // doesn't fit in the small types. They are negative if they can be.
      int number = random(4) == 0 ? 100 : random(200);
      if (std::is_signed<TypeParam>::value) {
        number -= 100;
      }
      buffer.load(static_cast<TypeParam>(number));
      loaded.push_back(number);
      if (static_cast<int>(loaded.size()) > max_size) {
        loaded.pop_front();
      }

      const auto expected = this->Calculate({loaded.begin(), loaded.end()});
      ASSERT_TRUE(buffer.UpdateStats());
      this->ExpectNear(expected.mean, buffer.reportMean());
      this->ExpectNear(expected.min, buffer.reportMin());
      this->ExpectNear(expected.max, buffer.reportMax());
      this->ExpectNear(expected.median, buffer.reportMedian());
      // The variance might not fit in the smaller types.
      const double largest = static_cast<double>(std::numeric_limits<TypeParam>::max());
      this->ExpectNear(std::min(expected.variance, largest), buffer.reportVar());
      this->ExpectNear(this->Round(std::sqrt(expected.variance)), buffer.reportStd());

      const int count = 1 + random(max_size);
      const int used = std::min(count, static_cast<int>(loaded.size()));
      const auto partial = this->Calculate({loaded.end() - used, loaded.end()});
      this->ExpectNear(partial.mean, buffer.reportPartialMean(count));

      ASSERT_EQ(loaded.size() > 1, buffer.UpdateDiffStats());
      if (loaded.size() > 1 && std::is_signed<TypeParam>::value) {
        std::vector<double> differences;
        for (size_t j = 1; j < loaded.size(); ++j) {
          differences.push_back(loaded[j] - loaded[j - 1]);
        }
        const auto expected_diff = this->Calculate(differences);
        this->ExpectNear(expected_diff.mean, buffer.reportDiffMean());
        this->ExpectNear(expected_diff.min, buffer.reportDiffMin());
        this->ExpectNear(expected_diff.max, buffer.reportDiffMax());
        this->ExpectNear(expected_diff.median, buffer.reportDiffMedian());
      }
    }
  }
}
