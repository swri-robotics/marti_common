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

#ifndef SWRI_MATH_UTIL__STAT_BUFFER_HPP_
#define SWRI_MATH_UTIL__STAT_BUFFER_HPP_

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <type_traits>
#include <vector>

#include "swri_math_util/generic_ring_buffer.hpp"

namespace swri_math_util
{
/**
 * A ring buffer of numbers that calculates statistics of its elements, and of the
 * differences between consecutive elements.
 *
 * The statistics are only calculated by UpdateStats() and UpdateDiffStats(). They
 * are 0 until then. If the elements are integers, so are the statistics, and a
 * variance or standard deviation that doesn't fit is the largest number that does.
 */
template<class T>
class StatBuffer : public GenRingBuffer<T>
{
public:
  struct StatPack
  {
    T mean = T();
    T min = T();
    T max = T();
    T median = T();
    T std = T();
    T variance = T();
  };

  StatBuffer()
  : StatBuffer(30) {}

  explicit StatBuffer(int max_size)
  : GenRingBuffer<T>(max_size) {}

  void modifyBufferSize(int max_size)
  {
    this->ResizeBuffer(max_size);
  }

  /// Returns false, and keeps the last statistics, if the buffer is empty.
  bool UpdateStats()
  {
    CopyElements();
    if (values_.empty()) {
      return false;
    }

    stats_ = CalculateStats();
    return true;
  }

  /// Returns false, and keeps the last statistics, without at least two elements.
  bool UpdateDiffStats()
  {
    if (this->size() < 2) {
      return false;
    }

    CopyElements();
    for (size_t i = 0; i + 1 < values_.size(); ++i) {
      values_[i] = static_cast<T>(Sum(values_[i + 1]) - Sum(values_[i]));
    }
    values_.pop_back();
    diff_stats_ = CalculateStats();
    return true;
  }

  T reportDiffMean() const {return diff_stats_.mean;}
  T reportDiffMedian() const {return diff_stats_.median;}
  T reportDiffMin() const {return diff_stats_.min;}
  T reportDiffMax() const {return diff_stats_.max;}

  T reportMean() const {return stats_.mean;}
  T reportMedian() const {return stats_.median;}
  T reportMin() const {return stats_.min;}
  T reportMax() const {return stats_.max;}
  T reportStd() const {return stats_.std;}
  T reportVar() const {return stats_.variance;}
  StatPack reportRetainedStats() const {return stats_;}

  /// Calculates the mean of the newest elements, or returns 0 if there are none.
  T reportPartialMean(int count) const
  {
    count = std::min(count, this->size());
    if (count <= 0) {
      return T();
    }

    Sum sum = 0;
    for (int i = 0; i < count; ++i) {
      sum += *this->getTail(i);
    }
    return static_cast<T>(sum / static_cast<Sum>(count));
  }

private:
  /// Sums of integers use 64 bits, so that they don't overflow.
  using Sum = std::conditional_t<
    std::is_integral_v<T>,
    std::conditional_t<std::is_unsigned_v<T>, uint64_t, int64_t>, T>;

  /// The sum of the squares of integers might not fit in 64 bits.
  using Squares = std::conditional_t<std::is_integral_v<T>, double, T>;

  /// Converts a positive number, limiting it to the largest one if it doesn't fit.
  static T Limit(Squares value)
  {
    if constexpr (std::is_integral_v<T>) {
      if (value >= static_cast<Squares>(std::numeric_limits<T>::max())) {
        return std::numeric_limits<T>::max();
      }
    }
    return static_cast<T>(value);
  }

  /// Copies the elements to values_, from the oldest to the newest.
  void CopyElements()
  {
    const int size = this->size();
    values_.resize(size);
    for (int i = 0; i < size; ++i) {
      values_[i] = *GenRingBuffer<T>::get(i);
    }
  }

  /// Calculates the statistics of values_, which must not be empty. This changes
  /// the order of the values.
  StatPack CalculateStats()
  {
    const size_t count = values_.size();
    StatPack stats;

    Sum sum = 0;
    T min = values_[0];
    T max = values_[0];
    for (const T value : values_) {
      sum += value;
      min = value < min ? value : min;
      max = value > max ? value : max;
    }
    const Sum mean = sum / static_cast<Sum>(count);
    stats.mean = static_cast<T>(mean);
    stats.min = min;
    stats.max = max;

    if (count > 1) {
      Squares squares = 0;
      for (const T value : values_) {
        // This can't be negative, because Sum could be unsigned.
        const Sum number = value;
        const Squares difference =
          static_cast<Squares>(number > mean ? number - mean : mean - number);
        squares += difference * difference;
      }
      const Squares variance = squares / static_cast<Squares>(count - 1);
      stats.variance = Limit(variance);
      stats.std = Limit(std::sqrt(variance));
    }

    if constexpr (std::is_floating_point_v<T>) {
      if (std::isnan(sum)) {
        // Sorting needs a consistent order, so NaN is larger than any number.
        // This is slower, so only do it if one of the values could be NaN.
        stats.median = CalculateMedian(
          [](T a, T b) {return a < b || (std::isnan(b) && !std::isnan(a));});
        return stats;
      }
    }
    stats.median = CalculateMedian([](T a, T b) {return a < b;});
    return stats;
  }

  /// Calculates the median of values_ by partly sorting them.
  template<class Compare>
  T CalculateMedian(Compare less)
  {
    const auto middle = values_.begin() + values_.size() / 2;
    std::nth_element(values_.begin(), middle, values_.end(), less);
    if (values_.size() % 2 == 1) {
      return *middle;
    }
    // The other middle value is the largest one in the lower half.
    const T lower = *std::max_element(values_.begin(), middle, less);
    return static_cast<T>((static_cast<Sum>(lower) + static_cast<Sum>(*middle)) / 2);
  }

  StatPack stats_;
  StatPack diff_stats_;
  /// This is kept so that updating the statistics doesn't allocate it every time.
  std::vector<T> values_;
};
}  // namespace swri_math_util

#endif  // SWRI_MATH_UTIL__STAT_BUFFER_HPP_
