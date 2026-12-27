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

#ifndef LOG_UTIL_HPP_
#define LOG_UTIL_HPP_

// Helpers for the warnings logged when a transform lookup fails.  Those can
// come once per lookup, many times a frame, and quote frame IDs from
// messages, which can be megabytes: a fuzzed one grew mapviz's log 13 MB a
// second.  So they are throttled and the text they quote is shortened.

#include <cstddef>
#include <string>

#include <rclcpp/clock.hpp>

namespace swri_transform_util
{
/// The least time between two of the same lookup warning, in milliseconds.
constexpr int kLookupLogThrottleMs = 1000;

/// The clock lookup warnings are throttled by: a steady one, so a paused
/// simulation clock can't silence them for good.
inline rclcpp::Clock & LookupLogClock()
{
  static rclcpp::Clock clock(RCL_STEADY_TIME);
  return clock;
}

/// ``text`` cut to ``max_length`` bytes, at a UTF-8 character boundary, with
/// its length noted when it is longer.
inline std::string LogText(const std::string & text, size_t max_length = 200)
{
  if (text.size() <= max_length) {
    return text;
  }
  size_t end = max_length;
  while (end > 0 && (static_cast<unsigned char>(text[end]) & 0xC0) == 0x80) {
    end--;
  }
  return text.substr(0, end) + "... (" + std::to_string(text.size()) + " bytes)";
}
}  // namespace swri_transform_util

#endif  // LOG_UTIL_HPP_
