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

#ifndef SWRI_CONSOLE_UTIL__PROGRESS_BAR_HPP_
#define SWRI_CONSOLE_UTIL__PROGRESS_BAR_HPP_

#include <sys/select.h>
#include <termios.h>

#include <chrono>
#include <cstdint>
#include <string>

#include <rclcpp/rclcpp.hpp>

namespace swri_console_util
{
class ProgressBar
{
public:
  ProgressBar();
  ~ProgressBar();

  /**
   * Sets the time to measure the elapsed time from.
   *
   * It can be from any type of clock, but simulated time is not supported.
   */
  void SetStartTime(const rclcpp::Time & start_time);
  void SetProgress(double percent_complete);
  void PrintTime();

  /**
   * Pauses or resumes if the space bar was pressed.
   *
   * If it is paused, this waits until the space bar is pressed again, the
   * standard input ends, or ROS is shut down.
   */
  void CheckForPause();
  signed char ReadCharFromStdin();

  /**
   * Formats a time, such as 01:02:03h.
   *
   * The number of days is limited to the largest int, which is about 5.9 million
   * years.
   */
  static std::string GetTimeString(double seconds);
  static std::string IntToString(int64_t i, int width = 0);

private:
  /// Returns true if there is something to read before the timeout.
  bool WaitForStdin(std::chrono::milliseconds timeout);
  void SetupTerminal();
  void RestoreTerminal();

  bool paused_;

  double percent_complete_;

  rclcpp::Clock clock_;
  rclcpp::Time start_time_;
  rclcpp::Duration paused_time_;

  bool restore_terminal_;
  termios orig_flags_;
  fd_set stdin_fdset_;
  int maxfd_;
};
}  // namespace swri_console_util

#endif  // SWRI_CONSOLE_UTIL__PROGRESS_BAR_HPP_
