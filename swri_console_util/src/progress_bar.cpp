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

#include "swri_console_util/progress_bar.hpp"

#include <sys/time.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <iomanip>
#include <limits>
#include <sstream>

namespace swri_console_util
{
namespace
{
/// How often to check if ROS has shut down while waiting to be resumed.
constexpr std::chrono::milliseconds kPausedTimeout(100);

/// The longest time that can be shown, because the number of days is an int.
constexpr double kMaxSeconds = std::numeric_limits<int>::max() * 86400.0;
}  // namespace

ProgressBar::ProgressBar()
: paused_(false),
  percent_complete_(0),
  start_time_(clock_.now()),
  paused_time_(std::chrono::nanoseconds::zero()),
  restore_terminal_(false)
{
  SetupTerminal();
}

ProgressBar::~ProgressBar()
{
  RestoreTerminal();
}

void ProgressBar::SetStartTime(const rclcpp::Time & start_time)
{
  // Times from different types of clocks can't be compared.
  if (start_time.get_clock_type() != clock_.get_clock_type()) {
    clock_ = rclcpp::Clock(start_time.get_clock_type());
  }
  start_time_ = start_time;
}

void ProgressBar::SetProgress(double percent_complete)
{
  percent_complete_ = percent_complete;
}

void ProgressBar::PrintTime()
{
  rclcpp::Time current_time = clock_.now();
  rclcpp::Duration elapsed = (current_time - start_time_) - paused_time_;

  if (percent_complete_ > 0) {
    rclcpp::Duration time_left =
      (elapsed * (1.0 / percent_complete_)) - elapsed;

    if (paused_) {
      printf(
        "\r [PAUSED]  %.2f%% Complete,   Elapsed: %s   Estimated Remaining: %s  \r",
        percent_complete_ * 100.0,
        GetTimeString(elapsed.seconds()).c_str(),
        GetTimeString(time_left.seconds()).c_str());
    } else {
      printf(
        "\r [RUNNING] %.2f%% Complete,   Elapsed: %s   Estimated Remaining: %s  \r",
        percent_complete_ * 100.0,
        GetTimeString(elapsed.seconds()).c_str(),
        GetTimeString(time_left.seconds()).c_str());
    }
  } else {
    if (paused_) {
      printf(
        "\r [PAUSED]  %.2f%% Complete,   Elapsed: %s                                   \r",
        percent_complete_ * 100.0,
        GetTimeString(elapsed.seconds()).c_str());
    } else {
      printf(
        "\r [RUNNING] %.2f%% Complete,   Elapsed: %s                                   \r",
        percent_complete_ * 100.0,
        GetTimeString(elapsed.seconds()).c_str());
    }
  }

  fflush(stdout);
}

void ProgressBar::CheckForPause()
{
  rclcpp::Time start_pause = clock_.now();

  // Handle all of the available input, and wait for more while it is paused.
  while (rclcpp::ok()) {
    if (!WaitForStdin(paused_ ? kPausedTimeout : std::chrono::milliseconds(0))) {
      if (paused_) {
        continue;
      }
      break;
    }

    char key = 0;
    if (read(fileno(stdin), &key, 1) != 1) {
      // This is the end of the input, so nothing else could resume it.
      paused_ = false;
      break;
    }

    if (key == ' ') {
      paused_ = !paused_;
      if (paused_) {
        PrintTime();
      }
    }
  }

  paused_time_ = paused_time_ + (clock_.now() - start_pause);

  PrintTime();
}

signed char ProgressBar::ReadCharFromStdin()
{
  // This doesn't use getc(), because select() can't see what it has buffered.
  char key = 0;
  if (!WaitForStdin(std::chrono::milliseconds(0)) || read(fileno(stdin), &key, 1) != 1) {
    return static_cast<signed char>(EOF);
  }

  return static_cast<signed char>(key);
}

bool ProgressBar::WaitForStdin(std::chrono::milliseconds timeout)
{
  fd_set testfd = stdin_fdset_;

  timeval tv;
  tv.tv_sec = timeout.count() / 1000;
  tv.tv_usec = (timeout.count() % 1000) * 1000;

  return select(maxfd_, &testfd, NULL, NULL, &tv) > 0;
}

void ProgressBar::SetupTerminal()
{
  const int fd = fileno(stdin);

  FD_ZERO(&stdin_fdset_);
  FD_SET(fd, &stdin_fdset_);
  maxfd_ = fd + 1;

  // This fails if the standard input is not a terminal.
  restore_terminal_ = tcgetattr(fd, &orig_flags_) == 0;
  if (!restore_terminal_) {
    return;
  }

  termios flags = orig_flags_;
  flags.c_lflag &= ~ICANON;        // set raw (unset canonical modes)
  flags.c_cc[VMIN] = 0;            // i.e. min 1 char for blocking, 0 chars for
                                   // non-blocking
  flags.c_cc[VTIME] = 0;           // block if waiting for char
  tcsetattr(fd, TCSANOW, &flags);
}

void ProgressBar::RestoreTerminal()
{
  if (restore_terminal_) {
    tcsetattr(fileno(stdin), TCSANOW, &orig_flags_);
  }
}

std::string ProgressBar::GetTimeString(double seconds)
{
  if (std::isnan(seconds)) {
    return "NaN";
  }
  seconds = std::clamp(seconds, -kMaxSeconds, kMaxSeconds);

  int days = static_cast<int>(seconds / 86400.0);
  seconds -= days * 86400.0;

  int hours = static_cast<int>(seconds / 3600.0);
  seconds -= hours * 3600.0;

  int minutes = static_cast<int>(seconds / 60.0);
  seconds -= minutes * 60.0;

  std::string time;
  std::string unit;
  if (days > 0) {
    time += IntToString(days, 2) + ":";
    unit = "d";
  }

  if (hours > 0 || !time.empty()) {
    if (time.empty()) {
      unit = "h";
    }

    time += IntToString(hours, 2) + ":";
  }

  if (minutes > 0 || !time.empty()) {
    if (time.empty()) {
      unit = "m";
    }

    time += IntToString(minutes, 2) + ":";
  }

  if (time.empty()) {
    unit = "s";
  }

  time += IntToString(seconds, 2) + unit;

  return time;
}

std::string ProgressBar::IntToString(int64_t i, int width)
{
  std::stringstream ss;
  std::string s;
  ss << std::setfill('0');
  ss << std::setw(width);
  ss << i;
  s = ss.str();
  return s;
}
}  // namespace swri_console_util
