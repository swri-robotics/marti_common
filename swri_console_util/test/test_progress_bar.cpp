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

#include <fcntl.h>
#include <stdlib.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

#include <chrono>
#include <cmath>
#include <cstddef>
#include <future>
#include <limits>
#include <string>
#include <thread>

#include <rclcpp/rclcpp.hpp>

#include "gtest/gtest.h"
#include "swri_console_util/progress_bar.hpp"

namespace
{
double ThreadCpuSeconds()
{
  timespec time = {};
  EXPECT_EQ(0, clock_gettime(CLOCK_THREAD_CPUTIME_ID, &time));
  return time.tv_sec + time.tv_nsec * 1e-9;
}

/// Replaces the standard input with a pseudo-terminal or a pipe.
class ProgressBarTest : public testing::Test
{
protected:
  void SetUp() override
  {
    rclcpp::init(0, nullptr);
    original_stdin_ = dup(STDIN_FILENO);

    keyboard_ = posix_openpt(O_RDWR | O_NOCTTY);
    ASSERT_GE(keyboard_, 0);
    ASSERT_EQ(0, grantpt(keyboard_));
    ASSERT_EQ(0, unlockpt(keyboard_));
    const char * name = ptsname(keyboard_);
    ASSERT_NE(nullptr, name);
    terminal_ = open(name, O_RDWR | O_NOCTTY);
    ASSERT_GE(terminal_, 0);

    int ends[2];
    ASSERT_EQ(0, pipe(ends));
    pipe_output_ = ends[0];
    pipe_input_ = ends[1];
  }

  void TearDown() override
  {
    if (original_stdin_ >= 0) {
      dup2(original_stdin_, STDIN_FILENO);
    }
    for (const int fd : {original_stdin_, keyboard_, terminal_, pipe_output_, pipe_input_}) {
      if (fd >= 0) {
        close(fd);
      }
    }
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
  }

  void SetStdin(int fd)
  {
    ASSERT_EQ(STDIN_FILENO, dup2(fd, STDIN_FILENO));
  }

  termios TerminalSettings() const
  {
    termios settings = {};
    EXPECT_EQ(0, tcgetattr(terminal_, &settings));
    return settings;
  }

  /// Returns false if it had to shut down ROS to make CheckForPause() return.
  static bool CheckForPauseReturns(swri_console_util::ProgressBar & bar)
  {
    auto result = std::async(std::launch::async, [&bar]() {bar.CheckForPause();});
    if (result.wait_for(std::chrono::seconds(5)) == std::future_status::ready) {
      return true;
    }
    rclcpp::shutdown();
    result.wait();
    return false;
  }

  int original_stdin_ = -1;
  int keyboard_ = -1;
  int terminal_ = -1;
  int pipe_output_ = -1;
  int pipe_input_ = -1;
};
}  // namespace

TEST_F(ProgressBarTest, AcceptsStartTimesFromAnyClock)
{
  for (const auto type : {RCL_SYSTEM_TIME, RCL_ROS_TIME, RCL_STEADY_TIME}) {
    swri_console_util::ProgressBar bar;
    bar.SetStartTime(rclcpp::Clock(type).now() - rclcpp::Duration::from_seconds(90.0));
    bar.SetProgress(0.5);

    testing::internal::CaptureStdout();
    EXPECT_NO_THROW(bar.PrintTime()) << type;
    const std::string output = testing::internal::GetCapturedStdout();
    EXPECT_NE(std::string::npos, output.find("Elapsed: 01:30m")) << type << output;
    EXPECT_NE(std::string::npos, output.find("Remaining: 01:30m")) << type << output;
  }
}

TEST_F(ProgressBarTest, WaitsWithoutUsingTheCpuWhilePaused)
{
  SetStdin(terminal_);
  swri_console_util::ProgressBar bar;
  ASSERT_EQ(1, write(keyboard_, " ", 1));
  std::thread resume([this]() {
      std::this_thread::sleep_for(std::chrono::seconds(1));
      EXPECT_EQ(1, write(keyboard_, " ", 1));
    });

  const auto start = std::chrono::steady_clock::now();
  const double start_cpu = ThreadCpuSeconds();
  bar.CheckForPause();
  const double cpu = ThreadCpuSeconds() - start_cpu;
  const std::chrono::duration<double> elapsed = std::chrono::steady_clock::now() - start;
  resume.join();

  EXPECT_GT(elapsed.count(), 0.5);
  EXPECT_LT(cpu, 0.2);
}

TEST_F(ProgressBarTest, HandlesKeysThatArriveTogether)
{
  SetStdin(terminal_);
  swri_console_util::ProgressBar bar;
  ASSERT_EQ(4, write(keyboard_, "a  b", 4));

  testing::internal::CaptureStdout();
  EXPECT_TRUE(CheckForPauseReturns(bar));
  const std::string output = testing::internal::GetCapturedStdout();
  const size_t paused = output.find("[PAUSED]");
  EXPECT_NE(std::string::npos, paused) << output;
  EXPECT_NE(std::string::npos, output.find("[RUNNING]", paused)) << output;
}

TEST_F(ProgressBarTest, ResumesAtTheEndOfTheInput)
{
  SetStdin(pipe_output_);
  swri_console_util::ProgressBar bar;
  ASSERT_EQ(1, write(pipe_input_, " ", 1));
  ASSERT_EQ(0, close(pipe_input_));
  pipe_input_ = -1;
  EXPECT_TRUE(CheckForPauseReturns(bar));
}

TEST_F(ProgressBarTest, StopsWaitingIfRosShutsDown)
{
  SetStdin(terminal_);
  swri_console_util::ProgressBar bar;
  ASSERT_EQ(1, write(keyboard_, " ", 1));
  auto result = std::async(std::launch::async, [&bar]() {bar.CheckForPause();});
  EXPECT_EQ(std::future_status::timeout, result.wait_for(std::chrono::milliseconds(300)));
  rclcpp::shutdown();
  EXPECT_EQ(std::future_status::ready, result.wait_for(std::chrono::seconds(5)));
}

TEST_F(ProgressBarTest, RestoresTheTerminal)
{
  SetStdin(terminal_);
  const termios original = TerminalSettings();
  ASSERT_NE(0u, original.c_lflag & ICANON);
  {
    swri_console_util::ProgressBar bar;
    EXPECT_EQ(0u, TerminalSettings().c_lflag & ICANON);
  }
  EXPECT_NE(0u, TerminalSettings().c_lflag & ICANON);
  EXPECT_EQ(original.c_cc[VMIN], TerminalSettings().c_cc[VMIN]);
}

TEST_F(ProgressBarTest, OnlyRestoresSettingsThatItRead)
{
  const termios original = TerminalSettings();
  {
    SetStdin(pipe_output_);
    swri_console_util::ProgressBar bar;
    // There were no settings to read from the pipe, so this must not change.
    SetStdin(terminal_);
  }
  EXPECT_EQ(original.c_iflag, TerminalSettings().c_iflag);
  EXPECT_EQ(original.c_oflag, TerminalSettings().c_oflag);
  EXPECT_EQ(original.c_lflag, TerminalSettings().c_lflag);
}

TEST(ProgressBar, FormatsTimes)
{
  using swri_console_util::ProgressBar;
  EXPECT_EQ("00s", ProgressBar::GetTimeString(0.0));
  EXPECT_EQ("59s", ProgressBar::GetTimeString(59.9));
  EXPECT_EQ("01:00m", ProgressBar::GetTimeString(60.0));
  EXPECT_EQ("01:00:01h", ProgressBar::GetTimeString(3601.0));
  EXPECT_EQ("01:02:03:04d", ProgressBar::GetTimeString(93784.0));
  EXPECT_EQ("2000000000:02:03:04d", ProgressBar::GetTimeString(2e9 * 86400.0 + 7384.0));
}

TEST(ProgressBar, LimitsTimesThatAreTooLong)
{
  using swri_console_util::ProgressBar;
  // The number of days doesn't fit in an integer.
  for (const double seconds : {2e14, 1e20, 1e300, std::numeric_limits<double>::infinity()}) {
    EXPECT_EQ("2147483647:00:00:00d", ProgressBar::GetTimeString(seconds)) << seconds;
    EXPECT_EQ("00s", ProgressBar::GetTimeString(-seconds)) << -seconds;
  }
  EXPECT_EQ("NaN", ProgressBar::GetTimeString(std::nan("")));
}
