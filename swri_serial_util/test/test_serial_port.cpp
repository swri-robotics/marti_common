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
#include <unistd.h>

#include <cstdint>
#include <initializer_list>
#include <string>
#include <type_traits>
#include <vector>

#include "gtest/gtest.h"
#include "swri_serial_util/serial_port.hpp"

namespace
{
/// Uses a pseudo-terminal in place of a serial port.
class SerialPortTest : public testing::Test
{
protected:
  void SetUp() override
  {
    controller_ = posix_openpt(O_RDWR | O_NOCTTY);
    ASSERT_GE(controller_, 0);
    ASSERT_EQ(0, grantpt(controller_));
    ASSERT_EQ(0, unlockpt(controller_));
    const char * name = ptsname(controller_);
    ASSERT_NE(nullptr, name);
    device_ = name;
    // This keeps the settings from being reset when the port is closed.
    terminal_ = open(name, O_RDWR | O_NOCTTY);
    ASSERT_GE(terminal_, 0);
  }

  void TearDown() override
  {
    if (terminal_ >= 0) {
      close(terminal_);
    }
    if (controller_ >= 0) {
      close(controller_);
    }
  }

  termios Settings() const
  {
    termios settings = {};
    EXPECT_EQ(0, tcgetattr(terminal_, &settings));
    return settings;
  }

  int controller_ = -1;
  int terminal_ = -1;
  std::string device_;
};
}  // namespace

TEST_F(SerialPortTest, EnablesFlowControl)
{
  ASSERT_EQ(0u, Settings().c_cflag & CRTSCTS);

  swri_serial_util::SerialConfig config;
  config.flow_control = true;
  swri_serial_util::SerialPort port;
  ASSERT_TRUE(port.Open(device_, config)) << port.ErrorMsg();

  EXPECT_NE(0u, Settings().c_cflag & CRTSCTS);
  EXPECT_EQ(0u, Settings().c_iflag & (IXON | IXOFF));
}

TEST_F(SerialPortTest, DisablesFlowControl)
{
  // Another program could have left it enabled.
  termios settings = Settings();
  settings.c_cflag |= CRTSCTS;
  settings.c_iflag |= IXON | IXOFF;
  ASSERT_EQ(0, tcsetattr(terminal_, TCSANOW, &settings));
  ASSERT_NE(0u, Settings().c_cflag & CRTSCTS);
  ASSERT_NE(0u, Settings().c_iflag & IXOFF);

  swri_serial_util::SerialPort port;
  ASSERT_TRUE(port.Open(device_)) << port.ErrorMsg();

  EXPECT_EQ(0u, Settings().c_cflag & CRTSCTS);
  EXPECT_EQ(0u, Settings().c_iflag & (IXON | IXOFF));
}

TEST_F(SerialPortTest, ReadsAllOfTheAvailableBytes)
{
  swri_serial_util::SerialPort port;
  ASSERT_TRUE(port.Open(device_)) << port.ErrorMsg();
  ASSERT_EQ(3, write(controller_, "abc", 3));

  std::vector<uint8_t> output = {'-'};
  EXPECT_EQ(swri_serial_util::SerialPort::SUCCESS, port.ReadBytes(output, 0, 1000));
  EXPECT_EQ((std::vector<uint8_t>{'-', 'a', 'b', 'c'}), output);
}

TEST_F(SerialPortTest, ReportsAnErrorIfTheDeviceIsDisconnected)
{
  swri_serial_util::SerialPort port;
  ASSERT_TRUE(port.Open(device_)) << port.ErrorMsg();
  ASSERT_EQ(0, close(controller_));
  controller_ = -1;

  // 0 reads all of the available bytes.
  for (const size_t max_bytes : {0, 10}) {
    SCOPED_TRACE(max_bytes);
    port.error_msg_.clear();
    std::vector<uint8_t> output = {'-'};
    EXPECT_EQ(swri_serial_util::SerialPort::ERROR, port.ReadBytes(output, max_bytes, 1000));
    EXPECT_NE("", port.ErrorMsg());
    EXPECT_EQ(std::vector<uint8_t>{'-'}, output);
  }
}

TEST_F(SerialPortTest, SetsTheBaudRate)
{
  // The last ones don't have constants on macOS.
  for (const int32_t baud : {9600, 115200, 230400, 460800, 921600, 4000000}) {
    SCOPED_TRACE(baud);
    swri_serial_util::SerialConfig config;
    config.baud = baud;
    swri_serial_util::SerialPort port;
    ASSERT_TRUE(port.Open(device_, config)) << port.ErrorMsg();

    // The speeds in the settings aren't always the same as the baud rates.
    termios expected = {};
    ASSERT_EQ(0, cfsetspeed(&expected, baud));
    const termios settings = Settings();
    EXPECT_EQ(cfgetospeed(&expected), cfgetospeed(&settings));
    EXPECT_EQ(cfgetispeed(&expected), cfgetispeed(&settings));
  }
}

TEST_F(SerialPortTest, RejectsAnInvalidBaudRate)
{
  swri_serial_util::SerialConfig config;
  config.baud = 12345;
  swri_serial_util::SerialPort port;
  EXPECT_FALSE(port.Open(device_, config));
  EXPECT_NE("", port.ErrorMsg());
}

TEST(SerialPort, ReportsAnErrorIfTheSizeIsNotAvailable)
{
  // This is always ready to read, but doesn't support getting the number of bytes.
  swri_serial_util::SerialPort port;
  port.fd_ = open("/dev/null", O_RDONLY);
  ASSERT_GE(port.fd_, 0);

  std::vector<uint8_t> output = {'-'};
  EXPECT_EQ(swri_serial_util::SerialPort::ERROR, port.ReadBytes(output, 0, 1000));
  EXPECT_NE("", port.ErrorMsg());
  EXPECT_EQ(std::vector<uint8_t>{'-'}, output);
}

TEST(SerialPort, OwnsTheFileDescriptor)
{
  // A copy would close the same file descriptor again.
  EXPECT_FALSE(std::is_copy_constructible<swri_serial_util::SerialPort>::value);
  EXPECT_FALSE(std::is_copy_assignable<swri_serial_util::SerialPort>::value);
  EXPECT_TRUE(std::has_virtual_destructor<swri_serial_util::SerialPort>::value);
}
