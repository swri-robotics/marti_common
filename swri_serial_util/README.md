# swri_serial_util

`swri_serial_util` is a C++ POSIX/`termios` serial port wrapper library with no ROS runtime dependencies.

Part of the [marti_common](https://github.com/swri-robotics/marti_common) repository.

## Installation

```bash
sudo apt-get install ros-${ROS_DISTRO}-swri-serial-util
```

It also builds from source on macOS. Open the `/dev/cu.*` device of a serial port there, because
opening its `/dev/tty.*` device waits until the other side signals that it's connected.

## Usage

In `CMakeLists.txt`:

```cmake
find_package(swri_serial_util REQUIRED)
target_link_libraries(my_target PRIVATE swri_serial_util::swri_serial_util)
```

### Public Header

- `swri_serial_util/serial_port.hpp`: defines `swri_serial_util::SerialConfig` (baud rate, data/stop bits, parity, hardware (RTS/CTS) flow control, low-latency mode, writable flag) and `swri_serial_util::SerialPort` (`Open`, `Close`, `ReadBytes`, `Write`, `ErrorMsg`).
