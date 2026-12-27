# swri_console_util

`swri_console_util` provides a C++ terminal progress bar utility for ROS 2 command-line tools.

Part of the [marti_common](https://github.com/swri-robotics/marti_common) repository.

## Installation

```bash
sudo apt-get install ros-${ROS_DISTRO}-swri-console-util
```

## Usage

In `CMakeLists.txt`:

```cmake
find_package(swri_console_util REQUIRED)
target_link_libraries(my_target PRIVATE swri_console_util::swri_console_util)
```

### Public Header

- `swri_console_util/progress_bar.hpp`: defines `swri_console_util::ProgressBar`, which renders a console progress bar with elapsed and estimated remaining time and supports non-blocking keyboard pause/resume (`termios`/`select`), along with `GetTimeString` and `IntToString` helpers.
