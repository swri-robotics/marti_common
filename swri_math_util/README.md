# swri_math_util

`swri_math_util` is a C++ library providing math, statistics, interpolation, and RANSAC utilities.

Part of the [marti_common](https://github.com/swri-robotics/marti_common) repository.

## Installation

```bash
sudo apt-get install ros-${ROS_DISTRO}-swri-math-util
```

## Usage

In `CMakeLists.txt`:

```cmake
find_package(swri_math_util REQUIRED)
target_link_libraries(my_target PRIVATE swri_math_util::swri_math_util)
```

### Public Headers

- `swri_math_util/constants.hpp`: mathematical and unit-conversion constants (`_pi`, `_2pi`, `_half_pi`, `_deg_2_rad`, `_rad_2_deg`, `_kph_to_mps`, `_mps_to_mph`, `_feet_to_meters`, `_yards_to_meters`).
- `swri_math_util/math_util.hpp`: rounding, tolerance comparison, and angle unwrapping (`Round`, `ToNearest`, `UpToNearest`, `IsNear`, `unWrapAngle`).
- `swri_math_util/trig_util.hpp`: angle conversion and wrapping (`WrapRadians`, `ToRadians`, `ToDegrees`).
- `swri_math_util/random.hpp`: thread-safe `RandomGenerator` (`std::mt19937`) and `GetUniformRandomSample`.
- `swri_math_util/interpolation_1d.hpp`: `Interpolation1D` (zero-order hold and linear 1D interpolation, with support for loading lookup tables from ROS 2 parameters via `rclcpp::Node`).
- `swri_math_util/ransac.hpp`: header-only `Ransac<Model>` and `RansacBatch<Model>` templates.
- `swri_math_util/generic_ring_buffer.hpp`: header-only `GenRingBuffer<T>`.
- `swri_math_util/stat_buffer.hpp`: header-only `StatBuffer<T>` ring buffer with mean, median, min, max, variance, standard deviation, and difference statistics.
