# swri_dbw_interface

`swri_dbw_interface` defines common ROS 2 topic conventions and shared string constants for drive-by-wire (DBW) vehicle interfaces.

Part of the [marti_common](https://github.com/swri-robotics/marti_common) repository.

## Installation

```bash
sudo apt-get install ros-${ROS_DISTRO}-swri-dbw-interface
```

## Interface Specification

The full topic specification — covering `/vehicle_interface/*` conventions for steering, throttle, brake, speed, robotic mode, transmission, ignition/engine, turn signals, e-stop, buttons, and health status — is in [doc/package.md](doc/package.md).

## C++ Constants

`swri_dbw_interface` exports a header-only CMake target with shared state string constants in `swri_dbw_interface/device_states.hpp`:

```cmake
find_package(swri_dbw_interface REQUIRED)
target_link_libraries(my_target PRIVATE swri_dbw_interface::swri_dbw_interface)
```

Defined constants (in namespace `swri_dbw_interface`):

- **Transmission:** `TRANSMISSION_PARK` (`"park"`), `TRANSMISSION_DRIVE` (`"drive"`), `TRANSMISSION_DRIVE_LOW` (`"drive_low"`), `TRANSMISSION_REVERSE` (`"reverse"`), `TRANSMISSION_NEUTRAL` (`"neutral"`), `TRANSMISSION_SHIFTING` (`"shifting"`), `TRANSMISSION_UNKNOWN` (`"unknown"`).
- **Turn signals:** `TURN_SIGNAL_NONE` (`"none"`), `TURN_SIGNAL_LEFT` (`"left"`), `TURN_SIGNAL_RIGHT` (`"right"`), `TURN_SIGNAL_HAZARD` (`"hazard"`).
