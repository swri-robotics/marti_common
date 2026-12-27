# swri_route_util

`swri_route_util` provides C++ utilities and a visualization node for working with routes and obstacles defined in `marti_nav_msgs`.

Part of the [marti_common](https://github.com/swri-robotics/marti_common) repository.

## Installation

```bash
sudo apt-get install ros-${ROS_DISTRO}-swri-route-util
```

## C++ Library

In `CMakeLists.txt`:

```cmake
find_package(swri_route_util REQUIRED)
target_link_libraries(my_target PRIVATE swri_route_util::swri_route_util)
```

### Public Headers

- `swri_route_util/route.hpp`: `Route` wrapper around `marti_nav_msgs::msg::Route` with property maps and indexed point lookup.
- `swri_route_util/route_point.hpp`: `RoutePoint` wrapper with `tf2`/`geometry_msgs` accessors, stop-point metadata, and generic properties.
- `swri_route_util/util.hpp`: route transforms, 2D projection, orientation filling, point-to-route projection, position normalization/interpolation, route distance calculation, and subroute extraction.
- `swri_route_util/route_speeds.hpp`: curvature-based (`speedsForCurvature`) and obstacle-based (`speedsForObstacles`, `generateObstacleData`) speed profile helpers.
- `swri_route_util/visualization.hpp`: RViz `Marker` / `MarkerArray` generators for route speeds and obstacles (`markerForRouteSpeeds`, `markerArrayForObstacles`).

## Nodes

### `obstacle_marker_node` (`swri_route_util::ObstacleMarkerNode`)

Available both as a standalone executable (`ros2 run swri_route_util obstacle_marker_node`) and as an `rclcpp_components` plugin. Converts `marti_nav_msgs/msg/ObstacleArray` messages into RViz markers.

- **Subscribed topics:** `obstacles` (`marti_nav_msgs/msg/ObstacleArray`)
- **Published topics:** `obstacle_markers` (`visualization_msgs/msg/MarkerArray`)
- **Parameters:**
  - `marker_namespace` (`string`, default `"obstacles"`): namespace for published markers.
  - `line_width` (`double`, default `0.1`): outline width in meters.
  - `color` (`double[4]`, default `[1.0, 0.0, 0.0, 1.0]`): RGBA marker color.
