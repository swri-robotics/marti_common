# swri_transform_util

`swri_transform_util` provides C++ and Python utilities and ROS 2 nodes for transforming between TF2 frames and geographic coordinate frames (WGS84, UTM, and local XY), as well as managing local XY origins.

Part of the [marti_common](https://github.com/swri-robotics/marti_common) repository.

## Installation

```bash
sudo apt-get install ros-${ROS_DISTRO}-swri-transform-util
```

## C++ Library

In `CMakeLists.txt`:

```cmake
find_package(swri_transform_util REQUIRED)
target_link_libraries(my_target PRIVATE swri_transform_util::swri_transform_util)
```

`swri_transform_util::Transform` extends the `tf2::Transform` model to support non-rectilinear transforms (such as WGS84 latitude/longitude and UTM). `swri_transform_util::TransformManager` wraps a `tf2_ros::Buffer` along with `LocalXyWgs84Util`, `Wgs84Transformer`, and `UtmTransformer` to look up transforms between TF frames and special frames (`wgs84`, `utm`, `local_xy`).

### Key Public Headers

- `swri_transform_util/transform.hpp`, `transformer.hpp`, `transform_manager.hpp`: `Transform`, `Transformer`, and `TransformManager`.
- `swri_transform_util/frames.hpp`: special frame constants (`_wgs84_frame`, `_utm_frame`, `_local_xy_frame`, `_tf_frame`).
- `swri_transform_util/local_xy_util.hpp`: `LocalXyWgs84Util`, `LocalXyFromWgs84`, `Wgs84FromLocalXy` (subscribes to `/local_xy_origin`).
  See [Local XY origin parameters](#local-xy-origin-parameters).
- `swri_transform_util/utm_util.hpp`, `utm_transformer.hpp`, `wgs84_transformer.hpp`: PROJ/GeographicLib-backed WGS84 and UTM conversions and transformers.
- `swri_transform_util/transform_util.hpp`, `earth_constants.hpp`, `tf2_util.hpp`: geodesy helpers (`GreatCircleDistance`, `GetBearing`, `GetMidpointLatLon`), heading/yaw conversion, covariance helpers, and `tf2` quaternion helpers.
- `swri_transform_util/georeference.hpp`: `GeoReference` loader for YAML `.geo` image georeferencing files.

### Local XY Origin Parameters

`LocalXyWgs84Util` declares these parameters on the node it is given, unless the node already has them. This includes every node that uses a `TransformManager`. A node that declares them itself must do so first. They are read when an origin arrives on `/local_xy_origin`.

- `local_xy_frame` (`string`, default `"map"`): local XY frame ID to use when the origin message has an empty frame ID, as in some older bag files.
- `local_xy_ignore_reference_angle` (`bool`, default `false`): point the local X axis east, whatever the orientation in the origin message.

## Python Package

- `swri_transform_util.origin_manager`: `OriginManager` (publishes `/local_xy_origin`, `/diagnostics`, and identity TF) and position validation helpers.
- `swri_transform_util.wgs84_transformer`: `Wgs84Transformer` (`wgs84_to_local_xy`, `local_xy_to_wgs84`) and `yaw_from_quaternion`.

## Nodes and Tools

### `initialize_origin.py`

Python node (`ros2 run swri_transform_util initialize_origin.py`) that initializes and publishes the local XY origin. An example launch file is provided in `launch/initialize_origin.launch`.

- **Subscribed topics:** `gps` (`gps_msgs/msg/GPSFix`, configurable via `local_xy_gpsfix_topic`), `gnss_fix` (`gps_msgs/msg/GNSSFix`, configurable via `local_xy_gnssfix_topic`), `fix` (`sensor_msgs/msg/NavSatFix`, configurable via `local_xy_navsatfix_topic`).
- **Published topics:** `/local_xy_origin` (`geometry_msgs/msg/PoseStamped`, transient local), `/diagnostics` (`diagnostic_msgs/msg/DiagnosticArray`), and an identity TF (`<local_xy_frame>__identity` -> `<local_xy_frame>`).
- **Parameters:**
  - `local_xy_frame` (`string`, default `"map"`): target local XY frame ID.
  - `local_xy_origin` (`string`, default `"auto"`): `"auto"` to initialize from the first valid GPS fix, or the name of a preset in `local_xy_origins`.
  - `local_xy_gpsfix_topic` (`string`, default `"gps"`): `GPSFix` input topic.
  - `local_xy_gnssfix_topic` (`string`, default `"gnss_fix"`): `GNSSFix` input topic.
  - `local_xy_navsatfix_topic` (`string`, default `"fix"`): `NavSatFix` input topic.
  - `local_xy_use_gpsfix_track` (`bool`, default `false`): use the track of the `GPSFix`, or the course over ground of the `GNSSFix`, as origin heading.
  - `local_xy_origins`: either a `[lat, lon, alt, heading]` list or a YAML string of named origin dicts. Required unless `local_xy_origin` is `"auto"`; the node exits with an error if it is missing or invalid.
  - `local_xy_max_origin_distance` (`double`, default `10000.0`): maximum distance in meters from a valid fix when checking origin consistency.

### Composable Nodes (`libswri_transform_util_nodes.so`)

| Component / Default Node Name | Subscribed Topics | Published Topics | Parameters (defaults) |
| :--- | :--- | :--- | :--- |
| `swri_transform_util::DynamicTransformPublisher` (`dynamic_transform_publisher`) | — | `/tf` | `parent_frame` (`""`), `child_frame` (`""`), `rate` (`50.0`), `stamp_offset` (`1.0`), `x`/`y`/`z` (`0.0`), `roll`/`pitch`/`yaw` (`0.0`) |
| `swri_transform_util::GpsTransformPublisher` (`gps_transform_publisher`) | `gps` (`gps_msgs/msg/GPSFix`), `gnss_fix` (`gps_msgs/msg/GNSSFix`), `/tf`, `/local_xy_origin` | `/tf` | `parent_frame_id` (`"map"`), `child_frame_id` (`"base_link"`) |
| `swri_transform_util::ObstacleTransformer` (`obstacle_transformer`) | `object_array` (`marti_nav_msgs/msg/ObstacleArray`), `/tf`, `/local_xy_origin` | `viz_array` (`marti_nav_msgs/msg/ObstacleArray`) | `output_frame` (`"/wgs84"`) |

`GNSSFix` needs `gps_msgs` 4.1.0 or newer when this package is built. `GpsTransformPublisher` ignores `GPSFix` messages while it receives `GNSSFix` messages with a position, and uses them again 3 seconds after those stop.

If a `GPSFix` or `GNSSFix` has a position but its direction of travel or altitude is NaN, `GpsTransformPublisher` uses the last known value, or a yaw or altitude of 0 if there is none yet.

`GpsTransformPublisher` and `ObstacleTransformer` also have the [local XY origin parameters](#local-xy-origin-parameters), which they declare when their first input message arrives. Set them when starting the node.

### `lat_lon_tf_echo`

Command-line utility that subscribes to `/tf`, `/tf_static`, and `/local_xy_origin` and prints the latitude, longitude, and heading of `target_frame_id` relative to `fixed_frame_id` at 1 Hz:

```bash
ros2 run swri_transform_util lat_lon_tf_echo <fixed_frame_id> <target_frame_id>
```
