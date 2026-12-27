# swri_geometry_util

`swri_geometry_util` is a C++ library providing geometry routines for lines, planes, polygons, and cubic splines with `tf2`, OpenCV, and GEOS types.

Part of the [marti_common](https://github.com/swri-robotics/marti_common) repository.

## Installation

```bash
sudo apt-get install ros-${ROS_DISTRO}-swri-geometry-util
```

## Usage

In `CMakeLists.txt`:

```cmake
find_package(swri_geometry_util REQUIRED)
target_link_libraries(my_target PRIVATE swri_geometry_util::swri_geometry_util)
```

### Public Headers

- `swri_geometry_util/cubic_spline.hpp`: `CubicSplineInterpolation` overloads for `cv::Vec2d` and `tf2::Vector3`.
- `swri_geometry_util/geometry_util.hpp`: plane distance and projection (`DistanceFromPlane`, `ProjectPointToPlane`), line-segment distance and projection (`DistanceFromLineSegment`, `ProjectToLineSegment`), polygon containment and distance (`PointInPolygon`, `DistanceFromPolygon`), and `ClosestPointToLines`.
- `swri_geometry_util/intersection.hpp`: line and segment intersection (`LineIntersection`, `LineSegmentIntersection`, `PointOnLineSegment`, `LineSegmentIntersectsPolygon`) and GEOS-backed polygon intersection queries (`PolygonsIntersect`, `PolygonIntersectionArea`).
- `swri_geometry_util/polygon.hpp`: `Polygon` and `Vertex` classes (`VertexInPolygon`, `LineOverlapsPolygon`).
