# swri_opencv_util

`swri_opencv_util` is a C++ library providing OpenCV image blending, color conversion, and 2D/3D RANSAC model fitting utilities.

Part of the [marti_common](https://github.com/swri-robotics/marti_common) repository.

## Installation

```bash
sudo apt-get install ros-${ROS_DISTRO}-swri-opencv-util
```

## Usage

In `CMakeLists.txt`:

```cmake
find_package(swri_opencv_util REQUIRED)
target_link_libraries(my_target PRIVATE swri_opencv_util::swri_opencv_util)
```

To use `ShowScaled` (`swri_opencv_util/show.hpp`), link the opt-in display target separately. It is omitted from the default target so non-GUI and Qt6 applications do not pull in OpenCV HighGUI/Qt5:

```cmake
target_link_libraries(my_target PRIVATE swri_opencv_util::swri_opencv_util_show)
```

### Public Headers

- `swri_opencv_util/blend.hpp`: image alpha blending (`blend`) and color overlay (`overlayColor`).
- `swri_opencv_util/convert.hpp`: `ToBgra8` and `SetAlpha` helpers.
- `swri_opencv_util/models.hpp`: 2D and 3D RANSAC model definitions (`Correspondence2d`, `Homography`, `AffineTransform2d`, `RigidTransform2d`, `Translation2d`, `Fit3d`, `PlaneFit`, `PerpendicularPlaneWithPointFit`, `LineFit3d`, `OrthoLineFit3d`, `CrossFit3d`).
- `swri_opencv_util/model_fit.hpp`: `FindModel2d` template and 2D/3D fitting functions (`FindTranslation2d`, `FindRigidTransform2d`, `FitRigidTransform2d`, `FitRotation3d`, `FindAffineTransform2d`, `FitAffineTransform2d`, `FindHomography`, `FindPlane`, `FitPlane`, `FindPerpendicularPlaneWithPoint`, `FindLine3d`, `FindOrthoLine3d`, `FitLine3d`, `FindCross3d`).
- `swri_opencv_util/show.hpp`: `ShowScaled` display helper (requires `swri_opencv_util::swri_opencv_util_show`).
