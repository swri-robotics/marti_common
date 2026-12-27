# swri_image_util

`swri_image_util` provides a C++ image manipulation library and a collection of composable ROS 2 image processing nodes.

Part of the [marti_common](https://github.com/swri-robotics/marti_common) repository.

## Installation

```bash
sudo apt-get install ros-${ROS_DISTRO}-swri-image-util
```

## C++ Libraries

In `CMakeLists.txt`:

```cmake
find_package(swri_image_util REQUIRED)
target_link_libraries(my_target PRIVATE swri_image_util::swri_image_util)
```

To use the OpenCV HighGUI visualization helpers (`DrawOverlap`, window-title `DrawMatches` overloads, and `PitchAndRollEstimator::EstimateNominalAngle` with image diff display), link the opt-in display target separately. It is kept out of the default target so non-GUI and Qt6 consumers do not pull in OpenCV HighGUI/Qt5:

```cmake
target_link_libraries(my_target PRIVATE swri_image_util::swri_image_util_display)
```

### Public Headers

- `swri_image_util/draw_util.hpp`: drawing helpers for keypoints, matches, and image overlap.
- `swri_image_util/geometry_util.hpp`: bounding boxes, image-space geometry, and pitch/roll estimation.
- `swri_image_util/image_matching.hpp`: feature matching utilities.
- `swri_image_util/image_normalization.hpp`: contrast stretching and response normalization.
- `swri_image_util/image_warp_util.hpp`: homography/affine image warping helpers.
- `swri_image_util/replace_colors.hpp`: grayscale-to-RGB colormap and discrete lookup-table replacement.
- `swri_image_util/rolling_normalization.hpp`: rolling image normalization filter.

## Composable Nodes

`swri_image_util` registers 13 `rclcpp_components` nodes in `libswri_image_util_nodes.so`. All image topics use `image_transport` (`sensor_msgs/msg/Image`).

| Component / Default Node Name | Subscribed Topics | Published Topics | Parameters (defaults) |
| :--- | :--- | :--- | :--- |
| `swri_image_util::BlendImagesNode` (`blend_images`) | `base_image`, `top_image` | `blended_image` | `alpha` (`0.5`), `mask_r`, `mask_g`, `mask_b` (`-1.0`) |
| `swri_image_util::ContrastStretchNode` (`contrast_stretch`) | `image` | `normalized_image` | `bins` (`8`), `over_exposure_dilation` (`3`), `max_min` (`0.0`), `min_max` (`0.0`), `over_exposure_threshold` (`255.0`), `mask` (`""`) |
| `swri_image_util::CrosshairsNode` (`crosshairs`) | `image` | `crosshairs_image` | — |
| `swri_image_util::DrawPolygonNode` (`draw_polygon`) | `image_in` | `image_out` | `thickness` (`-1`), `r`, `g`, `b` (`0`, in the range of the image, so up to `65535` for 16 bit images), `polygon.x`, `polygon.y` (int arrays) |
| `swri_image_util::DrawTextNode` (`draw_text`) | `image` | `stamped_image` | `text` (`"label"`), `font_thickness` (`1`), `offset_x`, `offset_y` (`0.0`), `font_scale` (`1.0`) |
| `swri_image_util::DummyImagePublisherNode` (`dummy_image_publisher`) | — | `image` | `encoding` (`"mono8"`), `width` (`640`), `height` (`480`), `rate` (`10.0`) |
| `swri_image_util::ImagePubNode` (`image_pub`) | — | `image` (transient local) | `image_file` (`""`), `mode` (`"bgr8"`), `rate` (`1.0`) |
| `swri_image_util::NormalizationImageNode` (`image_normalization_node`) | `image` | *(writes PNG file)* | `num_to_skip` (`20`), `filename` (`"normalization_image.png"`), `max_num_to_average` (`100`) |
| `swri_image_util::NormalizeResponseNode` (`normalize_response`) | `image` (`mono8`) | `normalized_image` | `filter_size` (`9`), `filter_cap` (`31`) |
| `swri_image_util::ReplaceColorsNode` (`replace_colors`) | `image` (`mono8`) | `modified_image` (`rgb8`) | `colormap` (`""`), `num_colors` (`256`), `colors` (flat `[gray, r, g, b, ...]` int array) |
| `swri_image_util::RotateImageNode` (`rotate_image`) | `image` | `rotated_image` | `angle` (`0.0`, snapped to nearest 90 deg) |
| `swri_image_util::ScaleImageNode` (`scale_image`) | `image` | `scaled_image` | `scale` (`1.0`) |
| `swri_image_util::WarpImageNode` (`warp_image`) | `image` | `warped_image` | `width` (`0`), `height` (`0`), `transform` (9-element row-major double array) |
