// *****************************************************************************
//
// Copyright (c) 2017-2026, Southwest Research Institute® (SwRI®)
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

#include <algorithm>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#ifdef USE_CVBRIDGE_H_FILES
#include "cv_bridge/cv_bridge.h"
#else
#include <cv_bridge/cv_bridge.hpp>
#endif
#include <image_transport/image_transport.hpp>
#include <image_transport/subscriber_filter.hpp>  // IWYU pragma: keep
#include <message_filters/sync_policies/approximate_time.hpp>
#include <message_filters/synchronizer.hpp>
#include <opencv2/core.hpp>
#include <rcl_interfaces/msg/floating_point_range.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rcl_interfaces/msg/parameter_type.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/msg/image.hpp>

#include "swri_opencv_util/blend.hpp"

namespace swri_image_util
{
const double DEFAULT_ALPHA_LEVEL = 0.5;

// ROS nodelet for blending the images together
class BlendImagesNode : public rclcpp::Node
{
public:
  explicit BlendImagesNode(const rclcpp::NodeOptions & options);

private:
  // Use the message_filters to listen for the base and top image
  // using an approximate time synchronization policy. These typedefs
  // make creating the filter cleaner looking
  typedef message_filters::sync_policies::ApproximateTime<
      sensor_msgs::msg::Image, sensor_msgs::msg::Image> ApproximateTimePolicy;
  typedef message_filters::Synchronizer<ApproximateTimePolicy>
    ApproximateTimeSync;

  // Callback for the two images we are blending together
  void imageCallback(
    const sensor_msgs::msg::Image::ConstSharedPtr & base_image,
    const sensor_msgs::msg::Image::ConstSharedPtr & top_image);

#ifndef USE_LEGACY_IMAGE_TRANSPORT_API
  image_transport::ImageTransport it_;
#endif
  // Publishes the blended image
  image_transport::Publisher image_pub_;
  // The subscribers for the base and top image
  image_transport::SubscriberFilter base_image_sub_;
  image_transport::SubscriberFilter top_image_sub_;
  // Synchronization object for the two images we need for the blending
  // process
  std::shared_ptr<ApproximateTimeSync> image_sync_;
};


BlendImagesNode::BlendImagesNode(const rclcpp::NodeOptions & options)
: Node("blend_images", options)
#ifndef USE_LEGACY_IMAGE_TRANSPORT_API
  , it_(image_transport::RequiredInterfaces{*this})
#endif
{
  rcl_interfaces::msg::ParameterDescriptor alphaDesc;
  alphaDesc.name = "alpha";
  alphaDesc.type = rcl_interfaces::msg::ParameterType::PARAMETER_DOUBLE;
  alphaDesc.floating_point_range.resize(1);
  auto & alphaRange = alphaDesc.floating_point_range.at(0);
  alphaRange.from_value = 0.0;
  alphaRange.to_value = 1.0;
  alphaRange.step = 0.01;
  alphaDesc.description =
    "Alpha value for blending images; 1.0 is full base image, 0.0 is full top image.";
  this->declare_parameter("alpha", DEFAULT_ALPHA_LEVEL, alphaDesc);

  // Values should be in the range [0,255]
  rcl_interfaces::msg::ParameterDescriptor rgbDesc;
  rgbDesc.name = "mask_r";
  rgbDesc.type = rcl_interfaces::msg::ParameterType::PARAMETER_DOUBLE;
  rgbDesc.description = "Red value of color to mask; 0.0 to 255.0, or -1.0 to to mask a color.";
  rgbDesc.floating_point_range.resize(1);
  auto & rgbRange = rgbDesc.floating_point_range.at(0);
  rgbRange.from_value = -1.0;
  rgbRange.to_value = 255.0;
  rgbRange.step = 1.0;

  this->declare_parameter("mask_r", -1.0, rgbDesc);
  rgbDesc.name = "mask_g";
  rgbDesc.description = "Green value of color to mask; 0.0 to 255.0, or -1.0 to to mask a color.";
  this->declare_parameter("mask_g", -1.0, rgbDesc);
  rgbDesc.name = "mask_b";
  rgbDesc.description = "Blue value of color to mask; 0.0 to 255.0, or -1.0 to to mask a color.";
  this->declare_parameter("mask_b", -1.0, rgbDesc);

#ifdef USE_LEGACY_IMAGE_TRANSPORT_API
  image_pub_ = image_transport::create_publisher(this, "blended_image");
  base_image_sub_.subscribe(this, "base_image", "raw", rclcpp::QoS(10).get_rmw_qos_profile());
  top_image_sub_.subscribe(this, "top_image", "raw", rclcpp::QoS(10).get_rmw_qos_profile());
#else
  image_pub_ = it_.advertise("blended_image", 1);
  base_image_sub_.subscribe(
    image_transport::RequiredInterfaces{*this}, "base_image", "raw", rclcpp::QoS(
      10));
  top_image_sub_.subscribe(
    image_transport::RequiredInterfaces{*this}, "top_image", "raw", rclcpp::QoS(
      10));
#endif

  image_sync_.reset(
    new ApproximateTimeSync(
      ApproximateTimePolicy(10),
      base_image_sub_,
      top_image_sub_));
  // Start listening for the images
  image_sync_->registerCallback(
    std::bind(
      &BlendImagesNode::imageCallback,
      this,
      std::placeholders::_1,
      std::placeholders::_2));
}

void BlendImagesNode::imageCallback(
  const sensor_msgs::msg::Image::ConstSharedPtr & base_image,
  const sensor_msgs::msg::Image::ConstSharedPtr & top_image)
{
  // Convert the ROS image types to OpenCV types. Use toCvShare() here because
  // the base and top image will not be modified, and so we do not need our
  // own copy of the image.  Use the base image encoding during the conversion
  // so different types of images can be blended together.
  cv_bridge::CvImageConstPtr cv_base_image;
  cv_bridge::CvImageConstPtr cv_top_image;
  try {
    cv_base_image = cv_bridge::toCvShare(base_image);
    cv_top_image = cv_bridge::toCvShare(top_image, base_image->encoding);
  } catch (const cv_bridge::Exception & e) {
    RCLCPP_ERROR_THROTTLE(
      this->get_logger(), *this->get_clock(), 5000,
      "Can't blend a %s image onto a %s image: %s",
      top_image->encoding.c_str(), base_image->encoding.c_str(), e.what());
    return;
  }

  const double r = this->get_parameter("mask_r").as_double();
  const double g = this->get_parameter("mask_g").as_double();
  const double b = this->get_parameter("mask_b").as_double();
  const bool use_mask = r >= 0.0 && g >= 0.0 && b >= 0.0;

  // Color images list their channels in the order of their encoding, and
  // overlayColor() turns grayscale images into BGR ones.
  const std::string & encoding = cv_base_image->encoding;
  const bool rgb = encoding == sensor_msgs::image_encodings::RGB8 ||
    encoding == sensor_msgs::image_encodings::RGB16;
  const cv::Scalar mask_color = rgb ? cv::Scalar(r, g, b) : cv::Scalar(b, g, r);

  cv::Mat blended;
  std::string blended_encoding = encoding;
  try {
    if (use_mask) {
      cv::Mat mask;
      if (cv_top_image->image.channels() == 1 && !(r == g && g == b)) {
        // A grayscale pixel can only match a gray mask color.
        mask = cv::Mat::zeros(cv_top_image->image.size(), CV_8UC1);
      } else {
        cv::inRange(cv_top_image->image, mask_color, mask_color, mask);
      }

      blended = swri_opencv_util::overlayColor(
        cv_base_image->image,
        mask,
        mask_color,
        this->get_parameter("alpha").as_double());
      blended_encoding = rgb ? sensor_msgs::image_encodings::RGB8 :
        sensor_msgs::image_encodings::BGR8;
    } else {
      blended = swri_opencv_util::blend(
        cv_top_image->image,
        cv_base_image->image,
        this->get_parameter("alpha").as_double());
    }
  } catch (const cv::Exception & e) {
    RCLCPP_ERROR_THROTTLE(
      this->get_logger(), *this->get_clock(), 5000,
      "Can't blend the images: %s", e.what());
    return;
  }

  if (blended.empty()) {
    RCLCPP_ERROR_THROTTLE(
      this->get_logger(), *this->get_clock(), 5000,
      "Can't mask a %s image", encoding.c_str());
    return;
  }

  // Convert the blended image to a ROS type and publish the result
  cv_bridge::CvImagePtr cv_blended = std::make_shared<cv_bridge::CvImage>();
  cv_blended->image = blended;
  cv_blended->encoding = blended_encoding;
  cv_blended->header = cv_base_image->header;

  image_pub_.publish(cv_blended->toImageMsg());
}
}  // namespace swri_image_util

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(swri_image_util::BlendImagesNode)
