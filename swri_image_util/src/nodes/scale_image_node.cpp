// *****************************************************************************
//
// Copyright (c) 2014-2026, Southwest Research Institute® (SwRI®)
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

#include <cmath>
#include <exception>
#include <functional>
#include <limits>
#include <memory>
#include <string>

#ifdef USE_CVBRIDGE_H_FILES
#include "cv_bridge/cv_bridge.h"
#else
#include <cv_bridge/cv_bridge.hpp>
#endif
#include <image_transport/image_transport.hpp>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>

#include "swri_math_util/math_util.hpp"

namespace swri_image_util
{
class ScaleImageNode : public rclcpp::Node
{
public:
  explicit ScaleImageNode(const rclcpp::NodeOptions & options)
  : rclcpp::Node("scale_image", options)
#ifndef USE_LEGACY_IMAGE_TRANSPORT_API
    , it_(image_transport::RequiredInterfaces{*this})
#endif
  {
    this->declare_parameter("scale", 1.0);

    auto callback = [this](const sensor_msgs::msg::Image::ConstSharedPtr & image) -> void
      {
        double scale = this->get_parameter("scale").as_double();
        if (std::fabs(scale - 1.0) < 0.001) {
          image_pub_.publish(image);
          return;
        }

        // The scaled image needs at least one pixel, and no more than an
        // image's size can count.
        const double width = swri_math_util::Round(image->width * scale);
        const double height = swri_math_util::Round(image->height * scale);
        const double max_size = std::numeric_limits<int>::max();
        if (!(width >= 1.0 && height >= 1.0 && width <= max_size && height <= max_size)) {
          RCLCPP_ERROR_THROTTLE(
            this->get_logger(), *this->get_clock(), 5000,
            "Can't scale a %u x %u image by %g", image->width, image->height, scale);
          return;
        }
        const cv::Size size(static_cast<int>(width), static_cast<int>(height));

        cv_bridge::CvImageConstPtr cv_image;
        cv::Mat scaled;
        try {
          cv_image = cv_bridge::toCvShare(image);
          cv::resize(cv_image->image, scaled, size);
        } catch (const std::exception & e) {
          RCLCPP_ERROR_THROTTLE(
            this->get_logger(), *this->get_clock(), 5000,
            "Can't scale a %s image: %s", image->encoding.c_str(), e.what());
          return;
        }

        cv_bridge::CvImagePtr cv_scaled = std::make_shared<cv_bridge::CvImage>();
        cv_scaled->image = scaled;
        cv_scaled->encoding = cv_image->encoding;
        cv_scaled->header = cv_image->header;

        image_pub_.publish(cv_scaled->toImageMsg());
      };

#ifdef USE_LEGACY_IMAGE_TRANSPORT_API
    image_pub_ = image_transport::create_publisher(this, "scaled_image");
    image_sub_ = image_transport::create_subscription(this, "image", callback, "raw");
#else
    image_pub_ = it_.advertise("scaled_image", 1);
    image_sub_ = it_.subscribe("image", 1, callback);
#endif
  }

private:
#ifndef USE_LEGACY_IMAGE_TRANSPORT_API
  image_transport::ImageTransport it_;
#endif
  image_transport::Subscriber image_sub_;
  image_transport::Publisher image_pub_;
};
}  // namespace swri_image_util

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(swri_image_util::ScaleImageNode)
