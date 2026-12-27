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

#include <exception>
#include <functional>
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

namespace swri_image_util
{
class CrosshairsNode : public rclcpp::Node
{
public:
  explicit CrosshairsNode(const rclcpp::NodeOptions & options)
  : rclcpp::Node("crosshairs", options)
#ifndef USE_LEGACY_IMAGE_TRANSPORT_API
    , it_(image_transport::RequiredInterfaces{*this})
#endif
  {
#ifdef USE_LEGACY_IMAGE_TRANSPORT_API
    image_pub_ = image_transport::create_publisher(this, "crosshairs_image");
#else
    image_pub_ = it_.advertise("crosshairs_image", 1);
#endif

    auto callback = [this](const sensor_msgs::msg::Image::ConstSharedPtr & image) -> void
      {
        cv_bridge::CvImagePtr cv_image;
        try {
          cv_image = cv_bridge::toCvCopy(image);
          // Get image dimensions
          const int h = cv_image->image.rows;
          const int w = cv_image->image.cols;
          // Define line properties
          const cv::Scalar black(0, 0, 0);
          const int thickness = 3;
          const int line_type = 8;  // 8-connected line
          // Draw vertical line, through the middle column.  cv::Point is (x, y).
          cv::line(
            cv_image->image, cv::Point(w / 2, 0), cv::Point(w / 2, h - 1),
            black, thickness, line_type);
          // Draw horizontal line, through the middle row
          cv::line(
            cv_image->image, cv::Point(0, h / 2), cv::Point(w - 1, h / 2),
            black, thickness, line_type);
        } catch (const std::exception & e) {
          RCLCPP_ERROR_THROTTLE(
            this->get_logger(), *this->get_clock(), 5000,
            "Can't draw crosshairs on a %s image: %s", image->encoding.c_str(), e.what());
          return;
        }

        // Publish image
        image_pub_.publish(cv_image->toImageMsg());
      };

#ifdef USE_LEGACY_IMAGE_TRANSPORT_API
    image_sub_ = image_transport::create_subscription(this, "image", callback, "raw");
#else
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
RCLCPP_COMPONENTS_REGISTER_NODE(swri_image_util::CrosshairsNode)
