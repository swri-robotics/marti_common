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
#include <sstream>
#include <string>
#include <vector>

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
class WarpImageNode : public rclcpp::Node
{
public:
  explicit WarpImageNode(const rclcpp::NodeOptions & options)
  : rclcpp::Node("warp_image", options),
#ifndef USE_LEGACY_IMAGE_TRANSPORT_API
    it_(image_transport::RequiredInterfaces{*this}),
#endif
    use_input_size_(false)
  {
    this->declare_parameter("width", 0);
    this->declare_parameter("height", 0);
    this->declare_parameter("transform", std::vector<double>{});

    if (this->get_parameter("width").as_int() == 0 || this->get_parameter("height").as_int() == 0) {
      use_input_size_ = true;
      RCLCPP_INFO(
        this->get_logger(),
        "No ~width and ~height parameters given. Output images will be same size as input.");
    } else {
      output_size_.height = this->get_parameter("height").as_int();
      output_size_.width = this->get_parameter("width").as_int();
    }

    const std::vector<double> transform = this->get_parameter("transform").as_double_array();
    if (transform.size() != 9) {
      RCLCPP_FATAL(
        this->get_logger(),
        "~transform must be a 9-element list of doubles (3x3 matrix, row major)");
      // Return without setting up callbacks
      // Don't shut down, because that would bring down all other nodelets as well
      return;
    }
    m_ = cv::Mat(transform, true).reshape(0, 3);
    std::stringstream matstring;
    matstring << m_;
    RCLCPP_INFO(this->get_logger(), "Transformation matrix: %s", matstring.str().c_str());

    auto callback = [this](const sensor_msgs::msg::Image::ConstSharedPtr & image) -> void
      {
        cv_bridge::CvImageConstPtr cv_image;
        cv_bridge::CvImagePtr cv_warped = std::make_shared<cv_bridge::CvImage>();
        try {
          cv_image = cv_bridge::toCvShare(image);
          if (use_input_size_) {
            output_size_ = cv_image->image.size();
          }
          cv::warpPerspective(
            cv_image->image, cv_warped->image, m_, output_size_, cv::INTER_LANCZOS4);
        } catch (const std::exception & e) {
          RCLCPP_ERROR_THROTTLE(
            this->get_logger(), *this->get_clock(), 5000,
            "Can't warp a %s image: %s", image->encoding.c_str(), e.what());
          return;
        }

        cv_warped->encoding = cv_image->encoding;
        cv_warped->header = cv_image->header;

        image_pub_.publish(cv_warped->toImageMsg());
      };

#ifdef USE_LEGACY_IMAGE_TRANSPORT_API
    image_pub_ = image_transport::create_publisher(this, "warped_image");
    image_sub_ = image_transport::create_subscription(this, "image", callback, "raw");
#else
    image_pub_ = it_.advertise("warped_image", 1);
    image_sub_ = it_.subscribe("image", 1, callback);
#endif
  }

private:
#ifndef USE_LEGACY_IMAGE_TRANSPORT_API
  image_transport::ImageTransport it_;
#endif
  image_transport::Subscriber image_sub_;
  image_transport::Publisher image_pub_;
  cv::Mat m_;
  bool use_input_size_;
  cv::Size output_size_;
};
}  // namespace swri_image_util

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(swri_image_util::WarpImageNode)
