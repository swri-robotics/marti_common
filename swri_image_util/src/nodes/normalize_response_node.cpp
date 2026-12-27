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

#include <exception>
#include <algorithm>
#include <cstddef>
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
#include <opencv2/core.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/msg/image.hpp>

#include "swri_image_util/image_normalization.hpp"

namespace swri_image_util
{
class NormalizeResponseNode : public rclcpp::Node
{
public:
  explicit NormalizeResponseNode(const rclcpp::NodeOptions & options)
  : rclcpp::Node("normalize_response", options)
#ifndef USE_LEGACY_IMAGE_TRANSPORT_API
    , it_(image_transport::RequiredInterfaces{*this})
#endif
  {
    this->declare_parameter("filter_size", 9);
    this->declare_parameter("filter_cap", 31);

    auto callback = [this](const sensor_msgs::msg::Image::ConstSharedPtr & image) -> void {
        if (image->encoding != sensor_msgs::image_encodings::MONO8) {
          RCLCPP_ERROR_THROTTLE(
            this->get_logger(), *this->get_clock(), 5000,
            "Can't normalize a %s image, only mono8", image->encoding.c_str());
          return;
        }

        try {
          cv_bridge::CvImageConstPtr cv_image = cv_bridge::toCvShare(image);
          const int filter_size = this->get_parameter("filter_size").as_int();

          // This is how much space NormalizeResponse() needs.
          const size_t columns = static_cast<size_t>(cv_image->image.cols) +
            std::max(filter_size, 0) + 1;
          buffer_.resize(columns * sizeof(int) + 32);

          swri_image_util::NormalizeResponse(
            cv_image->image,
            normalized_,
            filter_size,
            this->get_parameter("filter_cap").as_int(),
            buffer_.data());
        } catch (const std::exception & e) {
          RCLCPP_ERROR_THROTTLE(
            this->get_logger(), *this->get_clock(), 5000,
            "Can't normalize a %s image: %s", image->encoding.c_str(), e.what());
          return;
        }

        cv_bridge::CvImage normalized_image;
        normalized_image.header = image->header;
        normalized_image.encoding = image->encoding;
        normalized_image.image = normalized_;
        image_pub_.publish(normalized_image.toImageMsg());
      };

#ifdef USE_LEGACY_IMAGE_TRANSPORT_API
    image_pub_ = image_transport::create_publisher(this, "normalized_image");
    image_sub_ = image_transport::create_subscription(this, "image", callback, "raw");
#else
    image_pub_ = it_.advertise("normalized_image", 1);
    image_sub_ = it_.subscribe("image", 1, callback);
#endif
  }

private:
  cv::Mat normalized_;
  std::vector<uchar> buffer_;

#ifndef USE_LEGACY_IMAGE_TRANSPORT_API
  image_transport::ImageTransport it_;
#endif
  image_transport::Subscriber image_sub_;
  image_transport::Publisher image_pub_;
};
}  // namespace swri_image_util

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(swri_image_util::NormalizeResponseNode)
