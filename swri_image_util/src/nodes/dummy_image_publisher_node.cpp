// *****************************************************************************
//
// Copyright (c) 2026, Southwest Research Institute® (SwRI®)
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

#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>

// ROS Libraries
#include <image_transport/image_transport.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rcl_interfaces/msg/parameter_type.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/msg/image.hpp>

namespace swri_image_util
{
class DummyImagePublisherNode : public rclcpp::Node
{
public:
  explicit DummyImagePublisherNode(const rclcpp::NodeOptions & options)
  : rclcpp::Node("dummy_image_publisher", options)
#ifndef USE_LEGACY_IMAGE_TRANSPORT_API
    , it_(image_transport::RequiredInterfaces{*this})
#endif
  {
    rcl_interfaces::msg::ParameterDescriptor desc;
    desc.type = rcl_interfaces::msg::ParameterType::PARAMETER_STRING;
    desc.name = "encoding";
    this->declare_parameter("encoding", "mono8", desc);

    desc.type = rcl_interfaces::msg::ParameterType::PARAMETER_INTEGER;
    desc.name = "width";
    this->declare_parameter("width", 640, desc);
    desc.name = "height";
    this->declare_parameter("height", 480, desc);

    desc.type = rcl_interfaces::msg::ParameterType::PARAMETER_DOUBLE;
    desc.read_only = true;
    this->declare_parameter("rate", 10.0, desc);
#ifdef USE_LEGACY_IMAGE_TRANSPORT_API
    image_pub_ = image_transport::create_publisher(this, "image");
#else
    image_pub_ = it_.advertise("image", 1);
#endif

    const double rate = this->get_parameter("rate").as_double();
    if (!(rate > 0.0) || !std::isfinite(rate)) {
      throw std::invalid_argument(
              "DummyImagePublisherNode needs a positive rate, not " + std::to_string(rate));
    }

    auto publisher = [this]() -> void
      {
        const int64_t width = this->get_parameter("width").as_int();
        const int64_t height = this->get_parameter("height").as_int();
        const std::string encoding = this->get_parameter("encoding").as_string();
        if (width < 0 || height < 0 || width > UINT32_MAX || height > UINT32_MAX) {
          RCLCPP_ERROR_THROTTLE(
            this->get_logger(), *this->get_clock(), 5000,
            "Can't publish an image %ld pixels wide and %ld tall", width, height);
          return;
        }

        // Each row holds every channel of every pixel.
        int64_t bytes_per_pixel;
        try {
          bytes_per_pixel = sensor_msgs::image_encodings::numChannels(encoding) *
            sensor_msgs::image_encodings::bitDepth(encoding) / 8;
        } catch (const std::runtime_error & e) {
          RCLCPP_ERROR_THROTTLE(
            this->get_logger(), *this->get_clock(), 5000,
            "Can't publish an image with encoding '%s': %s", encoding.c_str(), e.what());
          return;
        }

        sensor_msgs::msg::Image::UniquePtr image = std::make_unique<sensor_msgs::msg::Image>();
        image->header.stamp = this->now();
        image->encoding = encoding;
        image->width = static_cast<uint32_t>(width);
        image->height = static_cast<uint32_t>(height);
        image->step = static_cast<uint32_t>(width * bytes_per_pixel);
        image->data.resize(height * width * bytes_per_pixel);

        image_pub_.publish(std::move(image));
      };

    timer_ =
      this->create_wall_timer(std::chrono::duration<double>(1.0 / rate), publisher);
  }

private:
  image_transport::Publisher image_pub_;
#ifndef USE_LEGACY_IMAGE_TRANSPORT_API
  image_transport::ImageTransport it_;
#endif
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace swri_image_util

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(swri_image_util::DummyImagePublisherNode)
