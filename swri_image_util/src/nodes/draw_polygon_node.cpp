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

#include <cstddef>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#ifdef USE_CVBRIDGE_H_FILES
#include "cv_bridge/cv_bridge.h"
#else
#include <cv_bridge/cv_bridge.hpp>
#endif
#include <image_transport/image_transport.hpp>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rcl_interfaces/msg/parameter_type.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/msg/image.hpp>

namespace swri_image_util
{
namespace
{
/// Returns the value of each channel for an opaque color in an image, or throws
/// an exception if the encoding isn't supported.
cv::Scalar ChannelValues(const cv_bridge::CvImage & image, double r, double g, double b)
{
  namespace enc = sensor_msgs::image_encodings;

  const std::string & encoding = image.encoding;
  const int channels = image.image.channels();
  // The NV formats have the color after the brightness of the whole image. Some
  // versions of ROS don't have constants for all of them.
  if (encoding == "nv12" || encoding == "nv21" || encoding == "nv24" ||
    channels == 2 || channels > 4)
  {
    throw std::runtime_error("The encoding is not supported");
  }

  if (channels == 1) {
    // Convert a single pixel. OpenCV can only convert these types, and it rounds
    // each of them differently, so use the type of the image if possible.
    const int image_depth = image.image.depth();
    const int depth = image_depth == CV_8U || image_depth == CV_16U ? image_depth : CV_32F;
    const cv::Mat color(1, 1, CV_MAKETYPE(depth, 3), cv::Scalar(b, g, r));
    cv::Mat gray;
    cv::cvtColor(color, gray, cv::COLOR_BGR2GRAY);
    return cv::mean(gray);
  }

  double alpha = 0;
  if (enc::hasAlpha(encoding)) {
    alpha = enc::bitDepth(encoding) == 16 ? 65535 : 255;
  }

  if (encoding == enc::RGB8 || encoding == enc::RGBA8 ||
    encoding == enc::RGB16 || encoding == enc::RGBA16)
  {
    return cv::Scalar(r, g, b, alpha);
  }
  return cv::Scalar(b, g, r, alpha);
}

/// Returns the pixels to repeat to fill an image with a color, or an empty matrix
/// if the encoding uses the same values for every pixel.
cv::Mat PixelPattern(const cv_bridge::CvImage & image, double r, double g, double b)
{
  namespace enc = sensor_msgs::image_encodings;

  const std::string & encoding = image.encoding;
  if (enc::isBayer(encoding)) {
    // The encoding has the color of each pixel in two rows, such as bayer_rggb8.
    const size_t first = std::string("bayer_").size();
    cv::Mat_<double> pattern(2, 2);
    for (int i = 0; i < 4; ++i) {
      const char color = encoding.at(first + i);
      pattern(i / 2, i % 2) = color == 'r' ? r : (color == 'g' ? g : b);
    }
    cv::Mat converted;
    pattern.convertTo(converted, image.image.type());
    return converted;
  }

  const bool uyvy = encoding == enc::YUV422;
  if (uyvy || encoding == enc::YUV422_YUY2) {
    // This makes two rows of Y, and then a row with U and V.
    cv::Mat yuv;
    cv::cvtColor(
      cv::Mat(2, 2, CV_8UC3, cv::Scalar(b, g, r)), yuv, cv::COLOR_BGR2YUV_I420);
    const uchar y = yuv.at<uchar>(0, 0);
    const uchar u = yuv.at<uchar>(2, 0);
    const uchar v = yuv.at<uchar>(2, 1);

    // Each pair of pixels shares U and V.
    cv::Mat_<cv::Vec2b> pattern(1, 2);
    pattern(0, 0) = uyvy ? cv::Vec2b(u, y) : cv::Vec2b(y, u);
    pattern(0, 1) = uyvy ? cv::Vec2b(v, y) : cv::Vec2b(y, v);
    return pattern;
  }

  return cv::Mat();
}
}  // namespace

class DrawPolygonNode : public rclcpp::Node
{
public:
  explicit DrawPolygonNode(const rclcpp::NodeOptions & options)
  : rclcpp::Node("draw_polygon", options)
#ifndef USE_LEGACY_IMAGE_TRANSPORT_API
    , it_(image_transport::RequiredInterfaces{*this})
#endif
  {
    rcl_interfaces::msg::ParameterDescriptor desc;
    desc.type = rcl_interfaces::msg::ParameterType::PARAMETER_INTEGER;
    desc.name = "thickness";
    this->declare_parameter("thickness", -1, desc);
    desc.name = "r";
    this->declare_parameter("r", 0, desc);
    desc.name = "g";
    this->declare_parameter("g", 0, desc);
    desc.name = "b";
    this->declare_parameter("b", 0, desc);

    rcl_interfaces::msg::ParameterDescriptor xDesc;
    xDesc.name = "polygon.x";
    xDesc.type = rcl_interfaces::msg::ParameterType::PARAMETER_INTEGER_ARRAY;
    xDesc.read_only = true;
    rcl_interfaces::msg::ParameterDescriptor yDesc;
    yDesc.name = "polygon.y";
    yDesc.type = rcl_interfaces::msg::ParameterType::PARAMETER_INTEGER_ARRAY;
    yDesc.read_only = true;
    typedef std::pair<std::vector<int64_t>,
        rcl_interfaces::msg::ParameterDescriptor> CoordParamType;
    this->declare_parameters(
      "polygon", std::map<std::string, CoordParamType>{
        {"x", {{}, xDesc}},
        {"y", {{}, yDesc}}
      });

    std::map<std::string, std::vector<int64_t>> points;

    this->get_parameters("polygon", points);
    if (points.find("x") == points.end() ||
      points.find("y") == points.end() ||
      points["x"].size() != points["y"].size() ||
      points["x"].empty())
    {
      // Without a polygon there's nothing to draw, so don't subscribe.
      RCLCPP_FATAL(
        this->get_logger(),
        "'polygon' param must have an equal, nonzero number of 'x' and 'y' points.");
      return;
    }
    std::vector<int64_t> & x_points = points["x"];
    std::vector<int64_t> & y_points = points["y"];
    for (size_t i = 0; i < x_points.size(); i++) {
      polygon_.emplace_back(cv::Point(x_points[i], y_points[i]));
    }

    auto callback = [this](const sensor_msgs::msg::Image::ConstSharedPtr & image) -> void
      {
        const cv::Point * points[1] = {&polygon_[0]};
        int count = polygon_.size();

        auto params = this->get_parameters(std::vector<std::string>{"thickness", "r", "g", "b"});
        const int thickness = params.at(0).as_int();
        const double r = params.at(1).as_int();
        const double g = params.at(2).as_int();
        const double b = params.at(3).as_int();

        const auto draw = [&](cv::Mat & output, const cv::Scalar & color) {
            if (thickness < 1) {
              cv::fillPoly(output, points, &count, 1, color);
            } else {
              cv::polylines(output, points, &count, 1, true, color, thickness);
            }
          };

        cv_bridge::CvImagePtr cv_image;
        try {
          cv_image = cv_bridge::toCvCopy(image);
          cv::Mat & output = cv_image->image;
          const cv::Mat pattern = PixelPattern(*cv_image, r, g, b);
          if (pattern.empty()) {
            draw(output, ChannelValues(*cv_image, r, g, b));
          } else {
            cv::Mat mask = cv::Mat::zeros(output.size(), CV_8UC1);
            draw(mask, cv::Scalar(255));
            // Repeat the pattern enough to cover images with an odd size.
            cv::Mat colors;
            cv::repeat(
              pattern, output.rows / pattern.rows + 1, output.cols / pattern.cols + 1, colors);
            colors(cv::Rect(0, 0, output.cols, output.rows)).copyTo(output, mask);
          }
        } catch (const std::exception & e) {
          RCLCPP_ERROR_THROTTLE(
            this->get_logger(), *this->get_clock(), 5000,
            "Can't draw on a %s image: %s", image->encoding.c_str(), e.what());
          return;
        }

        image_pub_.publish(cv_image->toImageMsg());
      };

#ifdef USE_LEGACY_IMAGE_TRANSPORT_API
    image_pub_ = image_transport::create_publisher(this, "image_out");
    image_sub_ = image_transport::create_subscription(this, "image_in", callback, "raw");
#else
    image_pub_ = it_.advertise("image_out", 1);
    image_sub_ = it_.subscribe("image_in", 1, callback);
#endif
  }

private:
  std::vector<cv::Point> polygon_;
#ifndef USE_LEGACY_IMAGE_TRANSPORT_API
  image_transport::ImageTransport it_;
#endif
  image_transport::Subscriber image_sub_;
  image_transport::Publisher image_pub_;
};
}  // namespace swri_image_util

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(swri_image_util::DrawPolygonNode)
