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
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <class_loader/class_loader.hpp>
#ifdef USE_CVBRIDGE_H_FILES
#include "cv_bridge/cv_bridge.h"
#else
#include <cv_bridge/cv_bridge.hpp>
#endif
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/node_factory.hpp>
#include <sensor_msgs/msg/image.hpp>

#include "gtest/gtest.h"

using sensor_msgs::msg::Image;

class DrawPolygonNode : public testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  /// Start a DrawPolygonNode with @p parameters.
  void Start(const std::vector<rclcpp::Parameter> & parameters)
  {
    static int count = 0;
    const std::string name = "draw_polygon_test_" + std::to_string(count++);
    rclcpp::NodeOptions options;
    options.arguments(
    {
      "--ros-args", "-r", "__node:=" + name,
      "-r", "image_in:=" + name + "/image",
      "-r", "image_out:=" + name + "/drawn"});
    options.parameter_overrides(parameters);

    loader_ = std::make_unique<class_loader::ClassLoader>(NODES_LIBRARY);
    factory_ = loader_->createInstance<rclcpp_components::NodeFactory>(
      "rclcpp_components::NodeFactoryTemplate<swri_image_util::DrawPolygonNode>");
    node_ = factory_->create_node_instance(options);

    tester_ = std::make_shared<rclcpp::Node>(name + "_tester");
    image_pub_ = tester_->create_publisher<Image>(name + "/image", 10);
    drawn_sub_ = tester_->create_subscription<Image>(
      name + "/drawn", 10, [this](Image::ConstSharedPtr image) {
        if (image->encoding == encoding_) {
          drawn_ = image;
        }
      });

    executor_.add_node(node_.get_node_base_interface());
    executor_.add_node(tester_);
  }

  void TearDown() override
  {
    executor_.remove_node(tester_);
    executor_.remove_node(node_.get_node_base_interface());
    drawn_sub_.reset();
    image_pub_.reset();
    tester_.reset();
    // The node's code is in the library, so it has to go first.
    node_ = rclcpp_components::NodeInstanceWrapper();
    factory_.reset();
    loader_.reset();
  }

  /// Send the node a black 20 by 20 image with @p encoding, and return what it
  /// publishes, or nothing if it publishes nothing within @p timeout.
  cv::Mat Draw(
    std::chrono::milliseconds timeout = std::chrono::seconds(5),
    const std::string & encoding = "mono8")
  {
    const Image::SharedPtr msg = cv_bridge::CvImage(
      std_msgs::msg::Header(), encoding,
      cv::Mat::zeros(20, 20, cv_bridge::getCvType(encoding))).toImageMsg();
    const Image::ConstSharedPtr drawn = Send(*msg, timeout);
    return drawn ? cv_bridge::toCvCopy(drawn)->image : cv::Mat();
  }

  /// Send the node an image, and return what it publishes, or nothing if it
  /// publishes nothing within @p timeout.
  Image::ConstSharedPtr Send(const Image & msg, std::chrono::milliseconds timeout)
  {
    // Ignore any images that are left from the last encoding.
    encoding_ = msg.encoding;
    drawn_.reset();

    // Send the image until the node is connected and answers.
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (!drawn_ && std::chrono::steady_clock::now() < deadline) {
      image_pub_->publish(msg);
      const auto next = std::chrono::steady_clock::now() + std::chrono::milliseconds(100);
      while (!drawn_ && std::chrono::steady_clock::now() < next) {
        executor_.spin_some(std::chrono::milliseconds(10));
      }
    }
    return drawn_;
  }

  std::unique_ptr<class_loader::ClassLoader> loader_;
  std::shared_ptr<rclcpp_components::NodeFactory> factory_;
  rclcpp_components::NodeInstanceWrapper node_;
  rclcpp::Node::SharedPtr tester_;
  rclcpp::Publisher<Image>::SharedPtr image_pub_;
  rclcpp::Subscription<Image>::SharedPtr drawn_sub_;
  Image::ConstSharedPtr drawn_;
  std::string encoding_;
  rclcpp::executors::SingleThreadedExecutor executor_;
};

namespace
{
/// The polygon parameters for the points with @p xs and @p ys, drawn white by
/// default.
std::vector<rclcpp::Parameter> Polygon(
  const std::vector<int64_t> & xs, const std::vector<int64_t> & ys,
  int r = 255, int g = 255, int b = 255)
{
  return {
    rclcpp::Parameter("polygon.x", xs), rclcpp::Parameter("polygon.y", ys),
    rclcpp::Parameter("r", r), rclcpp::Parameter("g", g), rclcpp::Parameter("b", b)};
}

/// The value of each channel of a pixel.
std::vector<int> Pixel(const cv::Mat & image, int x, int y)
{
  cv::Mat pixel;
  image(cv::Rect(x, y, 1, 1)).convertTo(pixel, CV_32S);
  return std::vector<int>(pixel.ptr<int>(), pixel.ptr<int>() + pixel.channels());
}

/// The value that OpenCV converts a color to in a grayscale image.
int Gray(int depth, int r, int g, int b)
{
  cv::Mat gray;
  cv::cvtColor(
    cv::Mat(1, 1, CV_MAKETYPE(depth, 3), cv::Scalar(b, g, r)), gray, cv::COLOR_BGR2GRAY);
  return Pixel(gray, 0, 0).at(0);
}
}  // namespace

TEST_F(DrawPolygonNode, FillsThePolygon)
{
  Start(Polygon({5, 15, 15, 5}, {5, 5, 15, 15}));
  const cv::Mat drawn = Draw();
  ASSERT_FALSE(drawn.empty());
  EXPECT_EQ(255, drawn.at<uchar>(10, 10));
  EXPECT_EQ(0, drawn.at<uchar>(2, 2));
  EXPECT_EQ(0, drawn.at<uchar>(17, 17));
}

TEST_F(DrawPolygonNode, UsesTheColorOrderOfTheImage)
{
  const std::vector<std::pair<std::string, std::vector<int>>> expected = {
    {"rgb8", {200, 100, 50}},
    {"bgr8", {50, 100, 200}},
    {"rgba8", {200, 100, 50, 255}},
    {"bgra8", {50, 100, 200, 255}},
    {"rgb16", {200, 100, 50}},
    {"bgr16", {50, 100, 200}},
    {"rgba16", {200, 100, 50, 65535}},
    {"bgra16", {50, 100, 200, 65535}},
    // Without a color order, this is the same as OpenCV.
    {"8UC3", {50, 100, 200}},
    {"mono8", {Gray(CV_8U, 200, 100, 50)}},
    {"mono16", {Gray(CV_16U, 200, 100, 50)}},
    {"32FC1", {Gray(CV_32F, 200, 100, 50)}},
    // OpenCV can't convert colors of this type.
    {"16SC1", {Gray(CV_32F, 200, 100, 50)}},
  };

  Start(Polygon({5, 15, 15, 5}, {5, 5, 15, 15}, 200, 100, 50));
  for (const auto & [encoding, color] : expected) {
    SCOPED_TRACE(encoding);
    const cv::Mat drawn = Draw(std::chrono::seconds(5), encoding);
    EXPECT_FALSE(drawn.empty());
    if (!drawn.empty()) {
      EXPECT_EQ(color, Pixel(drawn, 10, 10));
      EXPECT_EQ(std::vector<int>(color.size(), 0), Pixel(drawn, 2, 2));
    }
  }
}

TEST_F(DrawPolygonNode, DrawsColorsInBayerImages)
{
  Start(Polygon({5, 15, 15, 5}, {5, 5, 15, 15}, 200, 100, 50));
  for (const std::string pattern : {"rggb", "bggr", "gbrg", "grbg"}) {
    for (const std::string depth : {"8", "16"}) {
      const std::string encoding = "bayer_" + pattern + depth;
      SCOPED_TRACE(encoding);
      const cv::Mat drawn = Draw(std::chrono::seconds(5), encoding);
      EXPECT_FALSE(drawn.empty());
      if (drawn.empty()) {
        continue;
      }

      const cv::Mat color = cv_bridge::toCvCopy(drawn_, "bgr" + depth)->image;
      // This checks each of the pixels in the pattern.
      EXPECT_EQ((std::vector<int>{50, 100, 200}), Pixel(color, 10, 10));
      EXPECT_EQ((std::vector<int>{50, 100, 200}), Pixel(color, 11, 10));
      EXPECT_EQ((std::vector<int>{50, 100, 200}), Pixel(color, 10, 11));
      EXPECT_EQ((std::vector<int>{50, 100, 200}), Pixel(color, 11, 11));
      EXPECT_EQ((std::vector<int>{0, 0, 0}), Pixel(color, 2, 2));
    }
  }
}

TEST_F(DrawPolygonNode, DrawsColorsInYuv422Images)
{
  Start(Polygon({5, 15, 15, 5}, {5, 5, 15, 15}, 200, 100, 50));
  for (const std::string encoding : {"yuv422", "yuv422_yuy2"}) {
    SCOPED_TRACE(encoding);
    const cv::Mat drawn = Draw(std::chrono::seconds(5), encoding);
    EXPECT_FALSE(drawn.empty());
    if (drawn.empty()) {
      continue;
    }

    const cv::Mat color = cv_bridge::toCvCopy(drawn_, "bgr8")->image;
    for (const cv::Point & point : {cv::Point(10, 10), cv::Point(11, 11)}) {
      const std::vector<int> pixel = Pixel(color, point.x, point.y);
      // Converting to YUV and back rounds the color.
      EXPECT_NEAR(50, pixel.at(0), 3) << point;
      EXPECT_NEAR(100, pixel.at(1), 3) << point;
      EXPECT_NEAR(200, pixel.at(2), 3) << point;
    }
    EXPECT_EQ((std::vector<int>{0, 0}), Pixel(drawn, 2, 2));
  }
}

TEST_F(DrawPolygonNode, SkipsUnsupportedEncodings)
{
  Start(Polygon({5, 15, 15, 5}, {5, 5, 15, 15}));
  // These have the right amount of data, so that isn't why they are skipped.
  const std::vector<std::pair<std::string, int>> bytes_per_20_pixels = {
    {"nv12", 30}, {"nv21", 30}, {"nv24", 60}, {"8UC2", 40}, {"8UC5", 100}, {"unknown", 20},
    {"", 20}};
  for (const auto & [encoding, bytes] : bytes_per_20_pixels) {
    SCOPED_TRACE(encoding);
    Image image;
    image.width = 20;
    image.height = 20;
    image.encoding = encoding;
    // The NV formats have extra rows for the color, instead of longer rows.
    image.step = encoding.rfind("nv", 0) == 0 ? 20 : bytes;
    image.data.resize(bytes * 20);
    Image::ConstSharedPtr drawn;
    EXPECT_NO_THROW(drawn = Send(image, std::chrono::milliseconds(300)));
    EXPECT_FALSE(drawn);
  }

  // It should still draw on images that it supports.
  EXPECT_FALSE(Draw().empty());
}

TEST_F(DrawPolygonNode, OutlinesThePolygon)
{
  std::vector<rclcpp::Parameter> parameters =
    Polygon({5, 15, 15, 5}, {5, 5, 15, 15}, 200, 100, 50);
  parameters.emplace_back("thickness", 1);
  Start(parameters);
  const cv::Mat drawn = Draw(std::chrono::seconds(5), "rgb8");
  ASSERT_FALSE(drawn.empty());
  EXPECT_EQ((std::vector<int>{200, 100, 50}), Pixel(drawn, 5, 10));
  EXPECT_EQ((std::vector<int>{0, 0, 0}), Pixel(drawn, 10, 10));
}

TEST_F(DrawPolygonNode, DrawsNothingWithoutAPolygon)
{
  Start(Polygon({}, {}));
  EXPECT_TRUE(Draw(std::chrono::seconds(1)).empty());
}

TEST_F(DrawPolygonNode, DrawsNothingWithMoreXsThanYs)
{
  Start(Polygon({5, 15, 15, 5}, {5, 5, 15}));
  EXPECT_TRUE(Draw(std::chrono::seconds(1)).empty());
}
