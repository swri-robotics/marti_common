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
#include <vector>

#include <class_loader/class_loader.hpp>
#ifdef USE_CVBRIDGE_H_FILES
#include "cv_bridge/cv_bridge.h"
#else
#include <cv_bridge/cv_bridge.hpp>
#endif
#include <opencv2/core.hpp>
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
      name + "/drawn", 10, [this](Image::ConstSharedPtr image) {drawn_ = image;});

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

  /// Send the node a black 20 by 20 grayscale image, and return what it
  /// publishes, or nothing if it publishes nothing within @p timeout.
  cv::Mat Draw(std::chrono::milliseconds timeout = std::chrono::seconds(5))
  {
    const Image::SharedPtr msg = cv_bridge::CvImage(
      std_msgs::msg::Header(), "mono8", cv::Mat::zeros(20, 20, CV_8UC1)).toImageMsg();

    // Send the image until the node is connected and answers.
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (!drawn_ && std::chrono::steady_clock::now() < deadline) {
      image_pub_->publish(*msg);
      const auto next = std::chrono::steady_clock::now() + std::chrono::milliseconds(100);
      while (!drawn_ && std::chrono::steady_clock::now() < next) {
        executor_.spin_some(std::chrono::milliseconds(10));
      }
    }
    return drawn_ ? cv_bridge::toCvCopy(drawn_)->image : cv::Mat();
  }

  std::unique_ptr<class_loader::ClassLoader> loader_;
  std::shared_ptr<rclcpp_components::NodeFactory> factory_;
  rclcpp_components::NodeInstanceWrapper node_;
  rclcpp::Node::SharedPtr tester_;
  rclcpp::Publisher<Image>::SharedPtr image_pub_;
  rclcpp::Subscription<Image>::SharedPtr drawn_sub_;
  Image::ConstSharedPtr drawn_;
  rclcpp::executors::SingleThreadedExecutor executor_;
};

namespace
{
/// The polygon parameters for the points with @p xs and @p ys, drawn white.
std::vector<rclcpp::Parameter> Polygon(
  const std::vector<int64_t> & xs, const std::vector<int64_t> & ys)
{
  return {
    rclcpp::Parameter("polygon.x", xs), rclcpp::Parameter("polygon.y", ys),
    rclcpp::Parameter("r", 255), rclcpp::Parameter("g", 255), rclcpp::Parameter("b", 255)};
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
