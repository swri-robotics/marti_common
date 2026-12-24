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

class ReplaceColorsNode : public testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  /// Start a ReplaceColorsNode with @p parameters.
  void Start(const std::vector<rclcpp::Parameter> & parameters)
  {
    static int count = 0;
    const std::string name = "replace_colors_test_" + std::to_string(count++);
    rclcpp::NodeOptions options;
    options.arguments(
    {
      "--ros-args", "-r", "__node:=" + name,
      "-r", "image:=" + name + "/image",
      "-r", "modified_image:=" + name + "/modified"});
    options.parameter_overrides(parameters);

    loader_ = std::make_unique<class_loader::ClassLoader>(NODES_LIBRARY);
    factory_ = loader_->createInstance<rclcpp_components::NodeFactory>(
      "rclcpp_components::NodeFactoryTemplate<swri_image_util::ReplaceColorsNode>");
    node_ = factory_->create_node_instance(options);

    tester_ = std::make_shared<rclcpp::Node>(name + "_tester");
    image_pub_ = tester_->create_publisher<Image>(name + "/image", 10);
    modified_sub_ = tester_->create_subscription<Image>(
      name + "/modified", 10, [this](Image::ConstSharedPtr image) {modified_ = image;});

    executor_.add_node(node_.get_node_base_interface());
    executor_.add_node(tester_);
  }

  void TearDown() override
  {
    executor_.remove_node(tester_);
    executor_.remove_node(node_.get_node_base_interface());
    modified_sub_.reset();
    image_pub_.reset();
    tester_.reset();
    // The node's code is in the library, so it has to go first.
    node_ = rclcpp_components::NodeInstanceWrapper();
    factory_.reset();
    loader_.reset();
  }

  /// Send the node a row of the gray values @p grays, and return the modified
  /// message, or nothing if it publishes nothing within 5 seconds.
  Image::ConstSharedPtr Modify(const std::vector<uchar> & grays)
  {
    cv::Mat image(1, static_cast<int>(grays.size()), CV_8UC1);
    for (size_t i = 0; i < grays.size(); ++i) {
      image.at<uchar>(0, static_cast<int>(i)) = grays[i];
    }
    const Image::SharedPtr msg =
      cv_bridge::CvImage(std_msgs::msg::Header(), "mono8", image).toImageMsg();

    // Send the image until the node is connected and answers.
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (!modified_ && std::chrono::steady_clock::now() < deadline) {
      image_pub_->publish(*msg);
      const auto next = std::chrono::steady_clock::now() + std::chrono::milliseconds(100);
      while (!modified_ && std::chrono::steady_clock::now() < next) {
        executor_.spin_some(std::chrono::milliseconds(10));
      }
    }
    return modified_;
  }

  std::unique_ptr<class_loader::ClassLoader> loader_;
  std::shared_ptr<rclcpp_components::NodeFactory> factory_;
  rclcpp_components::NodeInstanceWrapper node_;
  rclcpp::Node::SharedPtr tester_;
  rclcpp::Publisher<Image>::SharedPtr image_pub_;
  rclcpp::Subscription<Image>::SharedPtr modified_sub_;
  Image::ConstSharedPtr modified_;
  rclcpp::executors::SingleThreadedExecutor executor_;
};

namespace
{
/// The color of pixel @p x of @p image, as {red, green, blue}.
cv::Vec3b Rgb(const Image & image, int x)
{
  EXPECT_EQ("rgb8", image.encoding);
  return cv_bridge::toCvCopy(image, "rgb8")->image.at<cv::Vec3b>(0, x);
}
}  // namespace

TEST_F(ReplaceColorsNode, UsesTheColormapsColors)
{
  // Autumn runs from red to yellow.
  Start({rclcpp::Parameter("colormap", "autumn")});
  const Image::ConstSharedPtr modified = Modify({0, 255});
  ASSERT_TRUE(modified);
  EXPECT_EQ(cv::Vec3b(255, 0, 0), Rgb(*modified, 0));
  EXPECT_EQ(cv::Vec3b(255, 255, 0), Rgb(*modified, 1));
}

TEST_F(ReplaceColorsNode, UsesTheGivenColors)
{
  Start({rclcpp::Parameter("colors", std::vector<int64_t>{10, 1, 2, 3})});
  const Image::ConstSharedPtr modified = Modify({10, 20});
  ASSERT_TRUE(modified);
  EXPECT_EQ(cv::Vec3b(1, 2, 3), Rgb(*modified, 0));
  EXPECT_EQ(cv::Vec3b(20, 20, 20), Rgb(*modified, 1));
}

TEST_F(ReplaceColorsNode, ReplacesTheColormapsColorsWithTheGivenOnes)
{
  const std::vector<int64_t> colors = {255, 1, 2, 3};
  Start({rclcpp::Parameter("colormap", "autumn"), rclcpp::Parameter("colors", colors)});
  const Image::ConstSharedPtr modified = Modify({0, 255});
  ASSERT_TRUE(modified);
  EXPECT_EQ(cv::Vec3b(255, 0, 0), Rgb(*modified, 0));
  EXPECT_EQ(cv::Vec3b(1, 2, 3), Rgb(*modified, 1));
}
