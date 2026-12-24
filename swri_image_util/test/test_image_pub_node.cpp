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
#include <filesystem>
#include <memory>
#include <stdexcept>
#include <string>

#include <class_loader/class_loader.hpp>
#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/node_factory.hpp>
#include <sensor_msgs/msg/image.hpp>

#include "gtest/gtest.h"

using sensor_msgs::msg::Image;

class ImagePubNode : public testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  void SetUp() override
  {
    loader_ = std::make_unique<class_loader::ClassLoader>(NODES_LIBRARY);
    factory_ = loader_->createInstance<rclcpp_components::NodeFactory>(
      "rclcpp_components::NodeFactoryTemplate<swri_image_util::ImagePubNode>");
  }

  void TearDown() override
  {
    // The node's code is in the library, so it has to go first.
    node_ = rclcpp_components::NodeInstanceWrapper();
    factory_.reset();
    loader_.reset();
  }

  /// Create an ImagePubNode that publishes @p image_file on @p topic.
  void Create(const std::string & image_file, const std::string & topic)
  {
    rclcpp::NodeOptions options;
    options.arguments({"--ros-args", "-r", "image:=" + topic});
    options.parameter_overrides({rclcpp::Parameter("image_file", image_file)});
    node_ = factory_->create_node_instance(options);
  }

  std::unique_ptr<class_loader::ClassLoader> loader_;
  std::shared_ptr<rclcpp_components::NodeFactory> factory_;
  rclcpp_components::NodeInstanceWrapper node_;
};

TEST_F(ImagePubNode, FailsToLoadWithoutShuttingDownRos)
{
  EXPECT_THROW(
    Create("/nonexistent/image_pub_test.png", "image_pub_test_missing"), std::runtime_error);
  EXPECT_TRUE(rclcpp::ok());
}

TEST_F(ImagePubNode, PublishesTheImage)
{
  const std::string path =
    (std::filesystem::path(testing::TempDir()) / "image_pub_test.png").string();
  ASSERT_TRUE(cv::imwrite(path, cv::Mat(6, 8, CV_8UC3, cv::Scalar(10, 20, 30))));
  Create(path, "image_pub_test_image");

  Image::ConstSharedPtr received;
  auto tester = std::make_shared<rclcpp::Node>("image_pub_test_tester");
  auto sub = tester->create_subscription<Image>(
    "image_pub_test_image", rclcpp::QoS(2).transient_local(),
    [&](Image::ConstSharedPtr image) {received = image;});

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node_.get_node_base_interface());
  executor.add_node(tester);
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (!received && std::chrono::steady_clock::now() < deadline) {
    executor.spin_some(std::chrono::milliseconds(50));
  }
  executor.remove_node(tester);
  executor.remove_node(node_.get_node_base_interface());

  ASSERT_TRUE(received);
  EXPECT_EQ("bgr8", received->encoding);
  EXPECT_EQ(8u, received->width);
  EXPECT_EQ(6u, received->height);
}
