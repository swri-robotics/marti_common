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

class ContrastStretchNode : public testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  /// Start the node with @p parameters.
  void Start(const std::vector<rclcpp::Parameter> & parameters)
  {
    static int count = 0;
    const std::string name = "contrast_stretch_test_" + std::to_string(count++);
    rclcpp::NodeOptions options;
    options.arguments(
    {
      "--ros-args", "-r", "__node:=" + name,
      "-r", "image:=" + name + "/in",
      "-r", "normalized_image:=" + name + "/out"});
    options.parameter_overrides(parameters);

    loader_ = std::make_unique<class_loader::ClassLoader>(NODES_LIBRARY);
    factory_ = loader_->createInstance<rclcpp_components::NodeFactory>(
      "rclcpp_components::NodeFactoryTemplate<swri_image_util::ContrastStretchNode>");
    node_ = factory_->create_node_instance(options);

    tester_ = std::make_shared<rclcpp::Node>(name + "_tester");
    image_pub_ = tester_->create_publisher<Image>(name + "/in", 10);
    image_sub_ = tester_->create_subscription<Image>(
      name + "/out", 10, [this](Image::ConstSharedPtr image) {received_ = image;});

    executor_.add_node(node_.get_node_base_interface());
    executor_.add_node(tester_);
  }

  void TearDown() override
  {
    if (!tester_) {
      return;  // Already stopped, or never started.
    }
    executor_.remove_node(tester_);
    executor_.remove_node(node_.get_node_base_interface());
    image_sub_.reset();
    image_pub_.reset();
    tester_.reset();
    // The node's code is in the library, so it has to go first.
    node_ = rclcpp_components::NodeInstanceWrapper();
    factory_.reset();
    loader_.reset();
  }

  /// Send the node @p image as @p encoding, and return what it publishes, or
  /// nothing if it publishes nothing within @p timeout.
  Image::ConstSharedPtr Send(
    const cv::Mat & image, const std::string & encoding,
    std::chrono::milliseconds timeout = std::chrono::seconds(5))
  {
    received_.reset();
    const Image::SharedPtr msg =
      cv_bridge::CvImage(std_msgs::msg::Header(), encoding, image).toImageMsg();

    // Send the image until the node is connected and answers.
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (!received_ && std::chrono::steady_clock::now() < deadline) {
      image_pub_->publish(*msg);
      const auto next = std::chrono::steady_clock::now() + std::chrono::milliseconds(100);
      while (!received_ && std::chrono::steady_clock::now() < next) {
        executor_.spin_some(std::chrono::milliseconds(10));
      }
    }
    return received_;
  }

  std::unique_ptr<class_loader::ClassLoader> loader_;
  std::shared_ptr<rclcpp_components::NodeFactory> factory_;
  rclcpp_components::NodeInstanceWrapper node_;
  rclcpp::Node::SharedPtr tester_;
  rclcpp::Publisher<Image>::SharedPtr image_pub_;
  rclcpp::Subscription<Image>::SharedPtr image_sub_;
  Image::ConstSharedPtr received_;
  rclcpp::executors::SingleThreadedExecutor executor_;
};

namespace
{
/// An image with a value of 50 on its left half and 150 on its right half.
cv::Mat Halves(int type)
{
  cv::Mat image(20, 40, type, cv::Scalar::all(50));
  image(cv::Rect(20, 0, 20, 20)).setTo(cv::Scalar::all(150));
  return image;
}
}  // namespace

TEST_F(ContrastStretchNode, StretchesGrayscaleImages)
{
  Start({rclcpp::Parameter("bins", 1), rclcpp::Parameter("max_min", 255.0)});
  const Image::ConstSharedPtr stretched = Send(Halves(CV_8UC1), "mono8");
  ASSERT_TRUE(stretched);
  const cv::Mat image = cv_bridge::toCvCopy(stretched)->image;
  EXPECT_EQ(0, image.at<uchar>(10, 5));
  EXPECT_EQ(255, image.at<uchar>(10, 35));
}

TEST_F(ContrastStretchNode, KeepsBlackImagesBlack)
{
  Start({});
  const Image::ConstSharedPtr stretched = Send(cv::Mat::zeros(20, 40, CV_8UC1), "mono8");
  ASSERT_TRUE(stretched);
  EXPECT_EQ(0, cv::countNonZero(cv_bridge::toCvCopy(stretched)->image));
}

TEST_F(ContrastStretchNode, SkipsOtherEncodings)
{
  Start({});
  EXPECT_FALSE(Send(Halves(CV_8UC3), "rgb8", std::chrono::seconds(1)));
  EXPECT_FALSE(Send(Halves(CV_16UC1), "mono16", std::chrono::seconds(1)));

  // The node still works afterward.
  EXPECT_TRUE(Send(Halves(CV_8UC1), "mono8"));
}
