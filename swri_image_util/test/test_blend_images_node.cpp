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

class BlendImagesNode : public testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  /// Start a BlendImagesNode with an alpha of 0.5, masking the color
  /// (@p r, @p g, @p b), or nothing if any of them is negative.
  void Start(double r, double g, double b)
  {
    static int count = 0;
    const std::string name = "blend_images_test_" + std::to_string(count++);

    rclcpp::NodeOptions options;
    options.arguments(
    {
      "--ros-args", "-r", "__node:=" + name,
      "-r", "base_image:=" + name + "/base",
      "-r", "top_image:=" + name + "/top",
      "-r", "blended_image:=" + name + "/blended"});
    options.parameter_overrides({{"alpha", 0.5}, {"mask_r", r}, {"mask_g", g}, {"mask_b", b}});

    loader_ = std::make_unique<class_loader::ClassLoader>(NODES_LIBRARY);
    factory_ = loader_->createInstance<rclcpp_components::NodeFactory>(
      "rclcpp_components::NodeFactoryTemplate<swri_image_util::BlendImagesNode>");
    node_ = factory_->create_node_instance(options);

    tester_ = std::make_shared<rclcpp::Node>(name + "_tester");
    base_pub_ = tester_->create_publisher<Image>(name + "/base", 10);
    top_pub_ = tester_->create_publisher<Image>(name + "/top", 10);
    blended_sub_ = tester_->create_subscription<Image>(
      name + "/blended", 10, [this](Image::ConstSharedPtr image) {blended_.push_back(image);});

    executor_.add_node(node_.get_node_base_interface());
    executor_.add_node(tester_);
  }

  void TearDown() override
  {
    executor_.remove_node(tester_);
    executor_.remove_node(node_.get_node_base_interface());
    blended_sub_.reset();
    top_pub_.reset();
    base_pub_.reset();
    tester_.reset();
    // The node's code is in the library, so it has to go first.
    node_ = rclcpp_components::NodeInstanceWrapper();
    factory_.reset();
    loader_.reset();
  }

  /// Send the node a base and a top image, and return what it publishes, or
  /// nothing if it publishes nothing for @p timeout.
  Image::ConstSharedPtr Blend(
    const cv::Mat & base, const std::string & base_encoding,
    const cv::Mat & top, const std::string & top_encoding,
    std::chrono::milliseconds timeout = std::chrono::seconds(5))
  {
    std_msgs::msg::Header header;
    header.stamp = rclcpp::Time(++seconds_, 0);
    const Image::SharedPtr base_msg = cv_bridge::CvImage(header, base_encoding, base).toImageMsg();
    const Image::SharedPtr top_msg = cv_bridge::CvImage(header, top_encoding, top).toImageMsg();

    // Send the images until the node is connected and answers.
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < deadline) {
      base_pub_->publish(*base_msg);
      top_pub_->publish(*top_msg);
      const auto next = std::chrono::steady_clock::now() + std::chrono::milliseconds(100);
      while (std::chrono::steady_clock::now() < next) {
        executor_.spin_some(std::chrono::milliseconds(10));
        for (const auto & image : blended_) {
          if (rclcpp::Time(image->header.stamp) == rclcpp::Time(header.stamp)) {
            return image;
          }
        }
      }
    }
    return nullptr;
  }

  std::unique_ptr<class_loader::ClassLoader> loader_;
  std::shared_ptr<rclcpp_components::NodeFactory> factory_;
  rclcpp_components::NodeInstanceWrapper node_;
  rclcpp::Node::SharedPtr tester_;
  rclcpp::Publisher<Image>::SharedPtr base_pub_;
  rclcpp::Publisher<Image>::SharedPtr top_pub_;
  rclcpp::Subscription<Image>::SharedPtr blended_sub_;
  std::vector<Image::ConstSharedPtr> blended_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  int32_t seconds_ = 0;
};

namespace
{
const cv::Size kSize(4, 2);

/// A @p type image of @p background with its left half set to @p left.
cv::Mat Halves(int type, const cv::Scalar & background, const cv::Scalar & left)
{
  cv::Mat image(kSize, type, background);
  image(cv::Rect(0, 0, 2, 2)).setTo(left);
  return image;
}

/// The color pixel at (@p x, 0) of @p image.
cv::Vec3b Pixel(const Image & image, int x)
{
  return cv_bridge::toCvCopy(image)->image.at<cv::Vec3b>(0, x);
}
}  // namespace

TEST_F(BlendImagesNode, MasksBgrImagesInBgrOrder)
{
  Start(255.0, 0.0, 0.0);
  const cv::Mat base(kSize, CV_8UC3, cv::Scalar(100, 100, 100));
  const cv::Mat top = Halves(CV_8UC3, cv::Scalar(0, 0, 0), cv::Scalar(0, 0, 255));
  const Image::ConstSharedPtr blended = Blend(base, "bgr8", top, "bgr8");
  ASSERT_TRUE(blended);
  EXPECT_EQ("bgr8", blended->encoding);
  EXPECT_EQ(cv::Vec3b(50, 50, 178), Pixel(*blended, 0));
  EXPECT_EQ(cv::Vec3b(100, 100, 100), Pixel(*blended, 3));
}

TEST_F(BlendImagesNode, MasksRgbImagesInRgbOrder)
{
  Start(255.0, 0.0, 0.0);
  const cv::Mat base(kSize, CV_8UC3, cv::Scalar(100, 100, 100));
  const cv::Mat top = Halves(CV_8UC3, cv::Scalar(0, 0, 0), cv::Scalar(255, 0, 0));
  const Image::ConstSharedPtr blended = Blend(base, "rgb8", top, "rgb8");
  ASSERT_TRUE(blended);
  EXPECT_EQ("rgb8", blended->encoding);
  EXPECT_EQ(cv::Vec3b(178, 50, 50), Pixel(*blended, 0));
  EXPECT_EQ(cv::Vec3b(100, 100, 100), Pixel(*blended, 3));
}

TEST_F(BlendImagesNode, MasksGrayscaleImagesInColor)
{
  Start(200.0, 200.0, 200.0);
  const cv::Mat base(kSize, CV_8UC1, cv::Scalar(100));
  const cv::Mat top = Halves(CV_8UC1, cv::Scalar(0), cv::Scalar(200));
  const Image::ConstSharedPtr blended = Blend(base, "mono8", top, "mono8");
  ASSERT_TRUE(blended);
  EXPECT_EQ("bgr8", blended->encoding);
  EXPECT_EQ(cv::Vec3b(150, 150, 150), Pixel(*blended, 0));
  EXPECT_EQ(cv::Vec3b(100, 100, 100), Pixel(*blended, 3));
}

TEST_F(BlendImagesNode, MasksNothingInGrayscaleForAColor)
{
  Start(200.0, 0.0, 0.0);
  const cv::Mat base(kSize, CV_8UC1, cv::Scalar(100));
  const cv::Mat top = Halves(CV_8UC1, cv::Scalar(0), cv::Scalar(200));
  const Image::ConstSharedPtr blended = Blend(base, "mono8", top, "mono8");
  ASSERT_TRUE(blended);
  EXPECT_EQ("bgr8", blended->encoding);
  EXPECT_EQ(cv::Vec3b(100, 100, 100), Pixel(*blended, 0));
}

TEST_F(BlendImagesNode, BlendsWithoutAMask)
{
  Start(-1.0, -1.0, -1.0);
  const cv::Mat base(kSize, CV_8UC1, cv::Scalar(100));
  const cv::Mat top(kSize, CV_8UC1, cv::Scalar(200));
  const Image::ConstSharedPtr blended = Blend(base, "mono8", top, "mono8");
  ASSERT_TRUE(blended);
  EXPECT_EQ("mono8", blended->encoding);
  EXPECT_EQ(150, cv_bridge::toCvCopy(*blended)->image.at<uchar>(0, 0));
}

TEST_F(BlendImagesNode, SkipsImagesItCannotConvert)
{
  Start(-1.0, -1.0, -1.0);
  const cv::Mat base(kSize, CV_8UC1, cv::Scalar(100));

  // A plain 3 channel image has no color format to convert to grayscale from.
  const cv::Mat bad_top(kSize, CV_8UC3, cv::Scalar(1, 2, 3));
  EXPECT_FALSE(Blend(base, "mono8", bad_top, "8UC3", std::chrono::seconds(1)));

  const cv::Mat top(kSize, CV_8UC1, cv::Scalar(200));
  EXPECT_TRUE(Blend(base, "mono8", top, "mono8"));
}
