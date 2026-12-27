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
#include <cstdarg>
#include <cstdio>
#include <filesystem>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <class_loader/class_loader.hpp>
#ifdef USE_CVBRIDGE_H_FILES
#include "cv_bridge/cv_bridge.h"
#else
#include <cv_bridge/cv_bridge.hpp>
#endif
#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/node_factory.hpp>
#include <sensor_msgs/msg/image.hpp>

#include "gtest/gtest.h"
#include "rcutils/logging.h"

using sensor_msgs::msg::Image;

namespace
{
// Every message logged while a test runs.
std::mutex log_mutex;
std::vector<std::string> log_messages;

void CaptureLog(
  const rcutils_log_location_t *, int, const char *, rcutils_time_point_value_t,
  const char * format, va_list * args)
{
  va_list copy;
  va_copy(copy, *args);
  char message[1024];
  std::vsnprintf(message, sizeof(message), format, copy);
  va_end(copy);
  std::lock_guard<std::mutex> lock(log_mutex);
  log_messages.emplace_back(message);
}

bool Logged(const std::string & text)
{
  std::lock_guard<std::mutex> lock(log_mutex);
  for (const auto & message : log_messages) {
    if (message.find(text) != std::string::npos) {
      return true;
    }
  }
  return false;
}
}  // namespace

class NormalizationImageNode : public testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  /// Start a NormalizationImageNode that averages two images into @p filename,
  /// using one of every @p num_to_skip images.
  void Start(const std::string & filename, int64_t num_to_skip)
  {
    static int count = 0;
    const std::string name = "normalization_image_test_" + std::to_string(count++);
    rclcpp::NodeOptions options;
    options.arguments({"--ros-args", "-r", "image:=" + name + "/image"});
    options.parameter_overrides(
    {
      rclcpp::Parameter("filename", filename),
      rclcpp::Parameter("max_num_to_average", 2),
      rclcpp::Parameter("num_to_skip", num_to_skip)});

    previous_handler_ = rcutils_logging_get_output_handler();
    rcutils_logging_set_output_handler(CaptureLog);

    loader_ = std::make_unique<class_loader::ClassLoader>(NODES_LIBRARY);
    factory_ = loader_->createInstance<rclcpp_components::NodeFactory>(
      "rclcpp_components::NodeFactoryTemplate<swri_image_util::NormalizationImageNode>");
    node_ = factory_->create_node_instance(options);

    tester_ = std::make_shared<rclcpp::Node>(name + "_tester");
    image_pub_ = tester_->create_publisher<Image>(name + "/image", 10);

    executor_.add_node(node_.get_node_base_interface());
    executor_.add_node(tester_);
  }

  void TearDown() override
  {
    executor_.remove_node(tester_);
    executor_.remove_node(node_.get_node_base_interface());
    image_pub_.reset();
    tester_.reset();
    // The node's code is in the library, so it has to go first.
    node_ = rclcpp_components::NodeInstanceWrapper();
    factory_.reset();
    loader_.reset();

    rcutils_logging_set_output_handler(previous_handler_);
    std::lock_guard<std::mutex> lock(log_mutex);
    log_messages.clear();
  }

  /// An image that the node can use.
  static Image GrayImage()
  {
    return *cv_bridge::CvImage(
      std_msgs::msg::Header(), "mono8", cv::Mat(60, 80, CV_8UC1, cv::Scalar(100))).toImageMsg();
  }

  /// Send the node images until @p done is true, for up to 5 seconds.
  template<typename Done>
  void SendImagesUntil(Done done, const Image & image = GrayImage())
  {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (!done() && std::chrono::steady_clock::now() < deadline) {
      image_pub_->publish(image);
      executor_.spin_some(std::chrono::milliseconds(50));
    }
  }

  /// A path for an image in a new, empty directory.
  static std::string NewImagePath(const std::string & name)
  {
    const std::filesystem::path directory =
      std::filesystem::path(testing::TempDir()) / ("normalization_image_test_" + name);
    std::filesystem::remove_all(directory);
    std::filesystem::create_directories(directory);
    return (directory / "normalization.png").string();
  }

  rcutils_logging_output_handler_t previous_handler_ = nullptr;
  std::unique_ptr<class_loader::ClassLoader> loader_;
  std::shared_ptr<rclcpp_components::NodeFactory> factory_;
  rclcpp_components::NodeInstanceWrapper node_;
  rclcpp::Node::SharedPtr tester_;
  rclcpp::Publisher<Image>::SharedPtr image_pub_;
  rclcpp::executors::SingleThreadedExecutor executor_;
};

TEST_F(NormalizationImageNode, UsesItsOptions)
{
  // The image is only written if the remapped topic, filename and
  // max_num_to_average from the options are used.
  const std::string path = NewImagePath("options");
  Start(path, 1);
  SendImagesUntil([&] {return std::filesystem::exists(path);});
  ASSERT_TRUE(std::filesystem::exists(path));
  EXPECT_EQ(cv::Size(80, 60), cv::imread(path).size());
}

TEST_F(NormalizationImageNode, UsesEveryImageWhenSkippingNone)
{
  const std::string path = NewImagePath("skip_none");
  Start(path, 0);
  SendImagesUntil([&] {return std::filesystem::exists(path);});
  EXPECT_TRUE(std::filesystem::exists(path));
}

TEST_F(NormalizationImageNode, ReportsAFailedWrite)
{
  // The directory doesn't exist, so imwrite() fails without throwing.
  const std::string path = NewImagePath("failed") + ".missing/normalization.png";
  Start(path, 1);
  SendImagesUntil([] {return Logged("Failed to save the normalization image");});
  EXPECT_TRUE(Logged("Failed to save the normalization image"));
  EXPECT_FALSE(Logged("Successfully wrote"));
}

TEST_F(NormalizationImageNode, SkipsImagesThatItCannotRead)
{
  const std::string path = NewImagePath("unreadable");
  Start(path, 1);
  Image image = GrayImage();
  image.encoding = "unknown";
  const auto skipped = [] {return Logged("Can't use a");};
  EXPECT_NO_THROW(SendImagesUntil(skipped, image));
  EXPECT_TRUE(skipped());
  image = GrayImage();
  image.data.resize(10);
  int sent = 0;
  EXPECT_NO_THROW(SendImagesUntil([&sent] {return ++sent > 5;}, image));

  // It doesn't count them, so it still needs two images.
  EXPECT_FALSE(Logged("Got image"));
  SendImagesUntil([&] {return std::filesystem::exists(path);});
  EXPECT_TRUE(std::filesystem::exists(path));
}

TEST_F(NormalizationImageNode, ReportsImagesThatItCannotAverage)
{
  const std::string path = NewImagePath("empty");
  Start(path, 1);
  // This can be read, but doesn't have any pixels.
  Image image;
  image.encoding = "mono8";
  const auto failed = [] {return Logged("Failed to generate a normalization image");};
  EXPECT_NO_THROW(SendImagesUntil(failed, image));
  EXPECT_TRUE(failed());
  EXPECT_FALSE(std::filesystem::exists(path));
}
