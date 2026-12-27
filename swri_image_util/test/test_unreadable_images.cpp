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
#include <cstddef>
#include <cstdint>
#include <memory>
#include <ostream>
#include <set>
#include <string>
#include <vector>

#include <class_loader/class_loader.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/node_factory.hpp>
#include <sensor_msgs/msg/image.hpp>

#include "gtest/gtest.h"

using sensor_msgs::msg::Image;

namespace
{
struct NodeCase
{
  std::string name;
  std::string input;
  std::string output;
  std::vector<rclcpp::Parameter> parameters = {};
};

void PrintTo(const NodeCase & node, std::ostream * out)
{
  *out << node.name;
}

/// A gradient, with its name in the header so that it can be recognized.
Image MakeImage(
  const std::string & name, const std::string & encoding, uint32_t width, uint32_t height,
  uint32_t bytes_per_pixel)
{
  Image image;
  image.header.frame_id = name;
  image.encoding = encoding;
  image.width = width;
  image.height = height;
  image.step = width * bytes_per_pixel;
  image.data.resize(image.step * height);
  for (size_t i = 0; i < image.data.size(); ++i) {
    image.data[i] = static_cast<uint8_t>(i);
  }
  return image;
}
}  // namespace

/// Sends images that can't be read to each of the nodes that subscribes to one.
class UnreadableImages : public testing::TestWithParam<NodeCase>
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  void SetUp() override
  {
    const std::string name = "unreadable_images_" + GetParam().name;
    rclcpp::NodeOptions options;
    options.arguments(
    {
      "--ros-args", "-r", "__node:=" + name,
      "-r", GetParam().input + ":=" + name + "/in",
      "-r", GetParam().output + ":=" + name + "/out"});
    options.parameter_overrides(GetParam().parameters);

    loader_ = std::make_unique<class_loader::ClassLoader>(NODES_LIBRARY);
    factory_ = loader_->createInstance<rclcpp_components::NodeFactory>(
      "rclcpp_components::NodeFactoryTemplate<swri_image_util::" + GetParam().name + ">");
    node_ = factory_->create_node_instance(options);

    tester_ = std::make_shared<rclcpp::Node>(name + "_tester");
    image_pub_ = tester_->create_publisher<Image>(name + "/in", 10);
    image_sub_ = tester_->create_subscription<Image>(
      name + "/out", 10, [this](Image::ConstSharedPtr image) {
        received_.insert(image->header.frame_id);
      });

    executor_.add_node(node_.get_node_base_interface());
    executor_.add_node(tester_);
  }

  void TearDown() override
  {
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

  void Spin(std::chrono::milliseconds duration)
  {
    const auto end = std::chrono::steady_clock::now() + duration;
    while (std::chrono::steady_clock::now() < end) {
      executor_.spin_some(std::chrono::milliseconds(10));
    }
  }

  /// Sends an image until the node publishes the result.
  bool Uses(const Image & image)
  {
    const std::string & name = image.header.frame_id;
    for (int i = 0; i < 50 && received_.count(name) == 0; ++i) {
      image_pub_->publish(image);
      Spin(std::chrono::milliseconds(100));
    }
    return received_.count(name) > 0;
  }

  /// Checks that the node can still use an ordinary image.
  bool Works(const std::string & name)
  {
    return Uses(MakeImage(name, "mono8", 40, 20, 1));
  }

  std::unique_ptr<class_loader::ClassLoader> loader_;
  std::shared_ptr<rclcpp_components::NodeFactory> factory_;
  rclcpp_components::NodeInstanceWrapper node_;
  rclcpp::Node::SharedPtr tester_;
  rclcpp::Publisher<Image>::SharedPtr image_pub_;
  rclcpp::Subscription<Image>::SharedPtr image_sub_;
  /// The names of the images that the node published.
  std::set<std::string> received_;
  rclcpp::executors::SingleThreadedExecutor executor_;
};

TEST_P(UnreadableImages, AreSkipped)
{
  // This also waits for the node to be connected.
  ASSERT_TRUE(Works("before"));

  std::vector<Image> images = {
    MakeImage("unknown encoding", "unknown", 40, 20, 1),
    MakeImage("no encoding", "", 40, 20, 1),
    MakeImage("too little data", "mono8", 40, 20, 1),
    MakeImage("too much data", "mono8", 40, 20, 1),
    MakeImage("short rows", "mono8", 40, 20, 1),
    MakeImage("huge size", "mono8", 40, 20, 1),
  };
  images[2].data.resize(100);
  images[3].data.resize(10000);
  images[4].step = 10;
  images[5].width = images[5].height = 0xFFFFFFFF;
  for (const Image & image : images) {
    SCOPED_TRACE(image.header.frame_id);
    image_pub_->publish(image);
    EXPECT_NO_THROW(Spin(std::chrono::milliseconds(100)));
    EXPECT_EQ(0u, received_.count(image.header.frame_id));
  }

  // Nodes can use some of these, but none of them should stop a node.
  images = {
    MakeImage("empty", "mono8", 0, 0, 1),
    MakeImage("no rows", "mono8", 40, 0, 1),
    MakeImage("one pixel", "mono8", 1, 1, 1),
    MakeImage("five channels", "8UC5", 40, 20, 5),
    MakeImage("signed", "32SC1", 40, 20, 4),
    MakeImage("bayer", "bayer_rggb16", 40, 20, 2),
    MakeImage("yuv", "yuv422", 40, 20, 2),
  };
  for (const Image & image : images) {
    SCOPED_TRACE(image.header.frame_id);
    image_pub_->publish(image);
    EXPECT_NO_THROW(Spin(std::chrono::milliseconds(100)));
  }

  EXPECT_TRUE(Works("after"));
}

INSTANTIATE_TEST_SUITE_P(
  Nodes, UnreadableImages, testing::Values(
    NodeCase{"ContrastStretchNode", "image", "normalized_image"},
    NodeCase{"CrosshairsNode", "image", "crosshairs_image"},
    NodeCase{"DrawPolygonNode", "image_in", "image_out",
      {rclcpp::Parameter("polygon.x", std::vector<int64_t>{5, 15, 15}),
        rclcpp::Parameter("polygon.y", std::vector<int64_t>{5, 5, 15})}},
    NodeCase{"DrawTextNode", "image", "stamped_image"},
    NodeCase{"NormalizeResponseNode", "image", "normalized_image"},
    NodeCase{"ReplaceColorsNode", "image", "modified_image"},
    NodeCase{"RotateImageNode", "image", "rotated_image", {rclcpp::Parameter("angle", 90.0)}},
    NodeCase{"ScaleImageNode", "image", "scaled_image", {rclcpp::Parameter("scale", 0.5)}},
    NodeCase{"WarpImageNode", "image", "warped_image",
      {rclcpp::Parameter("transform", std::vector<double>{1, 0, 0, 0, 1, 0, 0, 0, 1})}}),
  [](const auto & info) {return info.param.name;});

/// Sends images with unusual sizes to a node that should use them.
class UnusualSizes : public UnreadableImages {};

TEST_P(UnusualSizes, AreUsed)
{
  EXPECT_TRUE(Uses(MakeImage("one row", "mono8", 40, 1, 1)));
  EXPECT_TRUE(Uses(MakeImage("three rows", "mono8", 40, 3, 1)));
  // This needs more scratch space than the node used to have.
  EXPECT_TRUE(Uses(MakeImage("wide", "mono8", 3000000, 1, 1)));
  EXPECT_TRUE(Works("after"));
}

INSTANTIATE_TEST_SUITE_P(
  Nodes, UnusualSizes, testing::Values(
    NodeCase{"NormalizeResponseNode", "image", "normalized_image"}),
  [](const auto & info) {return info.param.name;});
