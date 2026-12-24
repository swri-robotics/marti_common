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
#include <stdexcept>
#include <string>
#include <vector>

#include <class_loader/class_loader.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/node_factory.hpp>
#include <sensor_msgs/msg/image.hpp>

#include "gtest/gtest.h"

using sensor_msgs::msg::Image;

class DummyImagePublisherNode : public testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  void SetUp() override
  {
    loader_ = std::make_unique<class_loader::ClassLoader>(NODES_LIBRARY);
    factory_ = loader_->createInstance<rclcpp_components::NodeFactory>(
      "rclcpp_components::NodeFactoryTemplate<swri_image_util::DummyImagePublisherNode>");
  }

  void TearDown() override
  {
    // The node's code is in the library, so it has to go first.
    node_ = rclcpp_components::NodeInstanceWrapper();
    factory_.reset();
    loader_.reset();
  }

  /// Create a DummyImagePublisherNode with @p parameters, publishing 4 by 2
  /// images at 20 Hz unless they say otherwise.
  void Create(std::vector<rclcpp::Parameter> parameters)
  {
    static int count = 0;
    topic_ = "dummy_image_test_" + std::to_string(count++);
    parameters.insert(
      parameters.begin(),
      {rclcpp::Parameter("width", 4), rclcpp::Parameter("height", 2),
        rclcpp::Parameter("rate", 20.0)});
    rclcpp::NodeOptions options;
    options.arguments({"--ros-args", "-r", "image:=" + topic_});
    options.parameter_overrides(parameters);
    node_ = factory_->create_node_instance(options);
  }

  /// The first image the node publishes, or nothing if it publishes nothing
  /// within @p timeout.
  Image::ConstSharedPtr Receive(std::chrono::milliseconds timeout = std::chrono::seconds(5))
  {
    Image::ConstSharedPtr received;
    auto tester = std::make_shared<rclcpp::Node>(topic_ + "_tester");
    auto sub = tester->create_subscription<Image>(
      topic_, 10, [&](Image::ConstSharedPtr image) {received = image;});

    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node_.get_node_base_interface());
    executor.add_node(tester);
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (!received && std::chrono::steady_clock::now() < deadline) {
      executor.spin_some(std::chrono::milliseconds(10));
    }
    executor.remove_node(tester);
    executor.remove_node(node_.get_node_base_interface());
    return received;
  }

  std::string topic_;
  std::unique_ptr<class_loader::ClassLoader> loader_;
  std::shared_ptr<rclcpp_components::NodeFactory> factory_;
  rclcpp_components::NodeInstanceWrapper node_;
};

TEST_F(DummyImagePublisherNode, SizesColorImages)
{
  Create({rclcpp::Parameter("encoding", "rgb8")});
  const Image::ConstSharedPtr image = Receive();
  ASSERT_TRUE(image);
  EXPECT_EQ("rgb8", image->encoding);
  EXPECT_EQ(12u, image->step);
  EXPECT_EQ(24u, image->data.size());
}

TEST_F(DummyImagePublisherNode, Sizes16BitImages)
{
  Create({rclcpp::Parameter("encoding", "mono16")});
  const Image::ConstSharedPtr image = Receive();
  ASSERT_TRUE(image);
  EXPECT_EQ(8u, image->step);
  EXPECT_EQ(16u, image->data.size());
}

TEST_F(DummyImagePublisherNode, SizesGrayscaleImages)
{
  Create({});
  const Image::ConstSharedPtr image = Receive();
  ASSERT_TRUE(image);
  EXPECT_EQ("mono8", image->encoding);
  EXPECT_EQ(4u, image->step);
  EXPECT_EQ(8u, image->data.size());
}

TEST_F(DummyImagePublisherNode, PublishesNothingForAnUnknownEncoding)
{
  Create({rclcpp::Parameter("encoding", "no_such_encoding")});
  EXPECT_FALSE(Receive(std::chrono::seconds(1)));
}

TEST_F(DummyImagePublisherNode, StampsImagesWithTheNodesClock)
{
  // Simulated time stays at 0 until something publishes the clock.
  Create({rclcpp::Parameter("use_sim_time", true)});
  const Image::ConstSharedPtr image = Receive();
  ASSERT_TRUE(image);
  EXPECT_EQ(0, image->header.stamp.sec);
  EXPECT_EQ(0u, image->header.stamp.nanosec);
}

TEST_F(DummyImagePublisherNode, RejectsRatesThatAreNotPositive)
{
  // rclcpp also rejects the timer these would make, but without naming the
  // rate.
  for (const double rate : {0.0, -1.0}) {
    try {
      Create({rclcpp::Parameter("rate", rate)});
      ADD_FAILURE() << "A rate of " << rate << " was accepted";
    } catch (const std::invalid_argument & e) {
      EXPECT_NE(std::string::npos, std::string(e.what()).find("positive rate")) << e.what();
    }
  }
}
