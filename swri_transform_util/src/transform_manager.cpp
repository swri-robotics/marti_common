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


#include "swri_transform_util/transform_manager.hpp"

#include <chrono>
#include <cstdint>
#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2/LinearMath/Transform.hpp>
#include <tf2/exceptions.hpp>
#include <tf2/time.hpp>
#include <tf2/transform_datatypes.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.hpp>

#include "swri_transform_util/frames.hpp"
#include "swri_transform_util/local_xy_util.hpp"
#include "swri_transform_util/transform.hpp"
#include "swri_transform_util/transform_util.hpp"
#include "swri_transform_util/transformer.hpp"
#include "swri_transform_util/utm_transformer.hpp"
#include "swri_transform_util/wgs84_transformer.hpp"

#include "log_util.hpp"  // NOLINT(build/include_subdir)

namespace swri_transform_util
{
TransformManager::TransformManager(
  rclcpp::Node::SharedPtr node,
  std::shared_ptr<tf2_ros::Buffer> tf_buffer)
: node_(node),
  tf_buffer_(nullptr)
{
  transformers_.clear();
  std::vector<std::shared_ptr<Transformer>> transformers;
  transformers.push_back(std::make_shared<Wgs84Transformer>(nullptr));
  transformers.push_back(std::make_shared<UtmTransformer>(nullptr));

  for (const auto & transformer : transformers) {
    std::map<std::string, std::vector<std::string>> supports = transformer->Supports();

    std::map<std::string, std::vector<std::string>>::iterator iter;
    for (iter = supports.begin(); iter != supports.end(); ++iter) {
      for (uint32_t j = 0; j < iter->second.size(); j++) {
        if (transformers_[iter->first].count(iter->second[j]) > 0) {
          RCLCPP_WARN(
            node_->get_logger(), "[transform_manager]: Transformer conflict for %s to %s",
            iter->first.c_str(), iter->second[j].c_str());
        }

        transformers_[iter->first][iter->second[j]] = transformer;
      }
    }
  }

  if (tf_buffer) {
    Initialize(tf_buffer);
  }
}

void TransformManager::Initialize(std::shared_ptr<tf2_ros::Buffer> tf_buffer)
{
  if (!tf_buffer) {
    RCLCPP_ERROR(
      node_->get_logger(),
      "[transform_manager]: Must initialize transform manager with valid TF buffer");
    return;
  }
  tf_buffer_ = tf_buffer;

  local_xy_util_ = std::make_shared<LocalXyWgs84Util>(node_);

  std::map<std::string, std::map<std::string, std::shared_ptr<Transformer>>>::iterator iter1;
  for (iter1 = transformers_.begin(); iter1 != transformers_.end(); ++iter1) {
    std::map<std::string, std::shared_ptr<Transformer>>::iterator iter2;
    for (iter2 = iter1->second.begin(); iter2 != iter1->second.end(); ++iter2) {
      iter2->second->Initialize(tf_buffer_, local_xy_util_);
    }
  }
}

bool TransformManager::GetTransform(
  const std::string & target_frame,
  const std::string & source_frame,
  const tf2::TimePoint & time,
  Transform & transform) const
{
  return GetTransform(
    target_frame,
    source_frame,
    time,
    std::chrono::milliseconds(100), transform);
}

bool TransformManager::GetTransform(
  const std::string & target_frame,
  const std::string & source_frame,
  const tf2::TimePoint & time,
  const tf2::Duration & timeout,
  Transform & transform) const
{
  std::string src_frame = NormalizeFrameId(source_frame);
  std::string tgt_frame = NormalizeFrameId(target_frame);
  if (tgt_frame == src_frame) {
    transform = Transform();
    return true;
  }

  if (!tf_buffer_) {
    RCLCPP_WARN_THROTTLE(
      node_->get_logger(), LookupLogClock(), kLookupLogThrottleMs,
      "[transform_manager]: Transform buffer not initialized.");
    return false;
  }

  // Check if the source frame is in the TF tree.
  std::string source = src_frame;
  if (tf_buffer_->_frameExists(source)) {
    source = _tf_frame;
  }

  // Check if the target frame is in the TF tree.
  std::string target = tgt_frame;
  if (tf_buffer_->_frameExists(target)) {
    target = _tf_frame;
  }

  // Check if either of the frames is local_xy
  if (source == _local_xy_frame) {
    source = _tf_frame;

    if (!local_xy_util_->Initialized()) {
      RCLCPP_WARN_THROTTLE(
        node_->get_logger(), LookupLogClock(), kLookupLogThrottleMs,
        "[transform_manager]: Local XY frame has not been initialized.");
      return false;
    }

    src_frame = local_xy_util_->Frame();
  }

  if (target == _local_xy_frame) {
    target = _tf_frame;
    if (!local_xy_util_->Initialized()) {
      RCLCPP_WARN_THROTTLE(
        node_->get_logger(), LookupLogClock(), kLookupLogThrottleMs,
        "[transform_manager]: Local XY frame has not been initialized.");
      return false;
    }

    tgt_frame = local_xy_util_->Frame();
  }

  if (source == target) {
    // Both frames are in the TF tree.

    geometry_msgs::msg::TransformStamped tf_transform;
    if (GetTransform(tgt_frame, src_frame, time, timeout, tf_transform)) {
      tf2::Stamped<tf2::Transform> tf_out;
      tf2::fromMsg(tf_transform, tf_out);
      transform = Transform(tf_out);
      return true;
    }

    RCLCPP_WARN_THROTTLE(
      node_->get_logger(), LookupLogClock(), kLookupLogThrottleMs,
      "[transform_manager]: Failed to get tf transform ('%s' to '%s').  Both "
      "frames exist in tf.",
      LogText(source_frame).c_str(), LogText(target_frame).c_str());
    return false;
  }

  SourceTargetMap::const_iterator source_iter = transformers_.find(source);
  if (source_iter == transformers_.end()) {
    RCLCPP_WARN_THROTTLE(
      node_->get_logger(), LookupLogClock(), kLookupLogThrottleMs,
      "[transform_manager]: No transformer from '%s' to '%s'."
      " If '%s' is a /tf frame, it may not have been broadcast recently.",
      LogText(source).c_str(), LogText(target).c_str(), LogText(source).c_str());

    return false;
  }

  TransformerMap::const_iterator target_iter = source_iter->second.find(target);
  if (target_iter == source_iter->second.end()) {
    RCLCPP_WARN_THROTTLE(
      node_->get_logger(), LookupLogClock(), kLookupLogThrottleMs,
      "[transform_manager]: No transformer from '%s' to '%s'."
      " If '%s' is a /tf frame, it may not have been broadcast recently.",
      LogText(source).c_str(), LogText(target).c_str(), LogText(target).c_str());

    return false;
  }

  std::shared_ptr<Transformer> transformer = target_iter->second;

  if (!transformer) {
    RCLCPP_ERROR_THROTTLE(
      node_->get_logger(), LookupLogClock(), kLookupLogThrottleMs,
      "[transform_manager]: Encountered null transformer for '%s' to '%s'.",
      LogText(source).c_str(), LogText(target).c_str());

    return false;
  }

  return transformer->GetTransform(tgt_frame, src_frame, time, transform);
}

bool TransformManager::GetTransform(
  const std::string & target_frame,
  const std::string & source_frame,
  const rclcpp::Time & time,
  Transform & transform) const
{
  return GetTransform(
    target_frame,
    source_frame,
    tf2::TimePoint(std::chrono::nanoseconds(time.nanoseconds())),
    transform);
}

bool TransformManager::GetTransform(
  const std::string & target_frame,
  const std::string & source_frame,
  Transform & transform) const
{
  return GetTransform(target_frame, source_frame, tf2::TimePointZero, transform);
}

bool TransformManager::SupportsTransform(
  const std::string & target_frame,
  const std::string & source_frame) const
{
  std::string source = NormalizeFrameId(source_frame);
  std::string target = NormalizeFrameId(target_frame);
  if (target == source) {
    return true;
  }

  if (!tf_buffer_) {
    RCLCPP_WARN_THROTTLE(
      node_->get_logger(), LookupLogClock(), kLookupLogThrottleMs,
      "[transform_manager]: Transform buffer not initialized.");
    return false;
  }

  // Check if the source frame is in the TF tree.
  if (tf_buffer_->_frameExists(source)) {
    source = _tf_frame;
  }

  // Check if the target frame is in the TF tree.
  if (tf_buffer_->_frameExists(target)) {
    target = _tf_frame;
  }

  // Check if either of the frames is local_xy
  if (source == _local_xy_frame) {
    source = _tf_frame;
    if (!local_xy_util_->Initialized()) {
      RCLCPP_WARN_THROTTLE(
        node_->get_logger(), LookupLogClock(), kLookupLogThrottleMs,
        "[transform_manager]: Local XY frame has not been initialized.");
      return false;
    }
  }

  if (target == _local_xy_frame) {
    target = _tf_frame;
    if (!local_xy_util_->Initialized()) {
      RCLCPP_WARN_THROTTLE(
        node_->get_logger(), LookupLogClock(), kLookupLogThrottleMs,
        "[transform_manager]: Local XY frame has not been initialized.");
      return false;
    }
  }

  if (source == target) {
    return true;
  }

  auto source_iter = transformers_.find(source);
  if (source_iter == transformers_.end()) {
    RCLCPP_WARN_THROTTLE(
      node_->get_logger(), LookupLogClock(), kLookupLogThrottleMs,
      "[transform_manager]: No transformer for transforming '%s' to '%s'."
      " If '%s' is a /tf frame, it may not have been broadcast recently,"
      " or you may not have an active transform listener.",
      LogText(source).c_str(), LogText(target).c_str(), LogText(source).c_str());

    return false;
  }

  auto target_iter = source_iter->second.find(target);
  if (target_iter == source_iter->second.end()) {
    RCLCPP_WARN_THROTTLE(
      node_->get_logger(), LookupLogClock(), kLookupLogThrottleMs,
      "[transform_manager]: No transformer for transforming '%s' to '%s'."
      " If '%s' is a /tf frame, it may not have been broadcast recently,"
      " or you may not have an active transform listener.",
      LogText(source).c_str(), LogText(target).c_str(), LogText(target).c_str());

    return false;
  }

  return true;
}

bool TransformManager::GetTransform(
  const std::string & target_frame,
  const std::string & source_frame,
  const tf2::TimePoint & time,
  geometry_msgs::msg::TransformStamped & transform) const
{
  return GetTransform(
    target_frame,
    source_frame,
    time,
    std::chrono::milliseconds(100), transform);
}

bool TransformManager::GetTransform(
  const std::string & target_frame,
  const std::string & source_frame,
  const tf2::TimePoint & time,
  const tf2::Duration & timeout,
  geometry_msgs::msg::TransformStamped & transform) const
{
  if (!tf_buffer_) {
    RCLCPP_WARN_THROTTLE(
      node_->get_logger(), LookupLogClock(), kLookupLogThrottleMs,
      "[transform_manager]: Attempted to get transform, but transform buffer is not valid");
    return false;
  }

  bool has_transform = false;
  try {
    transform = tf_buffer_->lookupTransform(
      target_frame,
      source_frame,
      time,
      timeout);

    has_transform = true;
  } catch (const tf2::LookupException & e) {
    RCLCPP_ERROR_THROTTLE(
      node_->get_logger(), LookupLogClock(), kLookupLogThrottleMs,
      "[transform_manager]: %s", LogText(e.what(), 1000).c_str());
  } catch (const tf2::ConnectivityException & e) {
    RCLCPP_ERROR_THROTTLE(
      node_->get_logger(), LookupLogClock(), kLookupLogThrottleMs,
      "[transform_manager]: %s", LogText(e.what(), 1000).c_str());
  } catch (const tf2::ExtrapolationException & e) {
    RCLCPP_ERROR_THROTTLE(
      node_->get_logger(), LookupLogClock(), kLookupLogThrottleMs,
      "[transform_manager]: %s", LogText(e.what(), 1000).c_str());
  } catch (...) {
    RCLCPP_ERROR_THROTTLE(
      node_->get_logger(), LookupLogClock(), kLookupLogThrottleMs,
      "[transform_manager]: Exception looking up transform");
  }

  return has_transform;
}

bool TransformManager::GetTransform(
  const std::string & target_frame,
  const std::string & source_frame,
  geometry_msgs::msg::TransformStamped & transform) const
{
  return GetTransform(target_frame, source_frame, tf2::TimePointZero, transform);
}

bool TransformManager::GetTransform(
  const std::string & target_frame,
  const std::string & source_frame,
  const tf2::Duration & timeout,
  geometry_msgs::msg::TransformStamped & transform) const
{
  return GetTransform(target_frame, source_frame, tf2::TimePointZero, timeout, transform);
}

const LocalXyWgs84UtilPtr & TransformManager::LocalXyUtil() const
{
  return local_xy_util_;
}
}  // namespace swri_transform_util
