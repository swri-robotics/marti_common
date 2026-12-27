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


#include "swri_transform_util/local_xy_util.hpp"

#include <cmath>
#include <functional>
#include <memory>
#include <mutex>
#include <shared_mutex>
#include <string>
#include <utility>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/quaternion.hpp>
#include <rclcpp/rclcpp.hpp>

#include "GeographicLib/LocalCartesian.hpp"
#include "swri_math_util/constants.hpp"
#include "swri_math_util/trig_util.hpp"

namespace swri_transform_util
{
namespace
{
constexpr char kFrameParameter[] = "local_xy_frame";
constexpr char kIgnoreReferenceAngleParameter[] = "local_xy_ignore_reference_angle";

// Several objects can share a node, and the node may have declared the
// parameters itself, so only declare the ones that are missing.
void DeclareOriginParameters(rclcpp::Node & node)
{
  if (!node.has_parameter(kFrameParameter)) {
    rcl_interfaces::msg::ParameterDescriptor desc;
    desc.description = "Frame of the local XY origin, used when the origin message has none";
    node.declare_parameter<std::string>(kFrameParameter, "map", desc);
  }

  if (!node.has_parameter(kIgnoreReferenceAngleParameter)) {
    rcl_interfaces::msg::ParameterDescriptor desc;
    desc.description =
      "Point the local X axis east, whatever the orientation in the local XY origin message";
    node.declare_parameter<bool>(kIgnoreReferenceAngleParameter, false, desc);
  }
}
}  // namespace

inline
double getYaw(const geometry_msgs::msg::Quaternion & q)
{
  double yaw;

  double sqw;
  double sqx;
  double sqy;
  double sqz;

  sqx = q.x * q.x;
  sqy = q.y * q.y;
  sqz = q.z * q.z;
  sqw = q.w * q.w;

  // Cases derived from https://orbitalstation.wordpress.com/tag/quaternion/
  // normalization added from urdfom_headers
  double sarg = -2 * (q.x * q.z - q.w * q.y) / (sqx + sqy + sqz + sqw);

  if (sarg <= -0.99999) {
    yaw = -2 * atan2(q.y, q.x);
  } else if (sarg >= 0.99999) {
    yaw = 2 * atan2(q.y, q.x);
  } else {
    yaw = atan2(2 * (q.x * q.y + q.w * q.z), sqw + sqx - sqy - sqz);
  }
  return yaw;
}

void LocalXyFromWgs84(
  double latitude,
  double longitude,
  double reference_latitude,
  double reference_longitude,
  double & x,
  double & y)
{
  LocalXyWgs84Util local_xy(reference_latitude, reference_longitude);
  local_xy.ToLocalXy(latitude, longitude, x, y);
}

void Wgs84FromLocalXy(
  double x,
  double y,
  double reference_latitude,
  double reference_longitude,
  double & latitude,
  double & longitude)
{
  LocalXyWgs84Util local_xy(reference_latitude, reference_longitude);
  local_xy.ToWgs84(x, y, latitude, longitude);
}

struct LocalXyWgs84Util::Impl
{
  GeographicLib::LocalCartesian local_cartesian;

  // Don't hold this while calling into the node, which has locks of its own.
  mutable std::shared_mutex mutex;
};

using ReadLock = std::shared_lock<std::shared_mutex>;
using WriteLock = std::unique_lock<std::shared_mutex>;

LocalXyWgs84Util::LocalXyWgs84Util(
  double reference_latitude,
  double reference_longitude,
  double reference_angle,
  double reference_altitude,
  rclcpp::Node::SharedPtr node)
: node_(node),
  reference_angle_(reference_angle * swri_math_util::_deg_2_rad),
  impl_(std::make_unique<Impl>()),
  cos_angle_(0),
  sin_angle_(0),
  frame_("map"),
  initialized_(false)
{
  if (node_) {
    DeclareOriginParameters(*node_);
  }

  // HandleOrigin() takes its angle in radians, matching the yaw it is given
  // when an origin arrives over a topic, while this constructor documents its
  // own angle in degrees.
  HandleOrigin(
    reference_latitude, reference_longitude, reference_altitude,
    reference_angle * swri_math_util::_deg_2_rad, "map");
}

LocalXyWgs84Util::LocalXyWgs84Util(rclcpp::Node::SharedPtr node)
: node_(node),
  reference_angle_(0),
  impl_(std::make_unique<Impl>()),
  cos_angle_(0),
  sin_angle_(0),
  frame_("map"),
  initialized_(false)
{
  if (node_) {
    DeclareOriginParameters(*node_);
    RCLCPP_INFO(node_->get_logger(), "Subscribing to /local_xy_origin");
  }

  ResetInitialization();
}

LocalXyWgs84Util::LocalXyWgs84Util(const LocalXyWgs84Util & other)
: reference_angle_(0),
  impl_(std::make_unique<Impl>()),
  cos_angle_(0),
  sin_angle_(0),
  frame_("map"),
  initialized_(false)
{
  *this = other;
}

LocalXyWgs84Util & LocalXyWgs84Util::operator=(const LocalXyWgs84Util & other)
{
  if (this != &other) {
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr old_sub;
    bool waiting_for_origin = false;
    {
      WriteLock lock(impl_->mutex, std::defer_lock);
      ReadLock other_lock(other.impl_->mutex, std::defer_lock);
      std::lock(lock, other_lock);

      node_ = other.node_;
      reference_angle_ = other.reference_angle_;
      impl_->local_cartesian = other.impl_->local_cartesian;
      cos_angle_ = other.cos_angle_;
      sin_angle_ = other.sin_angle_;
      frame_ = other.frame_;
      initialized_ = other.initialized_;

      old_sub = std::move(pose_sub_);
      waiting_for_origin = node_ && !initialized_;
    }

    // The source's subscription callback is bound to the source's this
    // pointer, so sharing it would leave this copy uninitialized forever and
    // dangling if the source is destroyed first. Subscribe independently.
    if (waiting_for_origin) {
      ResetInitialization();
    }
  }
  return *this;
}

LocalXyWgs84Util::~LocalXyWgs84Util() = default;

bool LocalXyWgs84Util::Initialized() const
{
  ReadLock lock(impl_->mutex);
  return initialized_;
}

std::string LocalXyWgs84Util::Frame() const
{
  ReadLock lock(impl_->mutex);
  return frame_;
}

std::string LocalXyWgs84Util::NormalizedFrame() const
{
  return NormalizeFrameId(Frame());
}

void LocalXyWgs84Util::ResetInitialization()
{
  rclcpp::Node::SharedPtr node;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr old_sub;
  {
    WriteLock lock(impl_->mutex);
    node = node_;
    if (node) {
      // Do this before subscribing. The new subscription's callback can run
      // right away in another thread, and it ignores the origin, which is only
      // sent once, if this is still initialized.
      initialized_ = false;
      old_sub = std::move(pose_sub_);
    }
  }

  if (!node) {
    RCLCPP_ERROR(
      rclcpp::get_logger("swri_transform_util::LocalXyWgs84Util"),
      "Cannot wait for a new local XY origin without a node to subscribe to /local_xy_origin");
    return;
  }

  rclcpp::QoS latching_qos(1);
  latching_qos.transient_local();
  auto new_sub = node->create_subscription<geometry_msgs::msg::PoseStamped>(
    "/local_xy_origin",
    latching_qos,
    std::bind(&LocalXyWgs84Util::HandlePoseStamped, this, std::placeholders::_1));

  WriteLock lock(impl_->mutex);
  if (!initialized_) {
    pose_sub_.swap(new_sub);
  }
}

void LocalXyWgs84Util::Initialize()
{
}

void LocalXyWgs84Util::HandlePoseStamped(const geometry_msgs::msg::PoseStamped::UniquePtr pose)
{
  rclcpp::Node::SharedPtr node;
  {
    ReadLock lock(impl_->mutex);
    node = node_;
  }

  const bool ignore_reference_angle =
    node->get_parameter(kIgnoreReferenceAngleParameter).as_bool();

  // Older bag files can have an origin without a frame.
  std::string frame = pose->header.frame_id;
  if (frame.empty()) {
    frame = node->get_parameter(kFrameParameter).as_string();
  }

  HandleOrigin(
    pose->pose.position.y,
    pose->pose.position.x,
    pose->pose.position.z,
    ignore_reference_angle ? 0.0 : getYaw(pose->pose.orientation),
    frame);
}

void LocalXyWgs84Util::HandleOrigin(
  double latitude,
  double longitude,
  double altitude,
  double angle,
  std::string const & frame_id)
{
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr old_sub;
  {
    WriteLock lock(impl_->mutex);
    if (initialized_) {
      return;
    }

    impl_->local_cartesian.Reset(latitude, longitude, altitude);

    frame_ = frame_id;
    if (!frame_.empty() && frame_[0] == '/') {
      frame_.erase(0, 1);
    }

    reference_angle_ = swri_math_util::WrapRadians(angle, 0);

    cos_angle_ = std::cos(reference_angle_);
    sin_angle_ = std::sin(reference_angle_);

    old_sub = std::move(pose_sub_);
    initialized_ = true;
  }

  RCUTILS_LOG_INFO(
    "LocalXyWgs84Util initializing origin to lat: %f, lon: %f, alt: %f", latitude,
    longitude, altitude);
}

bool AreEquivalent(const LocalXyWgs84UtilPtr & lhs, const LocalXyWgs84UtilPtr & rhs)
{
  if (lhs == rhs) {
    return true;
  }

  if (!lhs || !rhs) {
    return false;
  }

  return lhs->Initialized() && rhs->Initialized() &&
         lhs->ReferenceLatitude() == rhs->ReferenceLatitude() &&
         lhs->ReferenceLongitude() == rhs->ReferenceLongitude() &&
         lhs->ReferenceAltitude() == rhs->ReferenceAltitude() &&
         lhs->ReferenceAngle() == rhs->ReferenceAngle() &&
         lhs->Frame() == rhs->Frame();
}

double LocalXyWgs84Util::ReferenceLongitude() const
{
  ReadLock lock(impl_->mutex);
  return impl_->local_cartesian.LongitudeOrigin();
}

double LocalXyWgs84Util::ReferenceLatitude() const
{
  ReadLock lock(impl_->mutex);
  return impl_->local_cartesian.LatitudeOrigin();
}

double LocalXyWgs84Util::ReferenceAngle() const
{
  ReadLock lock(impl_->mutex);
  return reference_angle_ * swri_math_util::_rad_2_deg;
}

double LocalXyWgs84Util::ReferenceAltitude() const
{
  ReadLock lock(impl_->mutex);
  return impl_->local_cartesian.HeightOrigin();
}

bool LocalXyWgs84Util::ToLocalXy(
  double latitude,
  double longitude,
  double & x,
  double & y) const
{
  ReadLock lock(impl_->mutex);
  if (initialized_) {
    if (latitude < -90.0 || latitude > 90.0) {
      return false;
    }

    if (longitude < -180.0 || longitude > 180.0) {
      return false;
    }

    double z, dLon, dLat;

    impl_->local_cartesian.Forward(latitude, longitude, 0, dLon, dLat, z);

    x = cos_angle_ * dLon + sin_angle_ * dLat;
    y = -sin_angle_ * dLon + cos_angle_ * dLat;
    return true;
  }

  return initialized_;
}

bool LocalXyWgs84Util::ToWgs84(
  double x,
  double y,
  double & latitude,
  double & longitude) const
{
  ReadLock lock(impl_->mutex);
  if (initialized_) {
    double alt;
    double dLon = cos_angle_ * x - sin_angle_ * y;
    double dLat = sin_angle_ * x + cos_angle_ * y;

    impl_->local_cartesian.Reverse(dLon, dLat, 0, latitude, longitude, alt);
    return true;
  }

  return initialized_;
}
}  // namespace swri_transform_util
