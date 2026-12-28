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
#include <cmath>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>

#include <builtin_interfaces/msg/time.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <gps_msgs/msg/gps_fix.hpp>
#include <gps_msgs/msg/gps_status.hpp>
#if HAS_GNSS_FIX
#include <gps_msgs/msg/gnss_fix.hpp>
#endif
#include <rclcpp/rclcpp.hpp>
#include <tf2/LinearMath/Quaternion.hpp>
#include <tf2/LinearMath/Transform.hpp>
#include <tf2/LinearMath/Vector3.hpp>
#include <tf2/time.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_broadcaster.hpp>
#include <tf2_ros/transform_listener.hpp>

#include "swri_math_util/constants.hpp"
#include "swri_math_util/trig_util.hpp"
#include "swri_transform_util/frames.hpp"
#include "swri_transform_util/transform.hpp"
#include "swri_transform_util/transform_manager.hpp"

namespace swri_transform_util
{
class GpsTransformPublisher : public rclcpp::Node
{
public:
  explicit GpsTransformPublisher(const rclcpp::NodeOptions & options);

  void HandleGps(const gps_msgs::msg::GPSFix::UniquePtr gps_fix);
#if HAS_GNSS_FIX
  void HandleGnss(const gps_msgs::msg::GNSSFix::UniquePtr gnss_fix);
#endif

private:
  /// The parts of a GPSFix or a GNSSFix that are used.
  struct Fix
  {
    const char * type;
    builtin_interfaces::msg::Time stamp;
    int16_t status;
    double latitude;
    double longitude;
    double altitude;
    /// The direction of travel, in radians counter-clockwise from east.
    double yaw;
  };

  /// Publishes the transform for a fix.  Returns false if the fix has no position.
  bool HandleFix(const Fix & fix);

  void InitTransformManager();
  void InitTransformBroadcaster();

  rclcpp::Subscription<gps_msgs::msg::GPSFix>::SharedPtr gps_sub_;
#if HAS_GNSS_FIX
  rclcpp::Subscription<gps_msgs::msg::GNSSFix>::SharedPtr gnss_sub_;
  // When the last GNSSFix with a position arrived.
  std::optional<std::chrono::steady_clock::time_point> last_gnss_time_;
#endif

  std::shared_ptr<tf2_ros::TransformBroadcaster> tf_;

  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  std::shared_ptr<tf2_ros::Buffer> tf_buf_;

  std::shared_ptr<swri_transform_util::TransformManager> tf_manager_;

  // The last known values, for when a fix has a position but not these.
  double yaw_ = 0.0;
  double altitude_ = 0.0;
};

GpsTransformPublisher::GpsTransformPublisher(const rclcpp::NodeOptions & options)
: rclcpp::Node("gps_transform_publisher", options)
{
  this->declare_parameter("child_frame_id", "base_link");
  this->declare_parameter("parent_frame_id", "map");

  gps_sub_ = this->create_subscription<gps_msgs::msg::GPSFix>(
    "gps",
    100,
    std::bind(&GpsTransformPublisher::HandleGps, this, std::placeholders::_1));
#if HAS_GNSS_FIX
  gnss_sub_ = this->create_subscription<gps_msgs::msg::GNSSFix>(
    "gnss_fix",
    100,
    std::bind(&GpsTransformPublisher::HandleGnss, this, std::placeholders::_1));
#endif
}

void GpsTransformPublisher::InitTransformManager()
{
  tf_manager_ = std::make_shared<swri_transform_util::TransformManager>(shared_from_this());
  tf_buf_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
  tf_buf_->setUsingDedicatedThread(true);
  // tf2_ros 0.46.1 removed the deprecated constructor overload that accepted a
  // Node::SharedPtr, requiring a bare node reference instead.
#if USE_NEW_TF2_ROS_CTORS
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buf_, *this, false);
#else
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buf_, shared_from_this(), false);
#endif
  tf_manager_->Initialize(tf_buf_);
}

void GpsTransformPublisher::InitTransformBroadcaster()
{
#if USE_NEW_TF2_ROS_CTORS
  tf_ = std::make_shared<tf2_ros::TransformBroadcaster>(*this);
#else
  tf_ = std::make_shared<tf2_ros::TransformBroadcaster>(shared_from_this());
#endif
}

void GpsTransformPublisher::HandleGps(const gps_msgs::msg::GPSFix::UniquePtr gps_fix)
{
#if HAS_GNSS_FIX
  // A driver can publish each fix as both messages.  Using both would publish two
  // transforms with the same time, so only use this one if no GNSSFix is arriving.
  if (last_gnss_time_) {
    const std::chrono::duration<double> age =
      std::chrono::steady_clock::now() - *last_gnss_time_;
    if (age.count() < 3.0) {
      return;
    }
  }
#endif
  const double yaw = (90.0 - gps_fix->track) * swri_math_util::_deg_2_rad;
  HandleFix(
    {"GPSFix", gps_fix->header.stamp, gps_fix->status.status, gps_fix->latitude,
      gps_fix->longitude, gps_fix->altitude, yaw});
}

#if HAS_GNSS_FIX
void GpsTransformPublisher::HandleGnss(const gps_msgs::msg::GNSSFix::UniquePtr gnss_fix)
{
  // Unlike the track of a GPSFix, the course is in radians.  Both are clockwise from north.
  const double yaw = swri_math_util::_half_pi - gnss_fix->course_over_ground;
  const bool has_position = HandleFix(
    {"GNSSFix", gnss_fix->header.stamp, gnss_fix->status.status, gnss_fix->latitude,
      gnss_fix->longitude, gnss_fix->altitude, yaw});
  if (has_position) {
    last_gnss_time_ = std::chrono::steady_clock::now();
  }
}
#endif

bool GpsTransformPublisher::HandleFix(const Fix & fix)
{
  // A message without a fix, or with a NaN position, has no position to publish:
  // broadcasting it would move the child frame to 0N 0E, or hand tf2 a NaN
  // transform, which it rejects.  GPSStatus and GNSSStatus have the same values.
  if (fix.status == gps_msgs::msg::GPSStatus::STATUS_NO_FIX ||
    !std::isfinite(fix.latitude) || !std::isfinite(fix.longitude))
  {
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), 10000,
      "Ignoring a %s without a position (status %d)", fix.type, fix.status);
    return false;
  }

  tf2::Transform transform;

  // Get the orientation from the direction of travel.
  // NOTE: This will be unreliable when the vehicle is stopped or moving at low
  //       speed.
  if (std::isfinite(fix.yaw)) {
    yaw_ = swri_math_util::WrapRadians(fix.yaw, swri_math_util::_pi);
  } else {
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), 10000,
      "%s has no direction of travel; using the last known yaw of %f radians", fix.type, yaw_);
  }
  tf2::Quaternion orientation;
  orientation.setRPY(0, 0, yaw_);
  transform.setRotation(orientation);

  if (std::isfinite(fix.altitude)) {
    altitude_ = fix.altitude;
  } else {
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), 10000,
      "%s has no altitude; using the last known altitude of %f meters", fix.type, altitude_);
  }

  if (!tf_manager_) {
    InitTransformManager();
  }

  // Get the position by converting lat/lon to LocalXY.
  swri_transform_util::Transform to_local_xy;
  std::string global_frame = this->get_parameter("parent_frame_id").as_string();
  if (tf_manager_->GetTransform(
      global_frame, swri_transform_util::_wgs84_frame, tf2::TimePointZero,
      to_local_xy))
  {
    tf2::Vector3 position(fix.longitude, fix.latitude, altitude_);
    position = to_local_xy * position;
    transform.setOrigin(position);

    geometry_msgs::msg::TransformStamped tf_stamped;
    tf_stamped.transform = tf2::toMsg(transform);
    tf_stamped.child_frame_id = this->get_parameter("child_frame_id").as_string();
    tf_stamped.header.frame_id = global_frame;
    tf_stamped.header.stamp = fix.stamp;

    if (!tf_) {
      InitTransformBroadcaster();
    }

    tf_->sendTransform(tf_stamped);
  }
  return true;
}
}  // namespace swri_transform_util

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(swri_transform_util::GpsTransformPublisher)
