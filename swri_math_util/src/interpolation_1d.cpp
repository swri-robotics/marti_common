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
#include "swri_math_util/interpolation_1d.hpp"

#include <cstdint>

namespace swri_math_util
{
namespace
{
/// Gets a parameter, or one without a value if it isn't set.
rclcpp::Parameter getParameter(rclcpp::Node & node, const std::string & name)
{
  if (!node.has_parameter(name)) {
    // This lets it be left unset, and lets numbers be integers or not.
    rcl_interfaces::msg::ParameterDescriptor desc;
    desc.dynamic_typing = true;
    node.declare_parameter(name, rclcpp::ParameterValue(), desc);
  }

  rclcpp::Parameter parameter;
  node.get_parameter(name, parameter);
  return parameter;
}

/// Gets a parameter that is a list of numbers.
bool getNumbers(rclcpp::Node & node, const std::string & name, std::vector<double> & numbers)
{
  const rclcpp::Parameter parameter = getParameter(node, name);
  numbers.clear();
  if (parameter.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY) {
    numbers = parameter.as_double_array();
  } else if (parameter.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER_ARRAY) {
    const std::vector<int64_t> integers = parameter.as_integer_array();
    numbers.assign(integers.begin(), integers.end());
  }

  if (numbers.empty()) {
    RCLCPP_ERROR(node.get_logger(), "Parameter '%s' isn't a list of numbers.", name.c_str());
    return false;
  }
  return true;
}
}  // namespace

Interpolation1D::Interpolation1D(rclcpp::Node & node)
: node_(node),
  interp_type_(ZERO_ORDER_HOLD)
{
}

bool Interpolation1D::appendPoint(double x, double y)
{
  if (x_.size() == 0 || x > x_.back()) {
    // We can accept new points if it is the first point or greater
    // than the last point.
    x_.push_back(x);
    y_.push_back(y);
    return true;
  } else {
    RCLCPP_ERROR(
      node_.get_logger(), "Error appending new point. "
      "X values must be increasing. (%f <= %f)",
      x, x_.back());
    return false;
  }
}

size_t Interpolation1D::numPoints() const
{
  return x_.size();
}

std::pair<double, double> Interpolation1D::getPoint(size_t index) const
{
  if (index < x_.size()) {
    return std::pair<double, double>(x_[index], y_[index]);
  } else {
    RCLCPP_ERROR(
      node_.get_logger(), "Invalid index in getPoint (index=%zu, numPoints=%zu)",
      index, x_.size());
    return std::pair<double, double>(0.0, 0.0);
  }
}

void Interpolation1D::removePoint(size_t index)
{
  if (index < x_.size()) {
    x_.erase(x_.begin() + index);
    y_.erase(y_.begin() + index);
  } else {
    RCLCPP_ERROR(
      node_.get_logger(), "Invalid index in removePoint (index=%zu, numPoints=%zu)",
      index, x_.size());
  }
}

void Interpolation1D::clear()
{
  x_.clear();
  y_.clear();
}

Interpolation1D::InterpolationType Interpolation1D::interpolationType()
{
  return interp_type_;
}

std::string Interpolation1D::interpolationTypeString() const
{
  if (interp_type_ == ZERO_ORDER_HOLD) {
    return "zero_order_hold";
  } else if (interp_type_ == LINEAR) {
    return "linear";
  } else {
    return "<unknown>";
  }
}

void Interpolation1D::setInterpolationType(InterpolationType type)
{
  interp_type_ = type;
}

bool Interpolation1D::readFromParameter(const std::string & param_name)
{
  // Don't keep the points of the previous curve.
  clear();

  const std::string type_name = param_name + ".interpolation_type";
  const rclcpp::Parameter interp_type = getParameter(node_, type_name);
  if (interp_type.get_type() == rclcpp::ParameterType::PARAMETER_NOT_SET) {
    RCLCPP_INFO(
      node_.get_logger(), "Parameter '%s' isn't set. Defaulting to zero_order_hold.",
      type_name.c_str());
    setInterpolationType(ZERO_ORDER_HOLD);
  } else if (interp_type.value_to_string() == "zero_order_hold") {
    setInterpolationType(ZERO_ORDER_HOLD);
  } else if (interp_type.value_to_string() == "linear") {
    setInterpolationType(LINEAR);
  } else {
    RCLCPP_ERROR(
      node_.get_logger(), "Invalid interpolation type '%s' at '%s'.",
      interp_type.value_to_string().c_str(), type_name.c_str());
    return false;
  }

  std::vector<double> x;
  std::vector<double> y;
  if (!getNumbers(node_, param_name + ".x", x) || !getNumbers(node_, param_name + ".y", y)) {
    return false;
  }
  if (x.size() != y.size()) {
    RCLCPP_ERROR(
      node_.get_logger(), "Number of x and y values in '%s' differ (%zu != %zu).",
      param_name.c_str(), x.size(), y.size());
    return false;
  }

  for (size_t i = 0; i < x.size(); i++) {
    if (!appendPoint(x[i], y[i])) {
      RCLCPP_ERROR(
        node_.get_logger(), "Failed to add point %zu of '%s'.", i, param_name.c_str());
      clear();
      return false;
    }
  }

  return true;
}

double Interpolation1D::minX() const
{
  if (x_.size() == 0) {
    return 0.0;
  } else {
    return x_.front();
  }
}

double Interpolation1D::maxX() const
{
  if (x_.size() == 0) {
    return 0.0;
  } else {
    return x_.back();
  }
}
}  // namespace swri_math_util
