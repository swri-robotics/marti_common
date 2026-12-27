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

#ifndef SWRI_TRANSFORM_UTIL__FRAMES_HPP_
#define SWRI_TRANSFORM_UTIL__FRAMES_HPP_

#include <string>

namespace swri_transform_util
{
/**
   * Special frame id for data defined in the WGS84 lat/lon coordinate system.
   */
static const std::string _wgs84_frame = "wgs84";  // NOLINT(runtime/string)

/**
   * Special frame id for data defined in the UTM coordinate system.
   *
   * The zone is assumed to be the same as the LocalXY origin of the system.
   * Because of this zone transitions are not supported.
   */
static const std::string _utm_frame = "utm";  // NOLINT(runtime/string)

/**
   * Special frame id for data defined a LocalXY coordinate system.
   *
   * Dependent on the LocalXY origin of the system.
   */
static const std::string _local_xy_frame = "local_xy";  // NOLINT(runtime/string)

/**
   * Special frame id used internally to denote frames that are part of the ROS TF tree
   */
static const std::string _tf_frame = "tf";  // NOLINT(runtime/string)
}  // namespace swri_transform_util

#endif  // SWRI_TRANSFORM_UTIL__FRAMES_HPP_
