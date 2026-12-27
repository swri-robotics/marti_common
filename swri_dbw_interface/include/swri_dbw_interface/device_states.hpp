// *****************************************************************************
//
// Copyright (c) 2017-2026, Southwest Research Institute® (SwRI®)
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

#ifndef SWRI_DBW_INTERFACE__DEVICE_STATES_HPP_
#define SWRI_DBW_INTERFACE__DEVICE_STATES_HPP_

#include <string>

namespace swri_dbw_interface
{

///////////////////////////////////////////////////////////////////////////////
// The follow define common states used for transmission devices in the
// swri_dbw_interface.

// These values are valid command and feedback states.
static const std::string TRANSMISSION_PARK = "park";  // NOLINT(runtime/string)
static const std::string TRANSMISSION_DRIVE = "drive";  // NOLINT(runtime/string)
static const std::string TRANSMISSION_DRIVE_LOW = "drive_low";  // NOLINT(runtime/string)
static const std::string TRANSMISSION_REVERSE = "reverse";  // NOLINT(runtime/string)
static const std::string TRANSMISSION_NEUTRAL = "neutral";  // NOLINT(runtime/string)

// The following states are only valid for feedback states.
static const std::string TRANSMISSION_SHIFTING = "shifting";  // NOLINT(runtime/string)
static const std::string TRANSMISSION_UNKNOWN = "unknown";  // NOLINT(runtime/string)

///////////////////////////////////////////////////////////////////////////////
// This following define common states used for turn signal devices in the
// swri_dbw_interface.

// These values are valid command and feedback states.
static const std::string TURN_SIGNAL_NONE = "none";  // NOLINT(runtime/string)
static const std::string TURN_SIGNAL_LEFT = "left";  // NOLINT(runtime/string)
static const std::string TURN_SIGNAL_RIGHT = "right";  // NOLINT(runtime/string)
static const std::string TURN_SIGNAL_HAZARD = "hazard";  // NOLINT(runtime/string)

}  // namespace swri_dbw_interface

#endif  // SWRI_DBW_INTERFACE__DEVICE_STATES_HPP_
