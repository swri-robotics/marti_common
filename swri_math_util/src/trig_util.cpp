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

#include "swri_math_util/trig_util.hpp"

#include <cmath>
#include <limits>

#include "swri_math_util/constants.hpp"

namespace swri_math_util
{
double WrapRadians(double angle, double center)
{
  if (!std::isfinite(angle) || !std::isfinite(center)) {
    return std::numeric_limits<double>::quiet_NaN();
  }

  const double offset = angle - center;
  if (std::fabs(offset) <= _pi) {
    return angle;
  }

  // This has the same sign as the offset, and is less than a full turn.
  double wrapped = std::fmod(static_cast<long double>(offset), _2pi);
  if (wrapped > _pi) {
    wrapped -= _2pi;
  } else if (wrapped < -_pi) {
    wrapped += _2pi;
  }

  return center + wrapped;
}

double ToRadians(double degrees)
{
  return degrees * _pi / 180.0;
}

double ToDegrees(double radians)
{
  return radians * 180.0 / _pi;
}
}  // namespace swri_math_util
