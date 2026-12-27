// *****************************************************************************
//
// Copyright (c) 2023-2026, Southwest Research Institute® (SwRI®)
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

#ifndef SWRI_TRANSFORM_UTIL__UTM_UTIL_HPP_
#define SWRI_TRANSFORM_UTIL__UTM_UTIL_HPP_

#include <proj.h>

#include <cstdint>
#include <mutex>

namespace swri_transform_util
{
/**
   * Given a longitude angle, get the UTM zone
   * @param longitude Longitude angle in degrees
   * @return UTM zone number, from 1 to 60. This is the first or last zone if the
   *         longitude is out of range, and 1 if it is NaN.
   */
uint32_t GetZone(double longitude);

/**
   * Given a latitude angle, get the UTM band letter
   * @param latitude Latitude angle in degrees
   * @return UTM band letter
   */
char GetBand(double latitude);

/**
   * Utility class for converting between latitude/longitude and UTM
   *
   * Initialization of this class is costly, so it should be created on startup
   * and reused.
   */
class UtmUtil
{
public:
  UtmUtil();

  /**
   * Convert WGS84 latitude and longitude to UTM.
   *
   * @param[in]  latitude   Latitude value in degrees.
   * @param[in]  longitude  Longitude value in degrees.
   * @param[out] zone       UTM zone.
   * @param[out] band       UTM band.
   * @param[out] easting    UTM easting in meters.
   * @param[out] northing   UTM northing in meters.
   */
  void ToUtm(
    double latitude, double longitude,
    int & zone, char & band, double & easting, double & northing) const;

  /**
   * Convert WGS84 latitude and longitude to UTM.
   *
   * @param[in]  latitude   Latitude value in degrees.
   * @param[in]  longitude  Longitude value in degrees.
   * @param[out] easting    UTM easting in meters.
   * @param[out] northing   UTM northing in meters.
   */
  void ToUtm(
    double latitude, double longitude,
    double & easting, double & northing) const;

  /**
   * Convert UTM easting and northing to WGS84 latitude and longitude.
   *
   * The latitude and longitude are set to NaN if the zone is invalid.
   *
   * @param[in]  zone       UTM zone, from 1 to 60.
   * @param[in]  band       UTM band.
   * @param[in]  easting    UTM easting in meters.
   * @param[in]  northing   UTM northing in meters.
   * @param[out] latitude   WGS84 latitude in degrees.
   * @param[out] longitude  WGS84 longitude in degrees.
   */
  void ToLatLon(
    int zone, char band, double easting, double northing,
    double & latitude, double & longitude) const;

private:
  /**
   * The actual UTM conversion processing takes place in this helper class,
   * which is a singleton due to the large memory footprint of the underlying
   * PROJ.4 projections library structures.  Thread safety is enforced with
   * mutexes around the PROJ.4 functions, but could be achieved in the future
   * with a thread-safe version of PROJ.4 or ignored all together if the calls
   * can be determined to be thread safe in this context.
   */
  class UtmData
  {
public:
    ~UtmData();

    /**
     * Get singleton instance of class
     */
    static UtmData & GetInstance()
    {
      static UtmData instance;
      return instance;
    }

    /* Using a singleton, so remove copy, move, and copy assignment constructors*/
    UtmData(const UtmData &) = delete;
    UtmData & operator=(const UtmData &) = delete;
    UtmData(UtmData &&) = delete;
    UtmData & operator=(UtmData &&) = delete;

    /**
     * Convert WGS84 latitude and longitude to UTM.
     *
     * @param[in]  latitude   Latitude value in degrees.
     * @param[in]  longitude  Longitude value in degrees.
     * @param[out] zone       UTM zone number
     * @param[out] band       UTM band letter
     * @param[out] easting    UTM easting in meters.
     * @param[out] northing   UTM northing in meters.
     */
    void ToUtm(
      double latitude, double longitude,
      int & zone, char & band, double & easting, double & northing) const;

    /**
     * Convert WGS84 latitude and longitude to UTM.
     *
     * @param[in]  latitude   Latitude value in degrees.
     * @param[in]  longitude  Longitude value in degrees.
     * @param[out] easting    UTM easting in meters.
     * @param[out] northing   UTM northing in meters.
     */
    void ToUtm(
      double latitude, double longitude,
      double & easting, double & northing) const;

    /**
     * Convert UTM easting and northing to WGS84 latitude and longitude.
     *
     * The latitude and longitude are set to NaN if the zone is invalid.
     *
     * @param[in]  zone       UTM zone, from 1 to 60.
     * @param[in]  band       UTM band.
     * @param[in]  easting    UTM easting in meters.
     * @param[in]  northing   UTM northing in meters.
     * @param[out] latitude   WGS84 latitude in degrees.
     * @param[out] longitude  WGS84 longitude in degrees.
     */
    void ToLatLon(
      int zone, char band, double easting, double northing,
      double & latitude, double & longitude) const;

private:
    UtmData();

    PJ * P_ll_north_[60];
    PJ * P_ll_south_[60];

    mutable std::mutex mutex_;
  };

  const UtmData & utm_data_;
};
}  // namespace swri_transform_util

#endif  // SWRI_TRANSFORM_UTIL__UTM_UTIL_HPP_
