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

#include <filesystem>
#include <cmath>
#include <fstream>
#include <limits>
#include <string>

#include "gtest/gtest.h"
// ament_index_cpp::get_package_share_path (returns std::filesystem::path) was
// added in ament_index_cpp 1.13.0; older versions only provide
// get_package_share_directory (returns std::string).
// The version is compared arithmetically rather than with
// AMENT_INDEX_CPP_VERSION_GTE(), because cppcheck does not see this header and
// treats an unresolved function-like macro in an #if as an error, while
// unresolved object-like macros simply evaluate to 0.
#include "ament_index_cpp/version.h"
#if AMENT_INDEX_CPP_VERSION_MAJOR * 10000 + AMENT_INDEX_CPP_VERSION_MINOR * 100 + \
  AMENT_INDEX_CPP_VERSION_PATCH >= 11300
#include <ament_index_cpp/get_package_share_path.hpp>
#else
#include <ament_index_cpp/get_package_share_directory.hpp>
#endif
#include <rclcpp/rclcpp.hpp>

#include "swri_transform_util/georeference.hpp"

TEST(GeoreferenceTests, Load)
{
#if AMENT_INDEX_CPP_VERSION_MAJOR * 10000 + AMENT_INDEX_CPP_VERSION_MINOR * 100 + \
  AMENT_INDEX_CPP_VERSION_PATCH >= 11300
  std::filesystem::path package = ament_index_cpp::get_package_share_path("swri_transform_util");
#else
  std::filesystem::path package =
    ament_index_cpp::get_package_share_directory("swri_transform_util");
#endif
  std::filesystem::path data_filename = package / "test" / "data" / "test.geo";
  std::string filename = data_filename.string();

  swri_transform_util::GeoReference georeference(filename);
  ASSERT_TRUE(georeference.Load());

  EXPECT_EQ(std::string("wgs84"), georeference.Datum());
  EXPECT_EQ(std::string("utm"), georeference.Projection());
  EXPECT_EQ(29184, georeference.Width());
  EXPECT_EQ(15872, georeference.Height());
  EXPECT_EQ(512, georeference.TileSize());
  EXPECT_EQ("jpg", georeference.Extension());
}

TEST(GeoreferenceTests, LoadExtension)
{
#if AMENT_INDEX_CPP_VERSION_MAJOR * 10000 + AMENT_INDEX_CPP_VERSION_MINOR * 100 + \
  AMENT_INDEX_CPP_VERSION_PATCH >= 11300
  std::filesystem::path package = ament_index_cpp::get_package_share_path("swri_transform_util");
#else
  std::filesystem::path package =
    ament_index_cpp::get_package_share_directory("swri_transform_util");
#endif
  std::filesystem::path data_filename = package / "test" / "data" / "test_extension.geo";
  std::string filename = data_filename.string();

  swri_transform_util::GeoReference georeference(filename);
  ASSERT_TRUE(georeference.Load());

  EXPECT_EQ(std::string("wgs84"), georeference.Datum());
  EXPECT_EQ(std::string("utm"), georeference.Projection());
  EXPECT_EQ(29184, georeference.Width());
  EXPECT_EQ(15872, georeference.Height());
  EXPECT_EQ(512, georeference.TileSize());
  EXPECT_EQ("png", georeference.Extension());
}

namespace
{
/// Write a .geo file with a single tie point, and with ``pixel_scale`` as
/// its pixel_scale line unless that is empty.
std::string WriteOneTiepointGeo(const std::string & name, const std::string & pixel_scale)
{
  const std::string filename = ::testing::TempDir() + name + ".geo";
  std::ofstream file(filename);
  file << "image_path: tiles\n"
       << "image_width: 1024\n"
       << "image_height: 1024\n"
       << "tile_size: 512\n"
       << "datum: wgs84\n"
       << "projection: utm\n"
       << "tiepoints:\n"
       << "  - point: [100, 200, 500000.0, 3000000.0]\n";
  if (!pixel_scale.empty()) {
    file << "pixel_scale: " << pixel_scale << "\n";
  }
  return filename;
}
}  // namespace

TEST(GeoreferenceTests, OneTiepointWithPixelScale)
{
  swri_transform_util::GeoReference georeference(
    WriteOneTiepointGeo("one_tiepoint", "[0.5, -0.5]"));
  ASSERT_TRUE(georeference.Load());

  double x = 0.0;
  double y = 0.0;
  georeference.GetCoordinate(100, 200, x, y);
  EXPECT_NEAR(500000.0, x, 1e-3);
  EXPECT_NEAR(3000000.0, y, 1e-3);

  georeference.GetCoordinate(110, 220, x, y);
  EXPECT_NEAR(500005.0, x, 1e-3);
  EXPECT_NEAR(2999990.0, y, 1e-3);

  // The middle of the pixel at column 110, row 220.
  int column = 0;
  int row = 0;
  EXPECT_NO_THROW(georeference.GetPixel(500005.25, 2999989.75, column, row));
  EXPECT_EQ(110, column);
  EXPECT_EQ(220, row);
}

TEST(GeoreferenceTests, GetPixelLimitsPixelsThatAreTooFarFromTheImage)
{
  // Each pixel is a millionth of a degree, or about 10 cm.
  swri_transform_util::GeoReference georeference(
    WriteOneTiepointGeo("far_pixel", "[0.000001, -0.000001]"));
  ASSERT_TRUE(georeference.Load());

  const int min = std::numeric_limits<int>::min();
  const int max = std::numeric_limits<int>::max();
  int column = 0;
  int row = 0;

  // These are as far as they can be without being limited.
  georeference.GetPixel(500000.0 + 2000.0, 3000000.0 - 2000.0, column, row);
  EXPECT_NEAR(2000000100.0, column, 1000.0);
  EXPECT_NEAR(2000000200.0, row, 1000.0);
  georeference.GetPixel(500000.0 - 2000.0, 3000000.0 + 2000.0, column, row);
  EXPECT_NEAR(-1999999900.0, column, 1000.0);
  EXPECT_NEAR(-1999999800.0, row, 1000.0);

  for (const double distance : {2200.0, 1e6, 1e20}) {
    georeference.GetPixel(500000.0 + distance, 3000000.0 - distance, column, row);
    EXPECT_EQ(max, column) << distance;
    EXPECT_EQ(max, row) << distance;
    georeference.GetPixel(500000.0 - distance, 3000000.0 + distance, column, row);
    EXPECT_EQ(min, column) << distance;
    EXPECT_EQ(min, row) << distance;
  }
}

TEST(GeoreferenceTests, GetPixelIsNotInTheImageForNaN)
{
  swri_transform_util::GeoReference georeference(
    WriteOneTiepointGeo("nan_pixel", "[0.5, -0.5]"));
  ASSERT_TRUE(georeference.Load());

  int column = 0;
  int row = 0;
  georeference.GetPixel(std::nan(""), std::nan(""), column, row);
  EXPECT_EQ(std::numeric_limits<int>::min(), column);
  EXPECT_EQ(std::numeric_limits<int>::min(), row);
}

TEST(GeoreferenceTests, OneTiepointNeedsPixelScale)
{
  swri_transform_util::GeoReference georeference(
    WriteOneTiepointGeo("one_tiepoint_no_scale", ""));
  EXPECT_FALSE(georeference.Load());
}

TEST(GeoreferenceTests, OneTiepointNeedsNonzeroPixelScale)
{
  swri_transform_util::GeoReference georeference(
    WriteOneTiepointGeo("one_tiepoint_zero_scale", "[0.0, -0.5]"));
  EXPECT_FALSE(georeference.Load());
}

TEST(GeoreferenceTests, CopyConvertsCoordinatesAndPixels)
{
  swri_transform_util::GeoReference georeference(
    WriteOneTiepointGeo("copy", "[0.5, -0.5]"));
  ASSERT_TRUE(georeference.Load());

  const swri_transform_util::GeoReference copy(georeference);

  double x = 0.0;
  double y = 0.0;
  copy.GetCoordinate(110, 220, x, y);
  EXPECT_NEAR(500005.0, x, 1e-3);
  EXPECT_NEAR(2999990.0, y, 1e-3);

  int column = 0;
  int row = 0;
  EXPECT_NO_THROW(copy.GetPixel(500005.25, 2999989.75, column, row));
  EXPECT_EQ(110, column);
  EXPECT_EQ(220, row);
}

TEST(GeoreferenceTests, CopyIsUnchangedByReloadingTheOriginal)
{
  swri_transform_util::GeoReference georeference(
    WriteOneTiepointGeo("copy_reload", "[0.5, -0.5]"));
  ASSERT_TRUE(georeference.Load());

  const swri_transform_util::GeoReference copy(georeference);

  // Load the same file again, with a different scale.
  WriteOneTiepointGeo("copy_reload", "[2.0, -2.0]");
  ASSERT_TRUE(georeference.Load());

  double x = 0.0;
  double y = 0.0;
  copy.GetCoordinate(110, 220, x, y);
  EXPECT_NEAR(500005.0, x, 1e-3);
  EXPECT_NEAR(2999990.0, y, 1e-3);

  int column = 0;
  int row = 0;
  EXPECT_NO_THROW(copy.GetPixel(500005.25, 2999989.75, column, row));
  EXPECT_EQ(110, column);
  EXPECT_EQ(220, row);
}

TEST(GeoreferenceTests, LoadFailsForAMissingFile)
{
  swri_transform_util::GeoReference georeference(::testing::TempDir() + "no_such_file.geo");
  bool loaded = true;
  EXPECT_NO_THROW(loaded = georeference.Load());
  EXPECT_FALSE(loaded);
}

TEST(GeoreferenceTests, LoadFailsForADirectory)
{
  swri_transform_util::GeoReference georeference(::testing::TempDir());
  bool loaded = true;
  EXPECT_NO_THROW(loaded = georeference.Load());
  EXPECT_FALSE(loaded);
}

TEST(GeoreferenceTests, LoadFailsForAFileThatIsNotYaml)
{
  const std::string filename = ::testing::TempDir() + "not_yaml.geo";
  std::ofstream(filename) << "image_path: [tiles\n  : {\n";
  swri_transform_util::GeoReference georeference(filename);
  bool loaded = true;
  EXPECT_NO_THROW(loaded = georeference.Load());
  EXPECT_FALSE(loaded);
}

// TODO(malban): Test coordinate/pixel transforms with three or more tie points.

// Run all the tests that were declared with TEST()
int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);

  // Initialize the ROS core parameters can be loaded from the launch file
  rclcpp::init(argc, argv);

  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
