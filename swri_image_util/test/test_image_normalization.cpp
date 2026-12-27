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
#include <stdexcept>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include "gtest/gtest.h"
#include "swri_image_util/image_normalization.hpp"

namespace
{
/// Normalize @p src into @p dst with a cap of 31.
void Normalize(const cv::Mat & src, cv::Mat & dst, int winsize = 9)
{
  // Like NormalizeResponseNode, with room for much wider images than these.
  std::vector<uchar> buffer(1000000);
  swri_image_util::NormalizeResponse(src, dst, winsize, 31, buffer.data());
}

/// An image whose pixels vary in both directions.
cv::Mat Pattern(int rows, int cols)
{
  cv::Mat image(rows, cols, CV_8UC1);
  for (int y = 0; y < rows; ++y) {
    for (int x = 0; x < cols; ++x) {
      image.at<uchar>(y, x) = static_cast<uchar>((x * 37 + y * 11) % 256);
    }
  }
  return image;
}
}  // namespace

TEST(NormalizeResponse, MapsAUniformImageToOneValue)
{
  cv::Mat normalized;
  Normalize(cv::Mat(20, 30, CV_8UC1, cv::Scalar(100)), normalized);
  ASSERT_EQ(cv::Size(30, 20), normalized.size());
  EXPECT_EQ(0, cv::countNonZero(normalized != normalized.at<uchar>(0, 0)));
}

TEST(NormalizeResponse, ResizesAReusedOutput)
{
  const cv::Mat tall = Pattern(60, 40);
  cv::Mat expected;
  Normalize(tall, expected);

  // The output of a smaller image used to be reused as is, so the taller
  // image's rows were written past its end.
  cv::Mat normalized;
  Normalize(Pattern(10, 20), normalized);
  Normalize(tall, normalized);
  ASSERT_EQ(tall.size(), normalized.size());
  EXPECT_EQ(0, cv::countNonZero(normalized != expected));
}

TEST(NormalizeResponse, RejectsWindowsSmallerThanThree)
{
  cv::Mat normalized;
  EXPECT_THROW(Normalize(Pattern(10, 20), normalized, 0), std::invalid_argument);
  EXPECT_THROW(Normalize(Pattern(10, 20), normalized, 2), std::invalid_argument);
  EXPECT_NO_THROW(Normalize(Pattern(10, 20), normalized, 3));
}

TEST(NormalizeResponse, RejectsImagesItCannotRead)
{
  cv::Mat normalized;
  EXPECT_THROW(Normalize(Pattern(10, 1), normalized), std::invalid_argument);
  EXPECT_THROW(Normalize(cv::Mat(10, 20, CV_8UC3), normalized), std::invalid_argument);
  EXPECT_THROW(Normalize(cv::Mat(10, 20, CV_16UC1), normalized), std::invalid_argument);
  EXPECT_THROW(Normalize(cv::Mat(), normalized), std::invalid_argument);
  EXPECT_THROW(Normalize(cv::Mat(0, 20, CV_8UC1), normalized), std::invalid_argument);
}

TEST(NormalizeResponse, RepeatsTheLastRowOfAShortImage)
{
  // The rows of the window that are past the end of the image used to be read
  // from whatever is there, which is the rest of this one.
  const cv::Mat image = Pattern(40, 20);
  for (const int winsize : {3, 9, 21}) {
    for (int rows = 1; rows <= 12; ++rows) {
      SCOPED_TRACE(testing::Message() << rows << " rows, window of " << winsize);
      const cv::Mat small = image.rowRange(0, rows);
      cv::Mat extended;
      cv::copyMakeBorder(
        small, extended, 0, 30, 0, 0, cv::BORDER_REPLICATE | cv::BORDER_ISOLATED);

      cv::Mat normalized;
      cv::Mat expected;
      Normalize(small, normalized, winsize);
      Normalize(extended, expected, winsize);
      ASSERT_EQ(small.size(), normalized.size());
      EXPECT_EQ(0, cv::countNonZero(normalized != expected.rowRange(0, rows)));
    }
  }
}

TEST(NormalizeResponse, CapsTheLargestResponses)
{
  // With some sizes of window, the response to a single spot is larger than the
  // table of capped values used to be.
  const cv::Mat cross = cv::getStructuringElement(cv::MORPH_CROSS, cv::Size(3, 3));
  for (int winsize = 3; winsize <= 90; ++winsize) {
    SCOPED_TRACE(testing::Message() << "window of " << winsize);
    cv::Mat image(200, 200, CV_8UC1, cv::Scalar(0));
    image(cv::Rect(99, 99, 3, 3)).setTo(255, cross);
    cv::Mat normalized;
    Normalize(image, normalized, winsize);
    EXPECT_EQ(62, normalized.at<uchar>(100, 100));

    Normalize(255 - image, normalized, winsize);
    EXPECT_EQ(0, normalized.at<uchar>(100, 100));
  }
}

TEST(GenerateNormalizationImage, AveragesTheImagesFromZero)
{
  // Leave a block of large values where the sum is likely to be allocated, so
  // that a sum that doesn't start at zero shows up.  This stays under the size
  // that the allocator gets fresh, zeroed memory for.
  const cv::Size size(80, 60);
  cv::Mat(size, CV_64F, cv::Scalar(1e9)).release();

  // Uniform images give a uniform result, scaled so that its brightest pixel
  // is 255.
  const std::vector<cv::Mat> images = {
    cv::Mat(size, CV_8UC1, cv::Scalar(100)), cv::Mat(size, CV_8UC1, cv::Scalar(50))};
  const cv::Mat normalization = swri_image_util::generate_normalization_image(images);
  ASSERT_EQ(size, normalization.size());
  EXPECT_EQ(0, cv::countNonZero(normalization != 255));
}

TEST(GenerateNormalizationImage, ReturnsNothingForNoImages)
{
  EXPECT_TRUE(swri_image_util::generate_normalization_image({}).empty());
}

namespace
{
/// An image with a value of 50 on its left half and 150 on its right half.
cv::Mat Halves()
{
  cv::Mat image(20, 40, CV_8UC1, cv::Scalar(50));
  image(cv::Rect(20, 0, 20, 20)).setTo(150);
  return image;
}

/// Stretch @p source into @p dest over one cell, without bounds on the
/// cell's minimum and maximum.
void Stretch(const cv::Mat & source, cv::Mat & dest, const cv::Mat & mask = cv::Mat())
{
  swri_image_util::ContrastStretch(1, source, dest, mask, 255.0, 0.0);
}
}  // namespace

TEST(ContrastStretch, StretchesWithoutAMask)
{
  cv::Mat stretched;
  Stretch(Halves(), stretched);
  ASSERT_EQ(cv::Size(40, 20), stretched.size());
  EXPECT_EQ(0, stretched.at<uchar>(10, 5));
  EXPECT_EQ(255, stretched.at<uchar>(10, 35));
}

TEST(ContrastStretch, ClearsThePixelsOutsideTheMask)
{
  cv::Mat mask(20, 40, CV_8UC1, cv::Scalar(255));
  mask.col(0).setTo(0);

  cv::Mat stretched;
  Stretch(Halves(), stretched, mask);
  ASSERT_EQ(cv::Size(40, 20), stretched.size());
  EXPECT_EQ(0, cv::countNonZero(stretched.col(0)));
  EXPECT_EQ(0, stretched.at<uchar>(10, 5));
  EXPECT_EQ(255, stretched.at<uchar>(10, 35));
}

TEST(ContrastStretch, CanStretchInPlace)
{
  cv::Mat image = Halves();
  Stretch(image, image);
  EXPECT_EQ(0, image.at<uchar>(10, 5));
  EXPECT_EQ(255, image.at<uchar>(10, 35));
}

TEST(ContrastStretch, KeepsBlackAreasBlack)
{
  // The cells on the left are black, so there isn't anything to stretch.
  cv::Mat image(40, 80, CV_8UC1, cv::Scalar(0));
  image(cv::Rect(60, 0, 20, 40)).setTo(100);
  cv::Mat stretched;
  swri_image_util::ContrastStretch(8, image, stretched);
  ASSERT_EQ(image.size(), stretched.size());
  EXPECT_EQ(0, cv::countNonZero(stretched(cv::Rect(0, 0, 60, 40))));
  EXPECT_EQ(255, stretched.at<uchar>(20, 75));

  image.setTo(0);
  swri_image_util::ContrastStretch(8, image, stretched);
  EXPECT_EQ(0, cv::countNonZero(stretched));
}

TEST(ContrastStretch, StretchesUniformImages)
{
  const cv::Mat image(20, 40, CV_8UC1, cv::Scalar(100));

  // The minimum is 0 by default, so this is the brightest value.
  cv::Mat stretched;
  swri_image_util::ContrastStretch(4, image, stretched);
  ASSERT_EQ(image.size(), stretched.size());
  EXPECT_EQ(0, cv::countNonZero(stretched != 255));

  // Without that bound, it's the minimum and the maximum.
  swri_image_util::ContrastStretch(4, image, stretched, cv::Mat(), 255.0, 0.0);
  EXPECT_EQ(0, cv::countNonZero(stretched));
}

TEST(ContrastStretch, StretchesFlatCellsWithDifferentValues)
{
  // Each cell is flat, and the averages around them are the same, so the darker
  // cells are below the range and the brighter ones are above it.
  cv::Mat image(40, 40, CV_8UC1, cv::Scalar(50));
  image(cv::Rect(20, 0, 20, 20)).setTo(100);
  image(cv::Rect(0, 20, 20, 20)).setTo(100);
  cv::Mat stretched;
  swri_image_util::ContrastStretch(2, image, stretched, cv::Mat(), 255.0, 0.0);
  EXPECT_EQ(0, cv::countNonZero(stretched != (image > 75)));
}
