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

#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <vector>

#include "gtest/gtest.h"
#include "swri_math_util/random.hpp"
#include "swri_math_util/ransac.hpp"

namespace smu = swri_math_util;

namespace
{
/// Finds the value that the most numbers in a list are close to.
class ValueModel
{
public:
  typedef double M;
  typedef std::vector<double> T;
  enum { MIN_SIZE = 1 };

  explicit ValueModel(const T & data, int32_t = 0)
  : data_(data) {}

  bool ValidData() const {return !data_.empty();}
  int32_t Size() const {return static_cast<int32_t>(data_.size());}
  static void CopyTo(const M & src, M & dst) {dst = src;}

  bool GetModel(const std::vector<int32_t> & indices, M & model, double) const
  {
    model = data_[indices[0]];
    return true;
  }

  int32_t GetInlierCount(const M & model, double max_error) const
  {
    std::vector<uint32_t> inliers;
    GetInliers(model, max_error, inliers);
    return static_cast<int32_t>(inliers.size());
  }

  void GetInliers(const M & model, double max_error, std::vector<uint32_t> & inliers) const
  {
    inliers.clear();
    for (size_t i = 0; i < data_.size(); ++i) {
      if (std::fabs(data_[i] - model) < max_error) {
        inliers.push_back(static_cast<uint32_t>(i));
      }
    }
  }

  // For RansacBatch.
  void ClearSamples() {samples_.clear();}
  int32_t Samples() const {return static_cast<int32_t>(samples_.size());}
  void AddSample(const std::vector<int32_t> & indices, double)
  {
    samples_.push_back(data_[indices[0]]);
  }
  int32_t ProcessSamples(M & model, double max_error) const
  {
    int32_t best = 0;
    for (const double sample : samples_) {
      const int32_t count = GetInlierCount(sample, max_error);
      if (count > best) {
        best = count;
        model = sample;
      }
    }
    return best;
  }

private:
  const T data_;
  std::vector<double> samples_;
};

struct Result
{
  double value;
  std::vector<uint32_t> inliers;
  int32_t iterations;
};

Result Fit(
  const std::vector<double> & data, double confidence, int32_t min_iterations = 1,
  int32_t max_iterations = 500)
{
  Result result;
  result.inliers = {7, 8, 9};
  result.iterations = -1;
  ValueModel model(data);
  smu::Ransac<ValueModel> ransac(std::make_shared<smu::RandomGenerator>(1));
  result.value = ransac.FitModel(
    model, 0.5, confidence, min_iterations, max_iterations, result.inliers, result.iterations);
  return result;
}

Result FitBatch(const std::vector<double> & data, double confidence, int32_t max_iterations = 500)
{
  Result result;
  result.inliers = {7, 8, 9};
  result.iterations = -1;
  smu::RansacBatch<ValueModel> ransac(std::make_shared<smu::RandomGenerator>(1));
  result.value = ransac.FitModel(
    data, 0.5, confidence, max_iterations, 10, result.inliers, result.iterations);
  return result;
}

const std::vector<double> kData = {5.0, 1.0, 5.1, 9.0, 4.9, 5.0, -3.0, 5.1};
const std::vector<uint32_t> kInliers = {0, 2, 4, 5, 7};
}  // namespace

TEST(Ransac, CalculatesTheNumberOfIterations)
{
  constexpr int32_t kNoLimit = std::numeric_limits<int32_t>::max();
  // log(0.01) / log(0.75) = 16.008
  EXPECT_EQ(16, smu::RansacIterations(0.5, 2, 0.99));
  EXPECT_EQ(0, smu::RansacIterations(1.0, 3, 0.99));
  EXPECT_EQ(0, smu::RansacIterations(1.0, 3, 1.0));
  EXPECT_EQ(0, smu::RansacIterations(0.5, 2, 0.0));
  EXPECT_EQ(kNoLimit, smu::RansacIterations(0.5, 2, 1.0));
  EXPECT_EQ(kNoLimit, smu::RansacIterations(0.5, 2, 2.0));
  EXPECT_EQ(kNoLimit, smu::RansacIterations(0.0, 2, 0.99));
  // This is too unlikely to calculate a limit for.
  EXPECT_EQ(kNoLimit, smu::RansacIterations(0.001, 3, 0.99));
}

TEST(Ransac, FindsTheInliers)
{
  for (const Result & result : {Fit(kData, 0.999), FitBatch(kData, 0.999)}) {
    EXPECT_NEAR(5.0, result.value, 0.11);
    EXPECT_EQ(kInliers, result.inliers);
    EXPECT_GT(result.iterations, 0);
    // It stops early, since most of the samples are good.
    EXPECT_LT(result.iterations, 100);
  }
}

TEST(Ransac, FindsNothingInInvalidData)
{
  for (const Result & result : {Fit({}, 0.9), FitBatch({}, 0.9)}) {
    EXPECT_TRUE(result.inliers.empty());
    EXPECT_EQ(0, result.iterations);
  }
}

TEST(Ransac, TriesEverySampleForAConfidenceOfOne)
{
  for (const double confidence : {1.0, 1.5, std::numeric_limits<double>::quiet_NaN()}) {
    SCOPED_TRACE(confidence);
    for (const Result & result : {Fit(kData, confidence), FitBatch(kData, confidence)}) {
      EXPECT_EQ(kInliers, result.inliers);
      EXPECT_EQ(500, result.iterations);
    }
  }
}

TEST(Ransac, StopsWhenEverythingFits)
{
  const std::vector<double> data(5, 3.0);
  EXPECT_EQ(1, Fit(data, 1.0).iterations);
  EXPECT_EQ(20, Fit(data, 1.0, 20).iterations);
  EXPECT_EQ(5u, Fit(data, 1.0).inliers.size());
}
