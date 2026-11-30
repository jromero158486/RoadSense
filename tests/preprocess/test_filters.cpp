#include <gtest/gtest.h>

#include <cmath>
#include <numbers>
#include <random>

#include "roadsense/preprocess/filters.hpp"

namespace rs::pre {
namespace {

double rms(std::span<const double> x, std::size_t from = 0) {
  double s = 0.0;
  for (std::size_t i = from; i < x.size(); ++i) {
    s += x[i] * x[i];
  }
  return std::sqrt(s / static_cast<double>(x.size() - from));
}

std::vector<double> sine(double f_hz, double fs_hz, std::size_t n) {
  std::vector<double> x(n);
  for (std::size_t i = 0; i < n; ++i) {
    x[i] = std::sin(2.0 * std::numbers::pi * f_hz * static_cast<double>(i) / fs_hz);
  }
  return x;
}

TEST(MedianFilter, RemovesSpikesKeepsSteps) {
  std::vector<double> x{0, 0, 0, 9, 0, 0, 1, 1, 1, 1};
  const auto y = median_filter(x, 3);
  EXPECT_EQ(y[3], 0.0);
  EXPECT_EQ(y[6], 1.0);
  EXPECT_EQ(y[9], 1.0);
  EXPECT_TRUE(median_filter({}, 5).empty());
  EXPECT_EQ(median_filter(x, 1), x);
  const std::vector<double> two{1.0, 3.0};
  EXPECT_EQ(median_filter(two, 3)[0], 2.0);  // even-sized edge window -> mean of the middle two
}

TEST(Butterworth, MagnitudeResponse) {
  const auto f = Biquad::butterworth_lowpass(5.0, 100.0);
  ASSERT_TRUE(f.ok());
  EXPECT_NEAR(f->b0 + f->b1 + f->b2, 1.0 + f->a1 + f->a2, 1e-12);  // unit DC gain
  const auto pass = f->apply(sine(0.5, 100.0, 2000));
  const auto cut = f->apply(sine(5.0, 100.0, 2000));
  const auto stop = f->apply(sine(25.0, 100.0, 2000));
  EXPECT_NEAR(rms(pass, 500) / std::sqrt(0.5), 1.0, 0.01);
  EXPECT_NEAR(rms(cut, 500) / std::sqrt(0.5), std::numbers::sqrt2 / 2.0, 0.01);  // -3 dB
  EXPECT_LT(rms(stop, 500) / std::sqrt(0.5), 0.05);
}

TEST(Butterworth, SteadyStateInitAndZeroPhase) {
  const auto f = Biquad::butterworth_lowpass(2.0, 100.0);
  ASSERT_TRUE(f.ok());
  const std::vector<double> c(50, 9.81);
  for (const double v : f->apply(c)) {
    EXPECT_NEAR(v, 9.81, 1e-12);
  }
  // A slow sine is delayed by apply() but not by apply_zero_phase().
  const auto x = sine(0.5, 100.0, 1000);
  const auto causal = f->apply(x);
  const auto zp = f->apply_zero_phase(x);
  double err_causal = 0.0;
  double err_zp = 0.0;
  for (std::size_t i = 200; i < 800; ++i) {
    err_causal = std::max(err_causal, std::abs(causal[i] - x[i]));
    err_zp = std::max(err_zp, std::abs(zp[i] - x[i]));
  }
  EXPECT_GT(err_causal, 0.1);
  EXPECT_LT(err_zp, 0.01);
}

TEST(Butterworth, ReducesNoise) {
  std::mt19937_64 rng(7);
  std::normal_distribution<double> n(0.0, 0.2);
  const auto clean = sine(0.3, 100.0, 3000);
  std::vector<double> noisy(clean);
  for (double& v : noisy) {
    v += n(rng);
  }
  const auto f = Biquad::butterworth_lowpass(3.0, 100.0);
  ASSERT_TRUE(f.ok());
  const auto y = f->apply_zero_phase(noisy);
  std::vector<double> e0(clean.size()), e1(clean.size());
  for (std::size_t i = 0; i < clean.size(); ++i) {
    e0[i] = noisy[i] - clean[i];
    e1[i] = y[i] - clean[i];
  }
  EXPECT_LT(rms(e1), 0.3 * rms(e0));
}

TEST(Butterworth, RejectsInvalidCutoff) {
  EXPECT_FALSE(Biquad::butterworth_lowpass(0.0, 100.0).ok());
  EXPECT_FALSE(Biquad::butterworth_lowpass(50.0, 100.0).ok());
  EXPECT_FALSE(Biquad::butterworth_lowpass(5.0, 0.0).ok());
  EXPECT_FALSE(Biquad::butterworth_lowpass(std::nan(""), 100.0).ok());
  EXPECT_TRUE(Biquad().apply({}).empty());
}

Trajectory straight_line(std::size_t n) {
  std::vector<Pose> poses(n);
  for (std::size_t i = 0; i < n; ++i) {
    poses[i].t.ns = static_cast<std::int64_t>(i) * 10'000'000;
    poses[i].position = {0.1 * static_cast<double>(i), 0.0, 0.0};
    poses[i].velocity = {10.0, 0.0, 0.0};
  }
  return {Geodetic{}, std::move(poses)};
}

TEST(PositionOutliers, DetectAndRepairGnssJumps) {
  Trajectory clean = straight_line(20);
  std::vector<Pose> poses = clean.poses();
  poses[5].position.y() += 3.0;
  poses[6].position.y() += 3.0;
  poses[12].position.x() -= 2.0;
  const Trajectory bad(Geodetic{}, poses);
  const auto out = detect_position_outliers(bad, 0.5);
  EXPECT_EQ(out, (std::vector<std::size_t>{5, 6, 12}));
  EXPECT_TRUE(detect_position_outliers(clean, 0.5).empty());
  const Trajectory fixed = repair_positions(bad, out);
  for (std::size_t i = 0; i < fixed.size(); ++i) {
    EXPECT_LT((fixed.poses()[i].position - clean.poses()[i].position).norm(), 1e-9) << i;
  }
}

TEST(PositionOutliers, RepairAtTheEnds) {
  Trajectory clean = straight_line(5);
  std::vector<Pose> poses = clean.poses();
  poses[4].position.y() = 7.0;
  const Trajectory fixed = repair_positions({Geodetic{}, poses}, std::vector<std::size_t>{4, 99});
  EXPECT_EQ(fixed.poses()[4].position, clean.poses()[3].position);
  EXPECT_TRUE(detect_position_outliers(Trajectory(), 1.0).empty());
}

TEST(CropPoints, RangeHeightAndEgo) {
  const io::PointCloud in{{0.5F, 0.0F, 0.0F, 0.1F},    // ego vehicle
                          {5.0F, 0.0F, -1.7F, 0.2F},   // keep
                          {0.0F, 0.0F, 0.0F, 0.0F},    // origin / ego
                          {200.0F, 0.0F, 0.0F, 0.3F},  // beyond max range
                          {3.0F, 3.0F, 12.0F, 0.4F},   // above max z
                          {-1.0F, 1.5F, 0.0F, 0.5F}};  // beside the car: keep
  const auto out = crop_points(in, {});
  ASSERT_EQ(out.size(), 2U);
  EXPECT_EQ(out[0].intensity, 0.2F);
  EXPECT_EQ(out[1].intensity, 0.5F);
  CropBox keep_ego;
  keep_ego.remove_ego = false;
  keep_ego.min_range_m = 0.1F;
  EXPECT_EQ(crop_points(in, keep_ego).size(), 3U);
}

TEST(VoxelDownsample, CentroidsAndDeterminism) {
  const io::PointCloud in{{0.01F, 0.01F, 0.01F, 0.0F},
                          {0.09F, 0.09F, 0.09F, 1.0F},
                          {-0.01F, 0.05F, 0.05F, 0.5F},  // negative x -> different voxel
                          {1.05F, 0.0F, 0.0F, 0.25F}};
  const auto out = voxel_downsample(in, 0.1F);
  ASSERT_TRUE(out.ok());
  ASSERT_EQ(out->size(), 3U);
  bool found = false;
  for (const auto& p : *out) {
    if (std::abs(p.x - 0.05F) < 1e-6F) {
      EXPECT_NEAR(p.intensity, 0.5F, 1e-6F);
      found = true;
    }
  }
  EXPECT_TRUE(found);
  io::PointCloud shuffled{in[3], in[1], in[2], in[0]};
  const auto out2 = voxel_downsample(shuffled, 0.1F);
  ASSERT_TRUE(out2.ok());
  ASSERT_EQ(out2->size(), out->size());
  for (std::size_t i = 0; i < out->size(); ++i) {
    EXPECT_NEAR((*out2)[i].x, (*out)[i].x, 1e-6F);
  }
  EXPECT_FALSE(voxel_downsample(in, 0.0F).ok());
  EXPECT_FALSE(voxel_downsample(in, -1.0F).ok());
  const io::PointCloud far{{1e6F, 0.0F, 0.0F, 0.0F}};
  EXPECT_EQ(voxel_downsample(far, 0.1F).error().code, ErrorCode::kOutOfRange);
  EXPECT_TRUE(voxel_downsample({}, 0.1F)->empty());
}

}  // namespace
}  // namespace rs::pre
