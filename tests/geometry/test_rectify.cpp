#include <gtest/gtest.h>

#include <iostream>

#include <Eigen/Core>
// opencv2/core/eigen.hpp requires Eigen to be included first.
#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>
#include <opencv2/core/eigen.hpp>

#include "geo_test_util.hpp"
#include "roadsense/geometry/camera_model.hpp"
#include "roadsense/geometry/rectify.hpp"
#include "roadsense/io/calibration.hpp"
#include "roadsense/io/image.hpp"
#include "roadsense/synth/world.hpp"

namespace rs::geo {
namespace {

using test_util::tiny_date;
using test_util::tiny_drive;

Distortion kitti_d02() {
  Distortion D;
  D << -3.691481e-01, 1.968681e-01, 1.353473e-03, 5.677587e-04, -6.770705e-02;
  return D;
}

TEST(CameraModel, DistortionRoundTripsAndMatchesGenerator) {
  const Distortion D = kitti_d02();
  const std::array<double, 5> Da = {D[0], D[1], D[2], D[3], D[4]};
  for (double x = -0.6; x <= 0.6; x += 0.05) {
    for (double y = -0.3; y <= 0.3; y += 0.05) {
      const Eigen::Vector2d p(x, y);
      const Eigen::Vector2d d = distort(p, D);
      EXPECT_LT((d - synth::distort_normalized(p, Da)).norm(), 1e-12);
      EXPECT_LT((undistort(d, D, 50) - p).norm(), 1e-9) << x << "," << y;
    }
  }
}

TEST(CameraModel, MonotonicRadius) {
  EXPECT_DOUBLE_EQ(monotonic_radius(Distortion::Zero()), 4.0);
  const Distortion D = kitti_d02();
  const double r = monotonic_radius(D);
  EXPECT_GT(r, 0.8);
  EXPECT_LT(r, 2.0);
  auto f = [&](double s) { return s * (1 + s * s * (D[0] + s * s * (D[1] + s * s * D[4]))); };
  for (double s = 0.0; s + 0.01 < r; s += 0.01) {
    EXPECT_LT(f(s), f(s + 0.01));
  }
  EXPECT_GT(f(r), f(r + 0.05));  // folds back beyond the limit
  io::CameraCalib cam;
  cam.K = Eigen::Matrix3d::Identity();
  cam.D = D;
  EXPECT_FALSE(project_raw(cam, Eigen::Vector3d(2.0 * r, 0, 1), r).has_value());
  EXPECT_FALSE(project_raw(cam, Eigen::Vector3d(0, 0, -1), r).has_value());
  EXPECT_TRUE(project_raw(cam, Eigen::Vector3d(0.1, 0.1, 1), r).has_value());
}

TEST(Rectify, MapMatchesOpenCv) {
  const auto calib = io::read_calibration(tiny_date());
  ASSERT_TRUE(calib.ok());
  for (const auto& cam : calib->cam_to_cam.cameras) {
    if (!cam) {
      continue;
    }
    const RectifyMap ours = make_rectify_map(*cam);
    cv::Mat K;
    cv::Mat D;
    cv::Mat R;
    cv::Mat P;
    cv::eigen2cv(cam->K, K);
    cv::eigen2cv(Eigen::Matrix<double, 1, 5>(cam->D.transpose()), D);
    cv::eigen2cv(cam->R_rect, R);
    cv::eigen2cv(cam->P_rect, P);
    cv::Mat mx;
    cv::Mat my;
    cv::initUndistortRectifyMap(K, D, R, P, cv::Size(ours.width, ours.height), CV_32FC1, mx, my);
    double max_err = 0.0;
    for (int v = 0; v < ours.height; ++v) {
      for (int u = 0; u < ours.width; ++u) {
        const auto i = static_cast<std::size_t>(v * ours.width + u);
        ASSERT_GE(ours.map_x[i], -1.0F);
        max_err =
            std::max({max_err, static_cast<double>(std::abs(ours.map_x[i] - mx.at<float>(v, u))),
                      static_cast<double>(std::abs(ours.map_y[i] - my.at<float>(v, u)))});
      }
    }
    EXPECT_LT(max_err, 1e-3);
  }
}

TEST(Rectify, RectifiedExtractMatchesOfficialSync) {
  const auto calib = io::read_calibration(tiny_date());
  ASSERT_TRUE(calib.ok());
  const auto frames = test_util::read_csv(tiny_drive("_truth") / "frames.csv");
  ASSERT_FALSE(frames.empty());
  // frames.csv: sync_index, velodyne_index, image_00_index, image_02_index, oxts_index
  for (const auto& [cam, col] : {std::pair{0, 2}, std::pair{2, 3}}) {
    for (std::size_t f = 0; f < std::min<std::size_t>(frames.size(), 3); ++f) {
      const auto ext_idx = static_cast<int>(frames[f][static_cast<std::size_t>(col)]);
      const std::string cam_dir = "image_0" + std::to_string(cam);
      const auto raw = io::read_image(tiny_drive("_extract") / cam_dir / "data" /
                                      cv::format("%010d.png", ext_idx));
      const auto off = io::read_image(tiny_drive("_sync") / cam_dir / "data" /
                                      cv::format("%010d.png", static_cast<int>(f)));
      ASSERT_TRUE(raw.ok() && off.ok());
      const io::CameraCalib& c = *calib->cam_to_cam.cameras.at(static_cast<std::size_t>(cam));
      const RectifyMap map = make_rectify_map(c);
      const cv::Mat mask = test_util::valid_mask(map, raw->cols, raw->rows);
      const double mae = test_util::masked_mae(remap_bilinear(*raw, map), *off, mask);
      const double mae_no_dist = test_util::masked_mae(
          remap_bilinear(*raw, make_rectify_map(c, {.model_distortion = false})), *off, mask);
      std::cout << "[synthetic] cam " << cam << " frame " << f << ": MAE " << mae
                << " (no distortion model: " << mae_no_dist << ")\n";
      EXPECT_LT(mae, 12.0);
      EXPECT_LT(mae * 1.5, mae_no_dist);
    }
  }
}

TEST(Rectify, RemapInterpolatesAndRejectsBadInput) {
  cv::Mat src = (cv::Mat_<unsigned char>(2, 3) << 0, 100, 200, 50, 150, 250);
  RectifyMap m;
  m.width = 3;
  m.height = 2;
  m.map_x = {0.0F, 0.5F, 2.0F, -1.0F, 1.0F, 5.0F};
  m.map_y = {0.0F, 0.0F, 0.0F, -1.0F, 0.5F, 0.0F};
  const cv::Mat out = remap_bilinear(src, m);
  ASSERT_EQ(out.type(), CV_8UC1);
  EXPECT_EQ(out.at<unsigned char>(0, 0), 0);
  EXPECT_EQ(out.at<unsigned char>(0, 1), 50);
  EXPECT_EQ(out.at<unsigned char>(0, 2), 200);
  EXPECT_EQ(out.at<unsigned char>(1, 0), 0);    // no source
  EXPECT_EQ(out.at<unsigned char>(1, 1), 125);  // (100 + 150) / 2
  EXPECT_EQ(out.at<unsigned char>(1, 2), 0);    // outside the source image
  EXPECT_TRUE(remap_bilinear(cv::Mat(2, 3, CV_16UC1), m).empty());
  m.map_x.pop_back();
  EXPECT_TRUE(remap_bilinear(src, m).empty());
}

}  // namespace
}  // namespace rs::geo
