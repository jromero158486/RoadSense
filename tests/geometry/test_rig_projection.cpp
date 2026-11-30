#include <gtest/gtest.h>

#include <algorithm>

#include "geo_test_util.hpp"
#include "roadsense/geometry/camera_model.hpp"
#include "roadsense/geometry/projection.hpp"
#include "roadsense/geometry/rectify.hpp"
#include "roadsense/geometry/rig.hpp"
#include "roadsense/io/calibration.hpp"
#include "roadsense/io/image.hpp"
#include "roadsense/io/velodyne.hpp"
#include "roadsense/synth/world.hpp"

namespace rs::geo {
namespace {

using test_util::tiny_date;
using test_util::tiny_drive;

constexpr int kTinyDownscale = 8;
constexpr std::int64_t kTinyRefNs = 1893499200000000000;

Rig tiny_rig() {
  const auto c = io::read_calibration(tiny_date());
  EXPECT_TRUE(c.ok()) << c.error().describe();
  auto rig = Rig::from_calibration(*c);
  EXPECT_TRUE(rig.ok());
  return *rig;
}

double max_abs(const Eigen::Isometry3d& a, const Eigen::Isometry3d& b) {
  return (a.matrix() - b.matrix()).cwiseAbs().maxCoeff();
}

TEST(Rig, ReproducesGeneratorCalibrationChain) {
  const Rig rig = tiny_rig();
  const auto truth = synth::SynthCalibration::make(kTinyDownscale);
  EXPECT_LT(max_abs(rig.cam0_from_velo(), truth.cam0_from_velo), 1e-6);
  EXPECT_LT(max_abs(rig.velo_from_imu(), truth.velo_from_imu), 1e-6);
  ASSERT_TRUE(rig.has_camera(0));
  ASSERT_TRUE(rig.has_camera(2));
  for (int cam = 0; cam < 4; ++cam) {
    if (!rig.has_camera(cam)) {
      continue;
    }
    const auto rect = rig.rect_from_velo(cam);
    const auto raw = rig.raw_from_velo(cam);
    ASSERT_TRUE(rect.ok() && raw.ok());
    EXPECT_LT(max_abs(*rect, truth.cam0_from_rect(cam).inverse() * truth.cam0_from_velo), 1e-5)
        << cam;
    EXPECT_LT(max_abs(*raw, truth.cam0_from_raw(cam).inverse() * truth.cam0_from_velo), 1e-5)
        << cam;
  }
}

TEST(Rig, DevkitMatrixEqualsEuclideanChain) {
  const Rig rig = tiny_rig();
  const std::vector<Eigen::Vector3d> pts = {{10, 1, -1}, {25, -4, 0.5}, {5, 3, 2}, {-8, 0, 0}};
  for (int cam = 0; cam < 4; ++cam) {
    if (!rig.has_camera(cam)) {
      continue;
    }
    const Matrix34d M = *rig.velo_to_image(cam);
    const Matrix34d M_imu = *rig.imu_to_image(cam);
    const Eigen::Isometry3d T = *rig.rect_from_velo(cam);
    const Eigen::Matrix3d K = rig.camera(cam).P_rect.leftCols<3>();
    for (const Eigen::Vector3d& p : pts) {
      EXPECT_LT((apply(M, p) - K * (T * p)).norm(), 1e-9);
      // Isometry inverse() transposes R; the file's 7-digit R is orthonormal to ~1e-7 only.
      EXPECT_LT((apply(M_imu, rig.velo_from_imu().inverse() * p) - apply(M, p)).norm(), 1e-3);
    }
  }
}

TEST(Rig, RejectsMissingOrUnknownCameras) {
  EXPECT_EQ(Rig::from_calibration(io::KittiCalibration{}).error().code, ErrorCode::kMissing);
  const Rig rig = tiny_rig();
  EXPECT_FALSE(rig.velo_to_image(-1).ok());
  EXPECT_FALSE(rig.velo_to_image(4).ok());
  EXPECT_FALSE(rig.rect_from_velo(7).ok());
}

TEST(Projection, LandmarksLandWhereTheGeneratorPutsThem) {
  const Rig rig = tiny_rig();
  const auto truth = synth::SynthCalibration::make(kTinyDownscale);
  const synth::VehicleMotion motion;
  const auto triggers = test_util::read_csv(tiny_drive("_truth") / "camera_triggers.csv");
  const auto landmarks = test_util::read_csv(tiny_drive("_truth") / "landmarks.csv");
  ASSERT_FALSE(landmarks.empty());
  const Matrix34d M = *rig.velo_to_image(2);
  int checked = 0;
  for (const auto& tr : triggers) {
    if (static_cast<int>(tr[0]) != 2) {
      continue;
    }
    const double t = static_cast<double>(static_cast<std::int64_t>(tr[2]) - kTinyRefNs) * 1e-9;
    const Eigen::Isometry3d world_from_velo =
        motion.world_from_imu(t) * truth.velo_from_imu.inverse();
    const Eigen::Isometry3d world_from_rect2 =
        world_from_velo * truth.cam0_from_velo.inverse() * truth.cam0_from_rect(2);
    const Eigen::Matrix3d K_rect = truth.cameras[2].P_rect.leftCols<3>();
    for (const auto& lm : landmarks) {
      const Eigen::Vector3d top(lm[1], lm[2], lm[4]);
      const Eigen::Vector3d c = world_from_rect2.inverse() * top;
      if (c.z() < 1.0) {
        continue;
      }
      const Eigen::Vector3d expected = K_rect * c;
      const Eigen::Vector3d h = apply(M, world_from_velo.inverse() * top);
      EXPECT_NEAR(h.x() / h.z(), expected.x() / expected.z(), 1e-3);
      EXPECT_NEAR(h.y() / h.z(), expected.y() / expected.z(), 1e-3);
      ++checked;
    }
  }
  EXPECT_GT(checked, 0);
}

TEST(Projection, LidarReturnsNeverLandOnSky) {
  const Rig rig = tiny_rig();
  const auto cloud =
      io::read_velodyne_bin(tiny_drive("_sync") / "velodyne_points" / "data" / "0000000000.bin");
  ASSERT_TRUE(cloud.ok());
  const auto img = io::read_image(tiny_drive("_sync") / "image_02" / "data" / "0000000000.png");
  ASSERT_TRUE(img.ok());
  const auto pts = project_points(*cloud, *rig.velo_to_image(2), img->cols, img->rows);
  ASSERT_GT(pts.size(), 100U);
  std::size_t sky = 0;
  for (const ProjectedPoint& p : pts) {
    const auto& bgr = img->at<cv::Vec3b>(static_cast<int>(p.v), static_cast<int>(p.u));
    sky += (bgr == cv::Vec3b(235, 206, 135)) ? 1U : 0U;
  }
  EXPECT_LT(static_cast<double>(sky) / static_cast<double>(pts.size()), 0.01) << sky;
}

TEST(Projection, FiltersDepthAndImageBounds) {
  Matrix34d M = Matrix34d::Zero();
  M.leftCols<3>() << 100, 0, 50, 0, 100, 25, 0, 0, 1;
  const std::vector<io::PointXYZI> cloud = {
      {0, 0, 10, 0}, {0, 0, -10, 0}, {0, 0, 0.2F, 0}, {100, 0, 10, 0}, {0.001F, 0, 5, 0}};
  const auto pts = project_points(cloud, M, 100, 50);
  ASSERT_EQ(pts.size(), 2U);
  EXPECT_EQ(pts[0].index, 0U);
  EXPECT_FLOAT_EQ(pts[0].u, 50.0F);
  EXPECT_FLOAT_EQ(pts[0].v, 25.0F);
  EXPECT_FLOAT_EQ(pts[0].depth, 10.0F);
  EXPECT_EQ(pts[1].index, 4U);
  const cv::Mat depth = depth_image(pts, 100, 50);
  EXPECT_FLOAT_EQ(depth.at<float>(25, 50), 5.0F);  // nearest of the two points in pixel (50,25)
  EXPECT_FLOAT_EQ(depth.at<float>(0, 0), 0.0F);
}

TEST(Projection, RawProjectionAgreesWithRectificationMap) {
  const Rig rig = tiny_rig();
  const auto cloud =
      io::read_velodyne_bin(tiny_drive("_sync") / "velodyne_points" / "data" / "0000000000.bin");
  ASSERT_TRUE(cloud.ok());
  for (const int cam : {0, 2}) {
    const io::CameraCalib& c = rig.camera(cam);
    const RectifyMap map = make_rectify_map(c);
    const auto rect =
        project_points(*cloud, *rig.velo_to_image(cam), c.rect_size.x() - 1, c.rect_size.y() - 1);
    const auto raw = project_points_raw(*cloud, rig, cam);
    ASSERT_TRUE(raw.ok());
    std::vector<Eigen::Vector2d> raw_uv(cloud->size(), Eigen::Vector2d(-1, -1));
    for (const ProjectedPoint& p : *raw) {
      raw_uv[p.index] = {p.u, p.v};
    }
    std::vector<double> err;
    for (const ProjectedPoint& p : rect) {
      if (raw_uv[p.index].x() >= 0.0) {
        err.push_back((test_util::sample_map(map, p.u, p.v) - raw_uv[p.index]).norm());
      }
    }
    ASSERT_GT(err.size(), 50U) << cam;
    std::sort(err.begin(), err.end());
    EXPECT_LT(err[err.size() / 2], 0.01) << cam;
    EXPECT_LT(err.back(), 0.1) << cam;
  }
}

}  // namespace
}  // namespace rs::geo
