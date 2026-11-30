#include "roadsense/geometry/rig.hpp"

#include <fmt/format.h>

namespace rs::geo {

Result<Rig> Rig::from_calibration(const io::KittiCalibration& calib) {
  if (!calib.cam_to_cam.cameras[0]) {
    return make_error(ErrorCode::kMissing,
                      "camera 0 calibration is required (velo_to_cam targets cam0)");
  }
  Rig rig;
  rig.velo_from_imu_ = calib.imu_to_velo.transform();
  rig.cam0_from_velo_ = calib.velo_to_cam.transform();
  rig.R_rect_00_ = calib.cam_to_cam.cameras[0]->R_rect;
  rig.cams_ = calib.cam_to_cam.cameras;
  return rig;
}

bool Rig::has_camera(int cam) const noexcept {
  return cam >= 0 && cam < 4 && cams_.at(static_cast<std::size_t>(cam)).has_value();
}

const io::CameraCalib& Rig::camera(int cam) const {
  return *cams_.at(static_cast<std::size_t>(cam));
}

Result<int> Rig::check(int cam) const {
  if (!has_camera(cam)) {
    return make_error(ErrorCode::kInvalidArgument,
                      fmt::format("no calibration for camera {}", cam));
  }
  return cam;
}

Result<Eigen::Isometry3d> Rig::raw_from_velo(int cam) const {
  if (auto ok = check(cam); !ok) {
    return ok.error();
  }
  const io::CameraCalib& c = camera(cam);
  Eigen::Isometry3d raw_from_cam0 = Eigen::Isometry3d::Identity();
  raw_from_cam0.linear() = c.R;
  raw_from_cam0.translation() = c.T;
  return raw_from_cam0 * cam0_from_velo_;
}

Result<Eigen::Isometry3d> Rig::rect_from_velo(int cam) const {
  if (auto ok = check(cam); !ok) {
    return ok.error();
  }
  const io::CameraCalib& c = camera(cam);
  const Eigen::Matrix3d K = c.P_rect.leftCols<3>();
  // P_rect = K [I | t]  =>  t = K^-1 * P_rect(:, 3); K is upper triangular.
  const Eigen::Vector3d t =
      K.triangularView<Eigen::Upper>().solve(Eigen::Vector3d(c.P_rect.col(3)));
  Eigen::Isometry3d rect_from_cam0 = Eigen::Isometry3d::Identity();
  rect_from_cam0.linear() = R_rect_00_;
  rect_from_cam0.translation() = t;
  return rect_from_cam0 * cam0_from_velo_;
}

Result<Matrix34d> Rig::velo_to_image(int cam) const {
  if (auto ok = check(cam); !ok) {
    return ok.error();
  }
  Eigen::Matrix4d R_rect4 = Eigen::Matrix4d::Identity();
  R_rect4.topLeftCorner<3, 3>() = R_rect_00_;
  return Matrix34d(camera(cam).P_rect * R_rect4 * cam0_from_velo_.matrix());
}

Result<Matrix34d> Rig::imu_to_image(int cam) const {
  auto M = velo_to_image(cam);
  if (!M) {
    return M.error();
  }
  return Matrix34d(*M * velo_from_imu_.matrix());
}

}  // namespace rs::geo
