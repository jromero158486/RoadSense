#include "roadsense/preprocess/units.hpp"

namespace rs::pre {

Eigen::Quaterniond world_from_imu(double roll, double pitch, double yaw) {
  const Eigen::Quaterniond q = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) *
                               Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()) *
                               Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX());
  return q.normalized();
}

NavState nav_from_oxts(const io::OxtsPacket& p) {
  NavState s;
  s.velocity_enu = {p.ve, p.vn, p.vu};
  s.accel_body = {p.ax, p.ay, p.az};
  s.gyro_body = {p.wx, p.wy, p.wz};
  s.world_from_body = world_from_imu(p.roll, p.pitch, p.yaw);
  s.speed_mps = std::hypot(p.vf, p.vl);
  return s;
}

}  // namespace rs::pre
