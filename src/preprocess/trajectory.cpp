#include "roadsense/preprocess/trajectory.hpp"

#include <algorithm>
#include <utility>

#include "roadsense/preprocess/units.hpp"

namespace rs::pre {

Trajectory::Trajectory(Geodetic origin, std::vector<Pose> poses)
    : origin_(origin), poses_(std::move(poses)) {}

Result<Pose> Trajectory::at(Timestamp t) const {
  if (poses_.empty() || t < poses_.front().t || t > poses_.back().t) {
    return make_error(ErrorCode::kOutOfRange,
                      "time " + format_kitti_timestamp(t) + " outside trajectory");
  }
  const auto it = std::lower_bound(poses_.begin(), poses_.end(), t,
                                   [](const Pose& p, Timestamp x) { return p.t < x; });
  if (it->t == t) {
    return *it;
  }
  const Pose& b = *it;
  const Pose& a = *std::prev(it);
  const double s = seconds_between(a.t, t) / seconds_between(a.t, b.t);
  Pose out;
  out.t = t;
  out.position = a.position + s * (b.position - a.position);
  out.velocity = a.velocity + s * (b.velocity - a.velocity);
  out.world_from_imu = a.world_from_imu.slerp(s, b.world_from_imu);
  return out;
}

double Trajectory::path_length_m() const noexcept {
  double len = 0.0;
  for (std::size_t i = 1; i < poses_.size(); ++i) {
    len += (poses_[i].position - poses_[i - 1].position).norm();
  }
  return len;
}

Result<Trajectory> trajectory_from_oxts(std::span<const io::OxtsSample> samples,
                                        const TrajectoryOptions& opts) {
  if (samples.empty()) {
    return make_error(ErrorCode::kInvalidArgument, "no OXTS samples");
  }
  for (std::size_t i = 1; i < samples.size(); ++i) {
    if (samples[i].t <= samples[i - 1].t) {
      return make_error(ErrorCode::kInconsistent,
                        "OXTS timestamps not strictly increasing at index " + std::to_string(i));
    }
  }
  const io::OxtsPacket& first = samples.front().packet;
  const Geodetic origin = opts.origin.value_or(Geodetic{first.lat, first.lon, first.alt});
  std::vector<Pose> poses;
  poses.reserve(samples.size());
  const LocalEnu enu(origin);
  const double scale = mercator_scale(origin.lat_deg);
  const Eigen::Vector2d m0 = mercator_xy(origin.lat_deg, origin.lon_deg, scale);
  for (const io::OxtsSample& s : samples) {
    const io::OxtsPacket& p = s.packet;
    Pose pose;
    pose.t = s.t;
    if (opts.projection == Projection::kWgs84Enu) {
      pose.position = enu.to_enu({p.lat, p.lon, p.alt});
    } else {
      const Eigen::Vector2d m = mercator_xy(p.lat, p.lon, scale) - m0;
      pose.position = {m.x(), m.y(), p.alt - origin.alt_m};
    }
    const NavState nav = nav_from_oxts(p);
    pose.world_from_imu = nav.world_from_body;
    pose.velocity = nav.velocity_enu;
    poses.push_back(pose);
  }
  return Trajectory(origin, std::move(poses));
}

Trajectory dead_reckon(std::span<const io::OxtsSample> samples, const Trajectory& reference) {
  std::vector<Pose> poses;
  if (samples.empty() || reference.empty()) {
    return {};
  }
  poses.reserve(samples.size());
  Pose p = reference.poses().front();
  poses.push_back(p);
  for (std::size_t i = 1; i < samples.size() && i < reference.size(); ++i) {
    const Pose& ref = reference.poses()[i];
    const double dt = seconds_between(poses.back().t, ref.t);
    p.position += 0.5 * dt * (poses.back().velocity + ref.velocity);
    p.t = ref.t;
    p.velocity = ref.velocity;
    p.world_from_imu = ref.world_from_imu;
    poses.push_back(p);
  }
  return {reference.origin(), std::move(poses)};
}

}  // namespace rs::pre
