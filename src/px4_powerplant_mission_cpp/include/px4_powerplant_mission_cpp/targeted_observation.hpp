#pragma once

#include "px4_powerplant_mission_cpp/raycast.hpp"
#include <tuple>

namespace powerplant {
struct TargetedObservationPose {
  Vec3 position = Vec3::Zero();
  double yaw_rad = 0;
  size_t visible_count = 0;
  size_t potential_count = 0;
  double ray_gain = 0.;
};

// Predict where to look. A predicted sightline supplies no occupancy evidence
// and the position and turn still require an independent motion certificate.
inline std::vector<TargetedObservationPose> targeted_observation_poses(
    const PlanningMap &map, const ExplorationConfig &config,
    const Vec3 &station, double yaw, const Keys &missing,
    const Cancel &cancel = {}, std::optional<Vec3> anchor = {},
    const std::function<double(const Key &, const Vec3 &)> &ray_gain = {}) {
  const double resolution = map.resolution;
  const double range = config.sensor_range_m;
  const Vec3 anchor_position = anchor.value_or(station);
  if (!config.camera_calibrated || !station.allFinite() || !std::isfinite(yaw) ||
      !anchor_position.allFinite() ||
      !config.camera_translation_flu.allFinite() ||
      !config.camera_rotation_rpy_rad.allFinite() || !std::isfinite(resolution) ||
      resolution <= 0 || !std::isfinite(range) || range <= 0 ||
      config.yaw_bins < 1 || config.yaw_bins > 64 || missing.empty())
    return {};

  const auto &mount = config.camera_rotation_rpy_rad;
  const Quat camera_rotation(
      Eigen::AngleAxisd(mount.z(), Vec3::UnitZ()) *
      Eigen::AngleAxisd(mount.y(), Vec3::UnitY()) *
      Eigen::AngleAxisd(mount.x(), Vec3::UnitX()));
  std::vector<Key> targets(missing.begin(), missing.end());
  constexpr size_t max_targets = 256;
  const auto target_count = std::min(targets.size(), max_targets);
  std::partial_sort(targets.begin(), targets.begin() + target_count, targets.end(),
                    [&](const Key &a, const Key &b) {
    return std::pair{(center(a, resolution) - station).squaredNorm(), a} <
           std::pair{(center(b, resolution) - station).squaredNorm(), b};
  });
  targets.resize(target_count);

  Path positions{station};
  if ((station - anchor_position).norm() > 1e-6)
    positions.push_back(anchor_position);
  for (int steps : {1, 2}) {
    const double distance = steps * resolution;
    for (int sign : {-1, 1}) {
      const Vec3 position = anchor_position + Vec3(0., 0., sign * distance);
      if ((position - station).norm() > 1e-6)
        positions.push_back(position);
    }
    for (int direction = 0; direction < 8; ++direction) {
      const double angle = direction * pi / 4.;
      const Vec3 position = anchor_position +
          distance * Vec3(std::cos(angle), std::sin(angle), 0.);
      if ((position - station).norm() > 1e-6)
        positions.push_back(position);
    }
  }

  std::vector<double> headings{wrap_pi(yaw)};
  for (int bin = 0; bin < config.yaw_bins; ++bin) {
    const double heading = -pi + bin * 2 * pi / config.yaw_bins;
    if (std::abs(wrap_pi(heading - yaw)) > .02)
      headings.push_back(heading);
  }
  std::vector<TargetedObservationPose> poses;
  for (const auto &position : positions) {
    for (double heading : headings) {
      check_cancel(cancel);
      const Quat body_rotation(Eigen::AngleAxisd(heading, Vec3::UnitZ()));
      const Quat rotation = body_rotation * camera_rotation;
      const Vec3 origin = position + body_rotation * config.camera_translation_flu;
      const Key start = key(origin, resolution);
      if (!inside(start, map.bounds) || map.occupied.count(start))
        continue;
      TargetedObservationPose pose{position, heading};
      for (const auto &target : targets) {
        if (map.free.count(target) || map.occupied.count(target))
          continue;
        const Vec3 point = center(target, resolution);
        const Vec3 view = rotation.conjugate() * (point - origin);
        if (view.x() <= 1e-9 || view.norm() > range)
          continue;
        const double horizontal = std::atan2(view.y(), view.x());
        const double vertical = std::atan2(view.z(), view.x());
        if (!(horizontal >= config.camera_yaw_min_rad &&
              horizontal <= config.camera_yaw_max_rad &&
              vertical >= config.camera_pitch_min_rad &&
              vertical <= config.camera_pitch_max_rad))
          continue;
        bool occupied = false, unknown = false;
        try {
          walk_ray_positive(origin, point, resolution,
            [&](const Key &cell, long double, long double) {
              if (cell != target) {
                occupied |= map.occupied.count(cell) != 0;
                unknown |= !inside(cell, map.bounds) || !map.free.count(cell);
              }
            }, 512);
        } catch (const std::length_error &) {
          continue;  // An unexamined sightline adds no predicted gain.
        }
        if (!occupied) {
          if (unknown)
            ++pose.potential_count;
          else
            ++pose.visible_count;
          if (ray_gain)
            pose.ray_gain += (unknown ? .25 : 1.) * ray_gain(target, origin);
        }
      }
      if (pose.visible_count || pose.potential_count)
        poses.push_back(pose);
    }
  }
  const auto preference = [&](const TargetedObservationPose &pose) {
    return std::tuple{-(pose.visible_count + pose.ray_gain), max_targets - pose.potential_count,
                      (pose.position - station).squaredNorm(),
                      std::abs(wrap_pi(pose.yaw_rad - yaw)), pose.position.x(),
                      pose.position.y(), pose.position.z(), pose.yaw_rad};
  };
  std::sort(poses.begin(), poses.end(), [&](const auto &a, const auto &b) {
    return preference(a) < preference(b);
  });
  return poses;
}

struct ObservationStay {
  int64_t started_ns = 0;
  unsigned attempts = 0;
  unsigned consecutive_without_progress = 0;
  static constexpr unsigned max_attempts = 2;
  // One admitted motion attempt at a station. The planner can take 8-13 s on
  // the full site map, so a 12 s budget regularly expired before the next
  // local leg was even ready. stage4-r40 showed 30 s is too short when a
  // ROI bottleneck observation takes 17-21 s before the next planning pass;
  // stage4-r42 A/B relaxation raises it to 60 s, still bounding a stuck
  // station while covering one observation plus a slow planning pass.
  static constexpr double max_duration_s = 60;

  double remaining_s(int64_t now_ns) const {
    if (started_ns <= 0 || now_ns < started_ns)
      return 0;
    return std::max(0., max_duration_s - (now_ns - started_ns) * 1e-9);
  }

  bool can_try(int64_t now_ns, double remaining_flight_s, double certified_return_s,
               double reserve_s, double proposed_s) const {
    return attempts < max_attempts && consecutive_without_progress < 2 &&
           std::isfinite(remaining_flight_s) && std::isfinite(certified_return_s) &&
           certified_return_s >= 0 && std::isfinite(reserve_s) && reserve_s >= 0 &&
           std::isfinite(proposed_s) && proposed_s > 0 &&
           proposed_s <= remaining_s(now_ns) &&
           proposed_s <= remaining_flight_s - certified_return_s - reserve_s;
  }

  void record_result(bool progress) {
    ++attempts;
    consecutive_without_progress = progress ? 0 : consecutive_without_progress + 1;
  }
};
} // namespace powerplant
