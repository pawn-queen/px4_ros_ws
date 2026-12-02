#pragma once

#include "px4_powerplant_mission_cpp/core.hpp"

namespace powerplant {

// Nearest "surface frontier": an unknown voxel that touches an observed
// occupied voxel inside the task ROI. In the EXPLORE phase these are the plant
// surface patches that have not been observed yet; the planner steers toward
// their centroid. Target-phase inspection patches take over once a target is
// detected.
inline std::optional<Vec3> nearest_surface_frontier(
    const PlanningMap &map, const TaskRoi &roi, const Vec3 &from,
    double cluster_radius_m = 1.5, size_t max_candidates = 20000) {
  if (!(map.resolution > 0) || !roi.valid() || !from.allFinite())
    return std::nullopt;
  const double res = map.resolution;
  std::vector<Vec3> frontier;
  frontier.reserve(256);
  for (const auto &cell : map.occupied) {
    const Vec3 center_cell =
        Vec3(double(cell[0]), double(cell[1]), double(cell[2])) * res;
    if (!roi.contains(center_cell))
      continue;
    for (int axis = 0; axis < 3; ++axis)
      for (int delta : {-1, 1}) {
        Key neighbor = cell;
        neighbor[axis] += delta;
        if (!inside(neighbor, map.bounds))
          continue;
        if (map.free.count(neighbor) || map.occupied.count(neighbor))
          continue;
        frontier.push_back(center(neighbor, res));
        if (frontier.size() >= max_candidates)
          break;
      }
    if (frontier.size() >= max_candidates)
      break;
  }
  if (frontier.empty())
    return std::nullopt;
  const Vec3 *nearest = nullptr;
  double best = std::numeric_limits<double>::infinity();
  for (const auto &p : frontier) {
    const double d = (p - from).norm();
    if (d < best) {
      best = d;
      nearest = &p;
    }
  }
  if (!nearest)
    return std::nullopt;
  Vec3 sum = Vec3::Zero();
  size_t count = 0;
  for (const auto &p : frontier) {
    if ((p - *nearest).norm() <= cluster_radius_m) {
      sum += p;
      ++count;
    }
  }
  return count ? std::optional<Vec3>(sum / double(count)) : std::nullopt;
}

} // namespace powerplant
