#pragma once

#include "px4_powerplant_mission_cpp/core.hpp"

namespace powerplant {

// A scored short first-leg candidate: a step in one yaw direction whose goal
// looks toward frontier space while keeping a clearance margin from observed
// occupied cells. The mission filters the goal against the confirmed takeoff
// column / observed free space and proves the leg with the strict authorizer.
struct FirstLegCandidate {
  Vec3 goal = Vec3::Zero();
  int frontier_cells = 0;
  double margin_m = 0;
  double score = 0;
};

inline std::vector<FirstLegCandidate> first_leg_candidates(
    const Vec3 &position, const PlanningMap &map, double yaw_rad,
    int directions = 8, const std::vector<double> &steps = {.5, 1., 2.},
    double frontier_window_m = 1.) {
  std::vector<FirstLegCandidate> out;
  if (!position.allFinite() || directions <= 0 || steps.empty())
    return out;
  const double resolution = map.resolution > 0 ? map.resolution : .25;
  const double window = std::max(resolution, frontier_window_m);
  const Key first = key(position - Vec3::Constant(window), resolution);
  const Key last = key(position + Vec3::Constant(window), resolution);
  for (int i = 0; i < directions; ++i) {
    const double heading = yaw_rad + 2. * pi * double(i) / double(directions);
    const Vec3 direction(std::cos(heading), std::sin(heading), 0.);
    for (double step : steps) {
      const Vec3 goal = position + direction * step;
      if (!goal.allFinite())
        continue;
      // Clearance: nearest observed occupied cell around the goal.
      double margin = window;
      const Key gfirst = key(goal - Vec3::Constant(window), resolution);
      const Key glast = key(goal + Vec3::Constant(window), resolution);
      for (int64_t x = gfirst[0]; x <= glast[0]; ++x)
        for (int64_t y = gfirst[1]; y <= glast[1]; ++y)
          for (int64_t z = gfirst[2]; z <= glast[2]; ++z) {
            if (!map.occupied.count({int(x), int(y), int(z)}))
              continue;
            const Vec3 cell = Vec3(double(x), double(y), double(z)) * resolution;
            margin = std::min(margin, (cell - goal).norm());
          }
      // Frontier: observed free cells with an unknown neighbor near the goal.
      int frontier = 0;
      for (int64_t x = gfirst[0]; x <= glast[0]; ++x)
        for (int64_t y = gfirst[1]; y <= glast[1]; ++y)
          for (int64_t z = gfirst[2]; z <= glast[2]; ++z) {
            const Key k{int(x), int(y), int(z)};
            if (!map.free.count(k))
              continue;
            bool adjacent_unknown = false;
            for (int axis = 0; axis < 3 && !adjacent_unknown; ++axis)
              for (int delta : {-1, 1}) {
                Key neighbor = k;
                neighbor[axis] += delta;
                if (!map.free.count(neighbor) && !map.occupied.count(neighbor)) {
                  adjacent_unknown = true;
                  break;
                }
              }
            if (adjacent_unknown)
              ++frontier;
          }
      FirstLegCandidate candidate;
      candidate.goal = goal;
      candidate.frontier_cells = frontier;
      candidate.margin_m = margin;
      candidate.score = double(frontier) * std::min(margin, window);
      out.push_back(candidate);
    }
  }
  std::sort(out.begin(), out.end(), [](const auto &a, const auto &b) {
    return a.score > b.score;
  });
  return out;
}

} // namespace powerplant
