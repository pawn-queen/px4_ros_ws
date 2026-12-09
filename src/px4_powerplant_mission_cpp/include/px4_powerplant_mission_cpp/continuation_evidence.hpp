#pragma once

#include "px4_powerplant_mission_cpp/motion.hpp"
#include "px4_powerplant_mission_cpp/prediction_snapshot.hpp"

namespace powerplant {

// Cell-level continuation check for a committed short/probe leg: the route
// plus its retreat to the proved stop must be observed free, inside the
// confirmed column, or an authorized predicted-free cell. Observed occupied
// always vetoes. The executor still checks the full stopping envelope; this is
// the task-layer half of the shared evidence.
inline bool path_is_probe_authorized(const Path &path,
                                     const MotionSafetyDomain &domain,
                                     const PredictionSnapshot &snapshot,
                                     const PredictionConfig &config,
                                     const Keys *tolerated_blind = nullptr) {
  if (path.size() < 2 || !domain.map)
    return false;
  const double resolution = domain.map->resolution > 0
                                ? domain.map->resolution
                                : snapshot.resolution;
  if (!std::isfinite(resolution) || resolution <= 0)
    return false;
  const double step = resolution * .5;
  const double epsilon = 1e-9 * std::max(1.0, resolution);
  for (size_t i = 1; i < path.size(); ++i) {
    const Vec3 a = path[i - 1], b = path[i];
    const double length = (b - a).norm();
    if (!std::isfinite(length))
      return false;
    const int samples = std::max(1, int(std::ceil(length / step)));
    for (int s = 0; s <= samples; ++s) {
      const Vec3 p = a + (b - a) * (double(s) / double(samples));
      const Key k = key(p, resolution);
      const Vec3 lo = Vec3(double(k[0]), double(k[1]), double(k[2])) * resolution;
      const Vec3 hi = lo + Vec3::Constant(resolution);
      if (domain.map->occupied.count(k))
        return false;
      if ((domain.column && column_contains_cell(*domain.column, lo, hi)) ||
          (domain.safe_region && domain.safe_region->contains(lo, hi)))
        continue;
      if (domain.map->free.count(k))
        continue;
      if (tolerated_blind && tolerated_blind->count(k))
        continue;
      const auto cell = snapshot.query_cell(k);
      // Relaxed connectivity (stage4-r27): own free ray evidence is accepted
      // when the connectivity search is disabled for this run.
      const bool predicted_free = cell &&
          (cell->connected_to_observed_free ||
           (config.allow_disconnected_free_evidence && cell->free_evidence > 0.));
      if (!cell || !predicted_free ||
          cell->obstacle_probability > config.cell_threshold)
        return false;
    }
  }
  return true;
}

} // namespace powerplant
