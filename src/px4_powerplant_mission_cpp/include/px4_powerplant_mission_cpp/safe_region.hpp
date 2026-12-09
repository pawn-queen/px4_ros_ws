#pragma once

#include "px4_powerplant_mission_cpp/core.hpp"
#include "px4_powerplant_mission_cpp/motion.hpp"
#include <algorithm>
#include <cmath>
#include <vector>

namespace powerplant {

struct SafeRegionSeedStats {
  size_t free_added = 0;
  size_t occupied_cells = 0;
  Key first_occupied{};
};

// Seed an operator-declared clear region into a planning view: every cell not
// observed occupied becomes observed-free. Occupied cells are never overridden
// and are counted so the declaration can be audited.
inline SafeRegionSeedStats seed_declared_free(PlanningMap &map,
                                              const DeclaredSafeRegion &region,
                                              size_t max_cells = 2000000) {
  SafeRegionSeedStats out;
  if (!region.valid() || !(map.resolution > 0))
    return out;
  const double res = map.resolution;
  const Key first = key(region.minimum, res), last = key(region.maximum, res);
  const int64_t count = int64_t(last[0] - first[0] + 1) *
                        int64_t(last[1] - first[1] + 1) *
                        int64_t(last[2] - first[2] + 1);
  if (count <= 0 || size_t(count) > max_cells)
    throw std::invalid_argument("declared safe region volume too large");
  for (int64_t x = first[0]; x <= last[0]; ++x)
    for (int64_t y = first[1]; y <= last[1]; ++y)
      for (int64_t z = first[2]; z <= last[2]; ++z) {
        const Key k{int(x), int(y), int(z)};
        if (!inside(k, map.bounds))
          continue;
        if (map.occupied.count(k)) {
          if (out.occupied_cells++ == 0)
            out.first_occupied = k;
          continue;
        }
        if (map.free.insert(k).second)
          ++out.free_added;
      }
  map.index.reset();
  return out;
}

// Offline-calibration sampling (ADR-0005 rev4): unknown cells within `radius`
// of `station`, outside the declared region, nearest first, preferring cells
// not yet reported. Only feeds the logged calibration set, never admission.
inline Keys calibration_unknown_keys(const PlanningMap &map, const Vec3 &station,
                                     double radius,
                                     const DeclaredSafeRegion &region,
                                     const Keys &reported, size_t cap) {
  if (!(map.resolution > 0) || !(radius > 0) || !station.allFinite() || cap == 0)
    return {};
  const double res = map.resolution;
  const Key c = key(station, res);
  const int n = int(std::ceil(radius / res));
  const Vec3 half = Vec3::Constant(res / 2);
  std::vector<std::pair<double, Key>> fresh, seen;
  for (int x = -n; x <= n; ++x)
    for (int y = -n; y <= n; ++y)
      for (int z = -n; z <= n; ++z) {
        const Key k{c[0] + x, c[1] + y, c[2] + z};
        if (!inside(k, map.bounds) || map.free.count(k) || map.occupied.count(k))
          continue;
        const Vec3 p = center(k, res);
        const double d2 = (p - station).squaredNorm();
        if (d2 > radius * radius || region.contains(p - half, p + half))
          continue;
        (reported.count(k) ? seen : fresh).push_back({d2, k});
      }
  std::sort(fresh.begin(), fresh.end());
  std::sort(seen.begin(), seen.end());
  Keys out;
  for (const auto *list : {&fresh, &seen})
    for (const auto &[d2, k] : *list) {
      if (out.size() >= cap)
        return out;
      out.insert(k);
    }
  return out;
}

} // namespace powerplant
