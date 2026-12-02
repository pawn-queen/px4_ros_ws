#pragma once

#include "px4_powerplant_mission_cpp/core.hpp"
#include "px4_powerplant_mission_cpp/motion.hpp"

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

} // namespace powerplant
