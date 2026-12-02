#pragma once

#include "px4_powerplant_mission_cpp/core.hpp"
#include "px4_powerplant_mission_cpp/motion.hpp"

namespace powerplant {

// Audited prediction-probe parameters (ADR-0005). Defaults are the conservative
// SITL v0; the real-flight cell threshold is a separate, stricter value and
// enabling the probe still requires the ADR's validation gate.
struct PredictionConfig {
  double window_m = 10.;
  double resolution_m = .25;
  // A cell with no observed free cell within this range is not authorized.
  double evidence_range_m = 2.;
  // Occupied evidence this close means the cell is treated as blocked.
  double contact_m = .35;
  // Predicted cell probability threshold (SITL experiment value).
  double cell_threshold = .1;
  // Observed evidence ages past this decay; the map snapshot does not carry
  // per-cell age yet, so v0 treats all exported evidence as fresh.
  double age_decay_s = 30.;
  double occupancy_weight = .6;
  double free_weight = .2;
  double probability_margin = .02;
};

struct PredictionCell {
  // Conservative obstacle-probability upper bound in [0, 1].
  double obstacle_probability = 1.;
  // True when a path of free or predicted-free cells connects this cell to an
  // observed free cell inside the window.
  bool connected_to_observed_free = false;
  // Manhattan distances to the nearest observed free / occupied cell (m).
  double nearest_free_m = std::numeric_limits<double>::infinity();
  double nearest_occupied_m = std::numeric_limits<double>::infinity();
};

struct PredictionSnapshot {
  int64_t map_revision = 0;
  double resolution = .25;
  Bounds bounds{};
  KeyMap<PredictionCell> cells;
  size_t observed_free = 0, observed_occupied = 0;

  // Map maturity gate: enough observed free cells in the local window.
  bool mature(size_t minimum_observed_free) const {
    return observed_free >= minimum_observed_free;
  }
};

// Build a local prediction snapshot around `station`. Only the local window is
// exported; observed free/occupied cells keep their map meaning and unknown
// cells receive a distance-based upper bound. This is the geometric v0 from
// the design: it is meant to be calibrated against replay/ground truth before
// any authorization is enabled.
inline PredictionSnapshot build_prediction_snapshot(
    const PlanningMap &map, const Vec3 &station, const PredictionConfig &c,
    int64_t map_revision = 0, const Cancel &cancel = {}) {
  PredictionSnapshot out;
  out.map_revision = map_revision;
  out.resolution = c.resolution_m > 0 ? c.resolution_m : map.resolution;
  if (!station.allFinite() || !std::isfinite(c.window_m) || c.window_m <= 0)
    return out;
  const double r = out.resolution;
  const Vec3 half = Vec3::Constant(c.window_m);
  Key first = key(station - half, r);
  Key last = key(station + half, r);
  out.bounds = Bounds{first, last};
  const std::array<int, 3> dims{
      int(last[0] - first[0]) + 1, int(last[1] - first[1]) + 1,
      int(last[2] - first[2]) + 1};
  const size_t total = size_t(dims[0]) * size_t(dims[1]) * size_t(dims[2]);
  if (dims[0] <= 0 || dims[1] <= 0 || dims[2] <= 0 || total > 2000000)
    return out;
  const auto flat = [&](int x, int y, int z) {
    return (size_t(x) * size_t(dims[1]) + size_t(y)) * size_t(dims[2]) + size_t(z);
  };
  const int unvisited = std::numeric_limits<int>::max();
  std::vector<int> free_dist(total, unvisited), occupied_dist(total, unvisited);
  std::vector<uint8_t> observed_free(total, 0), observed_occupied(total, 0);
  std::vector<std::pair<Key, int>> sources;
  const auto visit = [&](const Keys &cells, bool occupied) {
    for (const auto &k : cells) {
      if ((k[0] < first[0] || k[0] > last[0]) || (k[1] < first[1] || k[1] > last[1]) ||
          (k[2] < first[2] || k[2] > last[2]))
        continue;
      const int x = k[0] - first[0], y = k[1] - first[1], z = k[2] - first[2];
      const size_t index = flat(x, y, z);
      if (occupied) {
        observed_occupied[index] = 1;
        occupied_dist[index] = 0;
        ++out.observed_occupied;
      } else {
        observed_free[index] = 1;
        free_dist[index] = 0;
        ++out.observed_free;
      }
      sources.emplace_back(k, occupied ? 1 : 0);
    }
  };
  visit(map.free, false);
  visit(map.occupied, true);

  // Multi-source BFS distances (Manhattan), cancellable for bounded planning.
  const auto flood = [&](std::vector<int> &distance) {
    std::vector<size_t> queue;
    queue.reserve(total / 4);
    for (size_t i = 0; i < total; ++i)
      if (distance[i] == 0)
        queue.push_back(i);
    for (size_t head = 0; head < queue.size(); ++head) {
      const size_t current = queue[head];
      const int x = int((current / size_t(dims[2])) / size_t(dims[1]));
      const int y = int((current / size_t(dims[2])) % size_t(dims[1]));
      const int z = int(current % size_t(dims[2]));
      const int next = distance[current] + 1;
      const std::array<std::array<int, 3>, 6> moves{{{1, 0, 0},  {-1, 0, 0}, {0, 1, 0},
                                                    {0, -1, 0}, {0, 0, 1},  {0, 0, -1}}};
      for (const auto &m : moves) {
        const int nx = x + m[0], ny = y + m[1], nz = z + m[2];
        if (nx < 0 || ny < 0 || nz < 0 || nx >= dims[0] || ny >= dims[1] ||
            nz >= dims[2])
          continue;
        const size_t index = flat(nx, ny, nz);
        if (distance[index] != unvisited)
          continue;
        distance[index] = next;
        if (observed_occupied[index])
          continue; // occupied blocks traversal for both fields
        queue.push_back(index);
      }
      if ((head & 0x3ff) == 0)
        check_cancel(cancel);
    }
  };
  // Occupied traversal is blocked by occupied cells only; free distances are
  // blocked by occupied cells too (free evidence never passes a wall).
  flood(occupied_dist);
  flood(free_dist);
  const double evidence = std::max(r, c.evidence_range_m);
  const double contact = std::max(0., c.contact_m);
  const double occupancy = std::clamp(c.occupancy_weight, 0., 1.);
  const double free_weight = std::clamp(c.free_weight, 0., 1.);
  for (size_t i = 0; i < total; ++i) {
    if (observed_free[i] || observed_occupied[i])
      continue;
    const int x = int((i / size_t(dims[2])) / size_t(dims[1]));
    const int y = int((i / size_t(dims[2])) % size_t(dims[1]));
    const int z = int(i % size_t(dims[2]));
    const Key k{first[0] + x, first[1] + y, first[2] + z};
    PredictionCell cell;
    cell.nearest_free_m =
        free_dist[i] == unvisited ? std::numeric_limits<double>::infinity()
                                  : free_dist[i] * r;
    cell.nearest_occupied_m =
        occupied_dist[i] == unvisited ? std::numeric_limits<double>::infinity()
                                      : occupied_dist[i] * r;
    if (!std::isfinite(cell.nearest_free_m) || cell.nearest_free_m > evidence) {
      cell.obstacle_probability = 1.;
    } else {
      const double free_term =
          free_weight * std::min(1., cell.nearest_free_m / evidence);
      const double occupancy_term =
          occupancy * std::exp(-cell.nearest_occupied_m /
                               std::max(r, .25));
      double p = free_term + occupancy_term + c.probability_margin;
      if (std::isfinite(cell.nearest_occupied_m) &&
          cell.nearest_occupied_m <= contact)
        p = 1.;
      cell.obstacle_probability = std::clamp(p, 0., 1.);
    }
    out.cells.emplace(k, cell);
  }
  // Connectivity: BFS from observed free through free or predicted-free cells.
  std::vector<uint8_t> reachable(total, 0);
  std::vector<size_t> queue;
  for (size_t i = 0; i < total; ++i)
    if (observed_free[i]) {
      reachable[i] = 1;
      queue.push_back(i);
    }
  const auto predicted_free = [&](size_t index) {
    if (observed_occupied[index])
      return false;
    if (observed_free[index])
      return true;
    const int x = int((index / size_t(dims[2])) / size_t(dims[1]));
    const int y = int((index / size_t(dims[2])) % size_t(dims[1]));
    const int z = int(index % size_t(dims[2]));
    const Key k{first[0] + x, first[1] + y, first[2] + z};
    const auto found = out.cells.find(k);
    return found != out.cells.end() &&
           found->second.obstacle_probability <= c.cell_threshold;
  };
  const std::array<std::array<int, 3>, 6> moves{{{1, 0, 0},  {-1, 0, 0}, {0, 1, 0},
                                                {0, -1, 0}, {0, 0, 1},  {0, 0, -1}}};
  for (size_t head = 0; head < queue.size(); ++head) {
    const size_t current = queue[head];
    const int x = int((current / size_t(dims[2])) / size_t(dims[1]));
    const int y = int((current / size_t(dims[2])) % size_t(dims[1]));
    const int z = int(current % size_t(dims[2]));
    for (const auto &m : moves) {
      const int nx = x + m[0], ny = y + m[1], nz = z + m[2];
      if (nx < 0 || ny < 0 || nz < 0 || nx >= dims[0] || ny >= dims[1] ||
          nz >= dims[2])
        continue;
      const size_t index = flat(nx, ny, nz);
      if (reachable[index] || !predicted_free(index))
        continue;
      reachable[index] = 1;
      queue.push_back(index);
    }
  }
  for (size_t i = 0; i < total; ++i) {
    if (observed_free[i] || observed_occupied[i])
      continue;
    const int x = int((i / size_t(dims[2])) / size_t(dims[1]));
    const int y = int((i / size_t(dims[2])) % size_t(dims[1]));
    const int z = int(i % size_t(dims[2]));
    const Key k{first[0] + x, first[1] + y, first[2] + z};
    const auto found = out.cells.find(k);
    if (found != out.cells.end())
      found->second.connected_to_observed_free = reachable[i] != 0;
  }
  return out;
}

// Probe-envelope authorization: an envelope is admissible only when every
// intersecting cell is observed free or a connected predicted-free cell below
// the configured threshold. Observed occupied always vetoes. This is a pure
// check (no motion plan is built) so it can be unit-tested and audited before
// the plan/executor handover is wired in.
struct ProbeAuthorization {
  bool authorized = false;
  std::string reason;
  size_t observed_free_cells = 0, predicted_cells = 0, checked_cells = 0;
  // First cell that caused a rejection, for diagnostics.
  Key failed_key{};
};

inline ProbeAuthorization authorize_probe_box(
    const MotionSafetyDomain &domain, const PredictionSnapshot &snapshot,
    const MotionSafetyBox &box, const PredictionConfig &c,
    size_t max_cells = 20000) {
  ProbeAuthorization out;
  if (!domain.map) {
    out.reason = "INVALID_PROBE_MAP";
    return out;
  }
  if (!box.minimum.allFinite() || !box.maximum.allFinite() ||
      (box.minimum.array() > box.maximum.array()).any()) {
    out.reason = "INVALID_PROBE_ENVELOPE";
    return out;
  }
  const double resolution = domain.map->resolution > 0 ? domain.map->resolution
                                                       : snapshot.resolution;
  if (!std::isfinite(resolution) || resolution <= 0) {
    out.reason = "INVALID_PROBE_RESOLUTION";
    return out;
  }
  const Key first = key(box.minimum, resolution);
  const Key last = key(box.maximum, resolution);
  uint64_t count = 1;
  for (int axis = 0; axis < 3; ++axis) {
    const uint64_t length = uint64_t(int64_t(last[axis]) - first[axis]) + 1;
    if (length > max_cells || count > max_cells / length) {
      out.reason = "PROBE_CHECK_BUDGET_EXCEEDED";
      return out;
    }
    count *= length;
  }
  const double epsilon = 1e-9 * std::max(1.0, resolution);
  for (int64_t x = first[0]; x <= last[0]; ++x)
    for (int64_t y = first[1]; y <= last[1]; ++y)
      for (int64_t z = first[2]; z <= last[2]; ++z) {
        const Key k{int(x), int(y), int(z)};
        const Vec3 cell_min = Vec3(double(x), double(y), double(z)) * resolution;
        const Vec3 cell_max = cell_min + Vec3::Constant(resolution);
        if ((cell_min.array() > box.maximum.array() + epsilon).any() ||
            (cell_max.array() < box.minimum.array() - epsilon).any())
          continue;
        // Same rounded-envelope geometry as the strict authorizer: a cell in
        // the AABB corner but outside the body envelope cannot be hit.
        if (!motion_box_intersects_cell(box, cell_min, cell_max, epsilon))
          continue;
        ++out.checked_cells;
        if (domain.map->occupied.count(k)) {
          out.reason = "OCCUPIED_PROBE_ENVELOPE";
          out.failed_key = k;
          return out;
        }
        if ((domain.column && column_contains_cell(*domain.column, cell_min,
                                                   cell_max)) ||
            (domain.safe_region &&
             domain.safe_region->contains(cell_min, cell_max))) {
          // The confirmed takeoff column and the operator-declared safe region
          // carry the same clearance evidence for the probe path as for the
          // strict path.
          ++out.observed_free_cells;
          continue;
        }
        if (domain.map->free.count(k)) {
          ++out.observed_free_cells;
          continue;
        }
        const auto found = snapshot.cells.find(k);
        if (found == snapshot.cells.end()) {
          out.reason = "UNPREDICTED_PROBE_ENVELOPE";
          out.failed_key = k;
          return out;
        }
        const auto &cell = found->second;
        if (!cell.connected_to_observed_free) {
          out.reason = "DISCONNECTED_PROBE_ENVELOPE";
          out.failed_key = k;
          return out;
        }
        if (cell.obstacle_probability > c.cell_threshold) {
          out.reason = "PREDICTED_OBSTACLE_PROBE_ENVELOPE";
          out.failed_key = k;
          return out;
        }
        ++out.predicted_cells;
      }
  out.authorized = true;
  return out;
}

} // namespace powerplant
