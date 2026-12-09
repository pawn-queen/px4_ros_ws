#pragma once

#include "px4_powerplant_mission_cpp/core.hpp"
#include "px4_powerplant_mission_cpp/motion.hpp"

namespace powerplant {

struct SensorRaySnapshot;
class RayKernelIndex;
enum class PredictionModel { LegacyDistance, RayKernel };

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
  // Maximum accepted measured ray age. The legacy model has no ray ages.
  double age_decay_s = 30.;
  double occupancy_weight = .6;
  double free_weight = .2;
  double probability_margin = .02;
  PredictionModel model = PredictionModel::LegacyDistance;
  double kernel_free_bandwidth_m = .25;
  double kernel_occupied_bandwidth_m = .30;
  double kernel_confidence = .95;
  double kernel_min_parallax_rad = 10. * pi / 180.;
  // Effective pseudo-count of a fully supported independent view.
  double kernel_view_weight = 1.;
  // ADR-0005 revision 4 (restricted sensors). Defaults keep the strict model.
  // Lidar and depth from one origin form separate views.
  bool kernel_cross_sensor_views = false;
  // Extra pseudo-count fraction for each additional frame of one view whose
  // stamp differs by at least kernel_frame_interval_s, at most frame_cap.
  double kernel_frame_weight = 0.;
  size_t kernel_frame_cap = 0;
  double kernel_frame_interval_s = .2;
  // Lidar free evidence may extend this many voxel layers off its scan plane
  // with the given weight; truncated next to any observed occupied cell.
  int lidar_vertical_voxels = 0;
  double lidar_vertical_weight = .5;
  // Declared safe region cells (not observed occupied) count as observed free.
  std::optional<DeclaredSafeRegion> safe_region;
  // Relaxed connectivity (ADR-0005 §14/§16 amendment, stage4-r27): a predicted
  // cell with its own free ray evidence is authorized even when no free path
  // connects it to observed free. SITL failure cells are unknown pockets with
  // no free corridor, so the connectivity gate otherwise authorizes nothing.
  bool allow_disconnected_free_evidence = true;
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
  double occupied_evidence = 0., free_evidence = 0.;
  size_t independent_views = 0;
  double nearest_ray_gap_m = inf, newest_observation_age_s = inf;
  double sampling_gap_m = inf, lidar_height_gap_m = inf;
  double depth_jump_m = 0.;
  bool depth_edge = false;
  // Diagnostics for ADR-0005 revision 4 aggregation.
  size_t free_frames = 0;
  bool lidar_vertical_extrapolated = false;
  size_t source_ray_index = std::numeric_limits<size_t>::max();
  Vec3 source_origin = Vec3::Zero(), source_endpoint = Vec3::Zero();
  Vec3 lidar_source_origin = Vec3::Zero();
  MappingSource source_sensor = MappingSource::depth;
  int64_t source_stamp_ns = 0;
  // Earliest expiry of the evidence used to compute this result, in ROS time.
  int64_t valid_until_ns = 0;
};

struct PredictionSnapshot {
  int64_t map_revision = 0;
  int64_t ray_revision = 0, ray_epoch = 0, evaluated_at_ns = 0;
  PredictionModel model = PredictionModel::LegacyDistance;
  double resolution = .25;
  // Threshold used when the snapshot was built; materialization needs it to
  // re-derive predicted-free connectivity for the ray-kernel model.
  double cell_threshold = 0.;
  // Full-window connectivity for the ray-kernel model: cells reachable from
  // observed free through observed/free or predicted-free cells. Empty for
  // the legacy model (which marks cells during construction).
  Keys connected_cells;
  Bounds bounds{};
  KeyMap<PredictionCell> cells;
  size_t observed_free = 0, observed_occupied = 0;

  // Map maturity gate: enough observed free cells in the local window.
  bool mature(size_t minimum_observed_free) const {
    return observed_free >= minimum_observed_free;
  }

  const PredictionCell *find_cell(const Key &key) const {
    const auto found = cells.find(key);
    return found == cells.end() ? nullptr : &found->second;
  }
  std::optional<PredictionCell> query_cell(const Key &key) const;
  PredictionSnapshot materialize(const Keys &keys, const Cancel &cancel = {}) const;
  std::shared_ptr<const RayKernelIndex> ray_index;
};

// The ray model evaluates only requested unknown cells. The legacy distance
// model remains available for geometric baseline comparisons.
PredictionSnapshot build_prediction_snapshot(
    const PlanningMap &map, const Vec3 &station, const PredictionConfig &c,
    int64_t map_revision = 0, const Cancel &cancel = {},
    std::shared_ptr<const SensorRaySnapshot> rays = {},
    int64_t evaluation_stamp_ns = 0);

inline PredictionSnapshot build_legacy_prediction_snapshot(
    const PlanningMap &map, const Vec3 &station, const PredictionConfig &c,
    int64_t map_revision, const Cancel &cancel) {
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
  size_t observed_free_cells = 0, predicted_cells = 0, checked_cells = 0,
         tolerated_cells = 0;
  // First cell that caused a rejection, for diagnostics.
  Key failed_key{};
  Keys predicted_keys;
  std::optional<PredictionCell> failed_prediction;
  // Earliest expiry over the predicted cells that authorized this envelope.
  int64_t evidence_expires_at_ns = 0;
};

inline ProbeAuthorization authorize_probe_box(
    const MotionSafetyDomain &domain, const PredictionSnapshot &snapshot,
    const MotionSafetyBox &box, const PredictionConfig &c,
    size_t max_cells = 20000, bool collect_predicted_keys = false,
    double evidence_horizon_s = 0., const Keys *tolerated_blind = nullptr) {
  ProbeAuthorization out;
  if (!domain.map) {
    out.reason = "INVALID_PROBE_MAP";
    return out;
  }
  if (!std::isfinite(c.cell_threshold) || c.cell_threshold < 0. ||
      c.cell_threshold > 1. || !std::isfinite(evidence_horizon_s) ||
      evidence_horizon_s < 0.) {
    out.reason = "INVALID_PROBE_THRESHOLD_OR_HORIZON";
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
        // A previously directed-scanned margin-shell blind cell may be
        // tolerated; the caller is responsible for proving it is outside the
        // body/stop/retreat core. Occupied cells were vetoed above.
        if (tolerated_blind && tolerated_blind->count(k)) {
          ++out.tolerated_cells;
          continue;
        }
        if (snapshot.model == PredictionModel::RayKernel &&
            (snapshot.ray_epoch != domain.epoch || snapshot.resolution != resolution)) {
          out.reason = "UNPREDICTED_PROBE_ENVELOPE";
          out.failed_key = k;
          return out;
        }
        const auto cell = snapshot.query_cell(k);
        if (!cell) {
          out.reason = "UNPREDICTED_PROBE_ENVELOPE";
          out.failed_key = k;
          return out;
        }
        // Relaxed connectivity (stage4-r27): its own free ray evidence plus a
        // below-threshold bound is accepted; the connectivity search is skipped
        // because failure cells sit in unknown pockets with no free corridor.
        if (!cell->connected_to_observed_free &&
            !(c.allow_disconnected_free_evidence && cell->free_evidence > 0.)) {
          out.reason = "DISCONNECTED_PROBE_ENVELOPE";
          out.failed_key = k;
          out.failed_prediction = cell;
          return out;
        }
        if (cell->obstacle_probability > c.cell_threshold) {
          out.reason = "PREDICTED_OBSTACLE_PROBE_ENVELOPE";
          out.failed_key = k;
          out.failed_prediction = cell;
          return out;
        }
        if (snapshot.model == PredictionModel::RayKernel &&
            (cell->valid_until_ns <= snapshot.evaluated_at_ns ||
             double(cell->valid_until_ns - snapshot.evaluated_at_ns) * 1e-9 <
                 evidence_horizon_s)) {
          out.reason = "RAY_PROBE_EVIDENCE_EXPIRES_BEFORE_STOP";
          out.failed_key = k;
          out.failed_prediction = cell;
          return out;
        }
        if (collect_predicted_keys)
          out.predicted_keys.insert(k);
        if (cell->valid_until_ns > 0 &&
            (out.evidence_expires_at_ns == 0 ||
             cell->valid_until_ns < out.evidence_expires_at_ns))
          out.evidence_expires_at_ns = cell->valid_until_ns;
        ++out.predicted_cells;
      }
  out.authorized = true;
  return out;
}

} // namespace powerplant
