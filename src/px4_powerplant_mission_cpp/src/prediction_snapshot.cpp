#include "px4_powerplant_mission_cpp/prediction_snapshot.hpp"

#include "px4_powerplant_mission_cpp/ray_evidence.hpp"
#include "px4_powerplant_mission_cpp/raycast.hpp"
#include <boost/math/distributions/beta.hpp>
#include <iterator>
#include <deque>
#include <chrono>

namespace powerplant {
namespace {
constexpr double epsilon = 1e-9;

Vec3 lower_corner(const Key &k, double resolution) {
  return Vec3(double(k[0]), double(k[1]), double(k[2])) * resolution;
}

// Clip a finite segment's parameter interval against a box. A parallel ray
// on the high face does not pass through the half-open voxel.
std::optional<std::pair<double, double>> clip_segment(
    const Vec3 &start, const Vec3 &delta, const Vec3 &low, const Vec3 &high,
    bool half_open) {
  double enter = 0., exit = 1.;
  for (int axis = 0; axis < 3; ++axis) {
    if (std::abs(delta[axis]) <= epsilon) {
      if (start[axis] < low[axis] || start[axis] > high[axis] ||
          (half_open && start[axis] == high[axis]))
        return {};
      continue;
    }
    const double a = (low[axis] - start[axis]) / delta[axis];
    const double b = (high[axis] - start[axis]) / delta[axis];
    enter = std::max(enter, std::min(a, b));
    exit = std::min(exit, std::max(a, b));
    if (exit <= enter)
      return {};
  }
  return std::pair{enter, exit};
}

double compact_kernel(double distance, double bandwidth) {
  const double scaled = distance / bandwidth;
  if (scaled >= 1.)
    return 0.;
  const double taper = 1. - scaled;
  return taper * taper * (1. + 2. * scaled);
}

double surface_weight(SurfaceClass surface) {
  if (surface == SurfaceClass::strong)
    return 1.;
  return surface == SurfaceClass::ambiguous ? .65 : .35;
}

bool valid_kernel_config(const PredictionConfig &config) {
  return std::isfinite(config.evidence_range_m) && config.evidence_range_m > 0. &&
         std::isfinite(config.age_decay_s) && config.age_decay_s > 0. &&
         config.age_decay_s <= double(std::numeric_limits<int64_t>::max() / 1000000000LL) &&
         std::isfinite(config.kernel_free_bandwidth_m) && config.kernel_free_bandwidth_m > 0. &&
         std::isfinite(config.kernel_occupied_bandwidth_m) && config.kernel_occupied_bandwidth_m > 0. &&
         std::isfinite(config.kernel_confidence) && config.kernel_confidence > .5 &&
         config.kernel_confidence < 1. &&
         std::isfinite(config.probability_margin) && config.probability_margin >= 0. &&
         config.probability_margin <= 1. && std::isfinite(config.kernel_min_parallax_rad) &&
         config.kernel_min_parallax_rad > 0. && config.kernel_min_parallax_rad <= pi &&
         std::isfinite(config.kernel_view_weight) && config.kernel_view_weight > 0. &&
         std::isfinite(config.kernel_frame_weight) && config.kernel_frame_weight >= 0. &&
         config.kernel_frame_cap <= 64 &&
         std::isfinite(config.kernel_frame_interval_s) && config.kernel_frame_interval_s >= 0. &&
         config.lidar_vertical_voxels >= 0 && config.lidar_vertical_voxels <= 4 &&
         std::isfinite(config.lidar_vertical_weight) && config.lidar_vertical_weight > 0. &&
         config.lidar_vertical_weight <= 1. &&
         (!config.safe_region || config.safe_region->valid());
}

// Distinct acquisition frames, greedily separated by at least the interval.
size_t distinct_frames(std::vector<int64_t> &stamps, int64_t interval_ns) {
  if (stamps.empty())
    return 0;
  std::sort(stamps.begin(), stamps.end());
  size_t frames = 1;
  int64_t last = stamps.front();
  for (const int64_t stamp : stamps)
    if (stamp - last >= std::max<int64_t>(interval_ns, 1)) {
      ++frames;
      last = stamp;
    }
  return frames;
}

struct IndexedRay {
  size_t source_index = 0;
  Vec3 begin = Vec3::Zero(), end = Vec3::Zero();
  Vec3 plane_normal = Vec3::Zero();
  std::vector<double> free_anchors_m;
  bool has_free = false, has_hit = false;
};

struct Vote {
  double weight = 0.;
  size_t index = 0;
  double observed_free_distance_m = inf;
};

struct ViewEvidence {
  Vec3 origin;
  MappingSource source = MappingSource::depth;
  Vote occupied, free;
  std::vector<int64_t> occupied_stamps, free_stamps;
};

bool independent_view(const Vec3 &point, const Vec3 &origin,
                      const Vec3 &other, double baseline, double parallax_cos) {
  if ((origin - other).squaredNorm() < baseline * baseline)
    return false;
  const Vec3 a = origin - point, b = other - point;
  const double norm_product = a.norm() * b.norm();
  return norm_product > epsilon && a.dot(b) <= norm_product * parallax_cos;
}
} // namespace

class RayKernelIndex {
public:
  RayKernelIndex(const PlanningMap &map, const Bounds &bounds,
                 const PredictionConfig &config,
                 std::shared_ptr<const SensorRaySnapshot> snapshot,
                 int64_t now, const Cancel &cancel)
      : resolution_(map.resolution),
        brick_m_(std::max({map.resolution * 4., config.kernel_free_bandwidth_m,
                          config.kernel_occupied_bandwidth_m})),
        config_(config), snapshot_(std::move(snapshot)), now_(now),
        max_age_ns_(static_cast<int64_t>(config.age_decay_s * 1e9)),
        parallax_cos_(std::cos(config.kernel_min_parallax_rad)) {
    const double support = std::max(config.kernel_free_bandwidth_m,
                                    config.kernel_occupied_bandwidth_m);
    const Vec3 low = lower_corner(bounds[0], resolution_) - Vec3::Constant(support);
    const Vec3 high = lower_corner(bounds[1], resolution_) +
                      Vec3::Constant(resolution_ + support);
    const Bounds support_bounds{key(low, resolution_), key(high, resolution_)};
    for (const auto &k : map.occupied)
      if (inside(k, support_bounds))
        occupied_.insert(k);
    for (const auto &k : map.free)
      if (inside(k, bounds))
        free_.insert(k);
    if (config.safe_region && config.safe_region->valid())
      safe_region_ = config.safe_region;

    for (size_t i = 0; i < snapshot_->rays.size(); ++i) {
      if ((i & 0xff) == 0)
        check_cancel(cancel);
      const auto &ray = snapshot_->rays[i];
      if (ray.stamp_ns <= 0 || ray.stamp_ns > snapshot_->stamp_ns ||
          now_ - ray.stamp_ns >= max_age_ns_ || !ray.origin.allFinite() ||
          !ray.endpoint.allFinite())
        continue;
      IndexedRay entry;
      entry.source_index = i;
      if (ray.source == MappingSource::lidar) {
        const double norm = ray.plane_normal.norm();
        if (!std::isfinite(norm) || norm < epsilon)
          continue;
        entry.plane_normal = ray.plane_normal / norm;
      } else if (ray.source != MappingSource::depth) {
        continue;
      }
      entry.has_hit = ray.has_hit && (ray.endpoint.array() >= low.array()).all() &&
                      (ray.endpoint.array() <= high.array()).all();
      if (ray.has_free && ray.free_begin.allFinite() && ray.free_end.allFinite())
        index_free(ray, map, low, high, entry);
      if (!entry.has_free && !entry.has_hit)
        continue;
      const size_t index = rays_.size();
      if (entry.has_free)
        walk_ray_positive(entry.begin, entry.end, brick_m_,
                          [&](const Key &k, long double, long double) {
          bricks_[k].push_back(index);
        });
      if (entry.has_hit)
        bricks_[key(ray.endpoint, brick_m_)].push_back(index);
      rays_.push_back(std::move(entry));
    }
  }

  std::optional<PredictionCell> query(const Key &k) const;

  // Declared safe-region prior (ADR-0005 revision 4): a whole cell inside
  // the region that is not observed occupied carries declared free evidence.
  bool declared_free(const Key &k) const {
    if (!safe_region_ || occupied_.count(k))
      return false;
    const Vec3 low = lower_corner(k, resolution_);
    return safe_region_->contains(low, low + Vec3::Constant(resolution_));
  }
  bool observed_free(const Key &k) const { return free_.count(k) > 0 || declared_free(k); }
  bool observed_occupied(const Key &k) const { return occupied_.count(k) > 0; }
  const std::optional<DeclaredSafeRegion> &safe_region() const { return safe_region_; }

private:
  bool occupied_neighbour(const Key &k) const {
    for (int x = -1; x <= 1; ++x)
      for (int y = -1; y <= 1; ++y)
        for (int z = -1; z <= 1; ++z)
          if (occupied_.count(add(k, Key{x, y, z})))
            return true;
    return false;
  }
  void index_free(const SensorRay &ray, const PlanningMap &map, const Vec3 &low,
                  const Vec3 &high, IndexedRay &entry) const {
    const Vec3 delta = ray.free_end - ray.free_begin;
    const double raw_length = delta.norm();
    if (!std::isfinite(raw_length) || raw_length < epsilon)
      return;
    const auto clipped = clip_segment(ray.free_begin, delta, low, high, false);
    if (!clipped)
      return;
    entry.begin = ray.free_begin + clipped->first * delta;
    const Vec3 segment = (clipped->second - clipped->first) * delta;
    entry.end = entry.begin + segment;
    const double length = segment.norm();
    if (length < epsilon)
      return;
    double stop = 1.;
    walk_ray_positive(entry.begin, entry.end, resolution_,
                      [&](const Key &k, long double enter, long double exit) {
      if (stop < 1.)
        return;
      if (map.occupied.count(k))
        stop = double(enter);
      else if (map.free.count(k) || declared_free(k))
        entry.free_anchors_m.push_back(double((enter + exit) * .5L) * length);
    });
    entry.end = entry.begin + stop * segment;
    entry.has_free = stop * length > epsilon;
  }

  bool plane_intersects_voxel(const IndexedRay &entry, const SensorRay &ray,
                             const Vec3 &voxel_center, const Key &query) const {
    const Vec3 &normal = entry.plane_normal;
    if (normal.head<2>().squaredNorm() <= epsilon * epsilon)
      return query[2] == std::floor(ray.origin.z() / resolution_);
    // A tilted beam retains its acquisition plane. Kernel width never extends
    // free evidence along the normal into the cells above or below that plane.
    const double half_support = resolution_ * .5 * normal.lpNorm<1>();
    return std::abs((voxel_center - ray.origin).dot(normal)) < half_support - epsilon;
  }

  bool free_bridge_is_clear(const Vec3 &start, const Vec3 &end) const {
    bool occupied = false;
    walk_ray_positive(start, end, resolution_, [&](const Key &k, long double, long double) {
      occupied |= occupied_.count(k) != 0;
    });
    return !occupied;
  }

  double resolution_, brick_m_;
  PredictionConfig config_;
  std::shared_ptr<const SensorRaySnapshot> snapshot_;
  int64_t now_, max_age_ns_;
  double parallax_cos_;
  Keys occupied_, free_;
  std::optional<DeclaredSafeRegion> safe_region_;
  std::vector<IndexedRay> rays_;
  KeyMap<std::vector<size_t>> bricks_;
};

std::optional<PredictionCell> RayKernelIndex::query(const Key &k) const {
  if (occupied_.count(k) || observed_free(k))
    return {};
  const Vec3 point = center(k, resolution_);
  const Vec3 low = lower_corner(k, resolution_), high = low + Vec3::Constant(resolution_);
  const Key bucket = key(point, brick_m_);
  std::vector<size_t> candidates;
  for (int x = -1; x <= 1; ++x)
    for (int y = -1; y <= 1; ++y)
      for (int z = -1; z <= 1; ++z) {
        auto entry = bricks_.find(add(bucket, Key{x, y, z}));
        if (entry != bricks_.end())
          candidates.insert(candidates.end(), entry->second.begin(), entry->second.end());
      }
  std::sort(candidates.begin(), candidates.end());
  candidates.erase(std::unique(candidates.begin(), candidates.end()), candidates.end());

  PredictionCell cell;
  std::vector<ViewEvidence> views;
  int64_t newest_stamp = 0, newest_diagnostic_stamp = 0;
  double strongest_vote = 0., nearest_diagnostic_gap = inf;
  bool diagnostic_is_edge = false;
  const auto set_source = [&](size_t index) {
    const auto &ray = snapshot_->rays[index];
    cell.source_ray_index = index;
    cell.source_origin = ray.origin;
    cell.source_endpoint = ray.endpoint;
    cell.source_sensor = ray.source;
    cell.source_stamp_ns = ray.stamp_ns;
  };
  const auto record_diagnostic = [&](const IndexedRay &entry, double gap) {
    const auto &ray = snapshot_->rays[entry.source_index];
    newest_diagnostic_stamp = std::max(newest_diagnostic_stamp, ray.stamp_ns);
    if ((ray.depth_edge && !diagnostic_is_edge) ||
        (ray.depth_edge == diagnostic_is_edge && gap < nearest_diagnostic_gap)) {
      diagnostic_is_edge = ray.depth_edge;
      nearest_diagnostic_gap = gap;
      set_source(entry.source_index);
    }
  };
  for (const size_t candidate : candidates) {
    const auto &entry = rays_[candidate];
    const auto &ray = snapshot_->rays[entry.source_index];
    const bool lidar = ray.source == MappingSource::lidar;
    const bool endpoint_cell = entry.has_hit && key(ray.endpoint, resolution_) == k;
    bool vertical = false;
    if (lidar && !endpoint_cell && !plane_intersects_voxel(entry, ray, point, k)) {
      if (entry.has_free) {
        const Vec3 delta = entry.end - entry.begin;
        const double plane_offset = (point - ray.origin).dot(entry.plane_normal);
        const Vec3 projected = point - plane_offset * entry.plane_normal;
        const double fraction = (projected - entry.begin).dot(delta) / delta.squaredNorm();
        if (fraction >= 0. && fraction < 1. &&
            (projected - entry.begin - fraction * delta).norm() < config_.kernel_free_bandwidth_m) {
          const double half_support = resolution_ * .5 * entry.plane_normal.lpNorm<1>();
          const double height_gap = std::max(0., std::abs(plane_offset) - half_support);
          if (height_gap < cell.lidar_height_gap_m) {
            cell.lidar_height_gap_m = height_gap;
            cell.lidar_source_origin = ray.origin;
          }
          record_diagnostic(entry, height_gap);
          // Revision 4: bounded, down-weighted extrapolation off the scan
          // plane. Any observed occupied neighbour truncates it.
          const bool level = entry.plane_normal.head<2>().squaredNorm() <= epsilon * epsilon;
          const bool within = level
              ? std::abs(k[2] - int(std::floor(ray.origin.z() / resolution_))) <=
                    config_.lidar_vertical_voxels
              : height_gap <= config_.lidar_vertical_voxels * resolution_ + epsilon;
          vertical = config_.lidar_vertical_voxels > 0 && within && !occupied_neighbour(k);
        }
      }
      if (!vertical)
        continue;
    }

    const double hit_distance = (ray.endpoint - point).norm();
    const double occupied_weight = entry.has_hit
        ? (endpoint_cell ? 1. : compact_kernel(hit_distance, config_.kernel_occupied_bandwidth_m)) *
              surface_weight(ray.surface)
        : 0.;
    double free_weight = 0., anchor_distance = inf;
    if (entry.has_free && !endpoint_cell) {
      const Vec3 query = lidar ? Vec3(point - entry.plane_normal *
                                        (point - ray.origin).dot(entry.plane_normal)) : point;
      const Vec3 delta = entry.end - entry.begin;
      const double projection = (query - entry.begin).dot(delta) / delta.squaredNorm();
      const Vec3 nearest = entry.begin + std::clamp(projection, 0., 1.) * delta;
      const double gap = (nearest - query).norm();
      if (gap < config_.kernel_free_bandwidth_m) {
        cell.nearest_ray_gap_m = std::min(cell.nearest_ray_gap_m, gap);
        if (ray.lateral_gap_m > 0.)
          cell.sampling_gap_m = std::min(cell.sampling_gap_m, ray.lateral_gap_m);
        cell.depth_edge |= ray.depth_edge;
        cell.depth_jump_m = std::max(cell.depth_jump_m, ray.depth_jump_m);
        record_diagnostic(entry, gap);
      }
      const bool direct = bool(clip_segment(entry.begin, delta, low, high, true));
      const Vec3 raw_beam = ray.endpoint - ray.origin;
      const double raw_length = raw_beam.norm();
      const double axial_m = raw_length > epsilon ?
          (query - ray.origin).dot(raw_beam) / raw_length : 0.;
      // Depth support is bounded by actual image discontinuities.
      const bool lateral_support = lidar ||
          (!ray.depth_edge && gap <= axial_m * ray.free_support_slope);
      const bool lidar_at_cell_height = !lidar || vertical ||
                                        key(nearest, resolution_)[2] == k[2];
      if (projection >= 0. && projection < 1. && lidar_at_cell_height &&
          (direct || lateral_support) &&
          free_bridge_is_clear(nearest, point)) {
        free_weight = compact_kernel(gap, config_.kernel_free_bandwidth_m) *
                      (vertical ? config_.lidar_vertical_weight : 1.);
        cell.lidar_vertical_extrapolated |= vertical && free_weight > 0.;
        const double along = std::clamp(projection, 0., 1.) * delta.norm();
        const auto anchor = std::lower_bound(entry.free_anchors_m.begin(),
                                            entry.free_anchors_m.end(), along);
        if (anchor != entry.free_anchors_m.end())
          anchor_distance = *anchor - along;
        if (anchor != entry.free_anchors_m.begin())
          anchor_distance = std::min(anchor_distance, along - *std::prev(anchor));
      }
    }
    if (occupied_weight > 0.) {
      cell.nearest_occupied_m = std::min(cell.nearest_occupied_m, hit_distance);
      cell.depth_edge |= ray.depth_edge;
      cell.depth_jump_m = std::max(cell.depth_jump_m, ray.depth_jump_m);
      record_diagnostic(entry, hit_distance);
    }
    if (free_weight > 0.)
      cell.nearest_free_m = std::min(cell.nearest_free_m, anchor_distance);
    if (std::max(occupied_weight, free_weight) <= 0.)
      continue;

    // Both baseline and parallax are required. Repeated rays from any sensor
    // at one viewpoint supply the strongest vote for each label per query.
    // Revision 4 optionally keeps lidar and depth as separate views.
    const bool cross = config_.kernel_cross_sensor_views;
    auto view = std::find_if(views.begin(), views.end(), [&](const ViewEvidence &other) {
      return (!cross || other.source == ray.source) &&
             !independent_view(point, ray.origin, other.origin, resolution_, parallax_cos_);
    });
    if (view == views.end())
      view = views.insert(views.end(), ViewEvidence{ray.origin, ray.source, {}, {}, {}, {}});
    const auto set_vote = [&](Vote &vote, double weight, double distance) {
      const int64_t earlier = snapshot_->rays[vote.index].stamp_ns;
      if (weight > vote.weight ||
          (weight > 0. && weight == vote.weight && ray.stamp_ns > earlier))
        vote = {weight, entry.source_index, distance};
    };
    set_vote(view->occupied, occupied_weight, inf);
    set_vote(view->free, free_weight, anchor_distance);
    if (config_.kernel_frame_weight > 0. && config_.kernel_frame_cap > 0) {
      if (occupied_weight > 0.)
        view->occupied_stamps.push_back(ray.stamp_ns);
      if (free_weight > 0.)
        view->free_stamps.push_back(ray.stamp_ns);
    }
  }

  const int64_t frame_interval_ns =
      static_cast<int64_t>(config_.kernel_frame_interval_s * 1e9);
  for (auto &view : views) {
    const auto record = [&](const Vote &vote, double effective) {
      if (effective <= 0.)
        return;
      const auto &ray = snapshot_->rays[vote.index];
      const int64_t expiry =
          ray.stamp_ns > std::numeric_limits<int64_t>::max() - max_age_ns_
              ? std::numeric_limits<int64_t>::max() : ray.stamp_ns + max_age_ns_;
      cell.valid_until_ns = cell.valid_until_ns ? std::min(cell.valid_until_ns, expiry)
                                                : expiry;
      newest_stamp = std::max(newest_stamp, ray.stamp_ns);
      if (effective > strongest_vote) {
        strongest_vote = effective;
        set_source(vote.index);
      }
    };
    // Same-view time accumulation: additional distinct frames add a bounded
    // fraction of the view's pseudo-count. Occupied accumulates the same way
    // so repeated returns are never weaker than repeated free rays.
    const auto extra = [&](std::vector<int64_t> &stamps) {
      const size_t frames = distinct_frames(stamps, frame_interval_ns);
      return frames > 1 ? double(std::min(frames - 1, config_.kernel_frame_cap)) : 0.;
    };
    const double occupied_frames = extra(view.occupied_stamps);
    const double free_frames = extra(view.free_stamps);
    const double occupied = view.occupied.weight *
        (1. + config_.kernel_frame_weight * occupied_frames);
    const double free = std::min(view.free.weight, 1. - view.occupied.weight) *
        (1. + config_.kernel_frame_weight * free_frames);
    cell.free_frames += view.free.weight > 0. ? size_t(free_frames) + 1 : 0;
    cell.occupied_evidence += occupied * config_.kernel_view_weight;
    cell.free_evidence += free * config_.kernel_view_weight;
    if (free > 0. && view.free.observed_free_distance_m <= config_.evidence_range_m)
      cell.connected_to_observed_free = true;
    record(view.occupied, view.occupied.weight);
    record(view.free, free);
  }
  if (!newest_stamp) {
    if (!newest_diagnostic_stamp)
      return {};
    cell.newest_observation_age_s = double(now_ - newest_diagnostic_stamp) * 1e-9;
    return cell;
  }
  cell.independent_views = views.size();
  cell.newest_observation_age_s = double(now_ - newest_stamp) * 1e-9;
  const boost::math::beta_distribution<double> posterior(
      1. + cell.occupied_evidence, 1. + cell.free_evidence);
  cell.obstacle_probability = std::min(1., boost::math::quantile(
      posterior, config_.kernel_confidence) + config_.probability_margin);
  return cell;
}

std::optional<PredictionCell> PredictionSnapshot::query_cell(const Key &k) const {
  if (const auto *cached = find_cell(k))
    return *cached;
  return ray_index && inside(k, bounds) ? ray_index->query(k) : std::nullopt;
}

PredictionSnapshot PredictionSnapshot::materialize(const Keys &keys,
                                                    const Cancel &cancel) const {
  PredictionSnapshot frozen;
  frozen.map_revision = map_revision;
  frozen.ray_revision = ray_revision;
  frozen.ray_epoch = ray_epoch;
  frozen.evaluated_at_ns = evaluated_at_ns;
  frozen.model = model;
  frozen.resolution = resolution;
  frozen.bounds = bounds;
  frozen.observed_free = observed_free;
  frozen.observed_occupied = observed_occupied;
  frozen.cell_threshold = cell_threshold;
  frozen.connected_cells = connected_cells;
  frozen.cells.reserve(keys.size());
  size_t checked = 0;
  for (const auto &k : keys) {
    if ((checked++ & 0xff) == 0)
      check_cancel(cancel);
    if (const auto cell = query_cell(k))
      frozen.cells.emplace(k, *cell);
  }
  if (model == PredictionModel::RayKernel && ray_index && frozen.cell_threshold > 0.) {
    // Reverse search from each predicted-free target toward observed free
    // (or declared-free) through cells whose own kernel bound is below the
    // threshold. Queries are memoized and the whole search is time-bounded;
    // anything not reached stays conservatively unconnected. Every cell on the
    // path is itself kernel-evaluated, so no prediction vouches for another
    // without its own measured ray support.
    const std::array<std::array<int, 3>, 6> moves{{{1, 0, 0},  {-1, 0, 0},
                                                    {0, 1, 0},  {0, -1, 0},
                                                    {0, 0, 1},  {0, 0, -1}}};
    KeyMap<bool> passable; // predicted-free (true) / blocked (false) memo
    Keys connected;
    const auto deadline = std::chrono::steady_clock::now() +
                          std::chrono::milliseconds(250);
    const auto predicted_free = [&](const Key &k) {
      if (!inside(k, bounds) || ray_index->observed_occupied(k))
        return false;
      if (connected.count(k))
        return true;
      const auto memo = passable.find(k);
      if (memo != passable.end())
        return memo->second;
      bool ok = false;
      if (const auto found = frozen.cells.find(k); found != frozen.cells.end())
        ok = found->second.obstacle_probability <= frozen.cell_threshold;
      else if (const auto cell = ray_index->query(k))
        ok = cell->obstacle_probability <= frozen.cell_threshold;
      passable.emplace(k, ok);
      return ok;
    };
    constexpr size_t per_target_visits = 1024;
    for (auto &[target, target_cell] : frozen.cells) {
      if (std::chrono::steady_clock::now() >= deadline)
        break;
      if (target_cell.obstacle_probability > frozen.cell_threshold)
        continue;
      if (connected.count(target)) {
        target_cell.connected_to_observed_free = true;
        continue;
      }
      KeyMap<Key> parent;
      std::deque<Key> queue{target};
      parent.emplace(target, target);
      std::optional<Key> reached;
      while (!queue.empty() && parent.size() < per_target_visits && !reached) {
        const Key k = queue.front();
        queue.pop_front();
        for (const auto &m : moves) {
          const Key n{k[0] + m[0], k[1] + m[1], k[2] + m[2]};
          if (parent.count(n))
            continue;
          if (ray_index->observed_free(n) || connected.count(n)) {
            reached = k;
            break;
          }
          if (!predicted_free(n))
            continue;
          parent.emplace(n, k);
          queue.push_back(n);
        }
        if ((parent.size() & 0x3f) == 0)
          check_cancel(cancel);
      }
      if (!reached)
        continue;
      for (Key k = *reached;; k = parent.at(k)) {
        connected.insert(k);
        if (k == target)
          break;
      }
      target_cell.connected_to_observed_free = true;
    }
    for (auto &[k, cell] : frozen.cells)
      if (connected.count(k) && cell.obstacle_probability <= frozen.cell_threshold)
        cell.connected_to_observed_free = true;
    frozen.connected_cells = std::move(connected);
  }
  if (!frozen.connected_cells.empty()) {
    for (auto &[k, cell] : frozen.cells)
      if (frozen.connected_cells.count(k) &&
          (model != PredictionModel::RayKernel ||
           cell.obstacle_probability <= frozen.cell_threshold))
        cell.connected_to_observed_free = true;
  }
  return frozen;
}

PredictionSnapshot build_prediction_snapshot(
    const PlanningMap &map, const Vec3 &station, const PredictionConfig &config,
    int64_t map_revision, const Cancel &cancel,
    std::shared_ptr<const SensorRaySnapshot> rays, int64_t evaluation_stamp_ns) {
  if (config.model == PredictionModel::LegacyDistance)
    return build_legacy_prediction_snapshot(map, station, config, map_revision, cancel);

  PredictionSnapshot result;
  result.model = PredictionModel::RayKernel;
  result.map_revision = map_revision;
  result.resolution = map.resolution;
  result.cell_threshold = config.cell_threshold;
  if (!station.allFinite() || !std::isfinite(map.resolution) ||
      map.resolution <= 0. || !std::isfinite(config.window_m) || config.window_m <= 0.)
    return result;
  const Vec3 half = Vec3::Constant(config.window_m);
  result.bounds = {key(station - half, map.resolution), key(station + half, map.resolution)};
  const auto count_local = [&](const Keys &cells) {
    return size_t(std::count_if(cells.begin(), cells.end(),
                                [&](const Key &k) { return inside(k, result.bounds); }));
  };
  result.observed_free = count_local(map.free);
  result.observed_occupied = count_local(map.occupied);
  if (!rays || rays->stamp_ns <= 0 || !valid_kernel_config(config))
    return result;
  result.ray_revision = rays->revision;
  result.ray_epoch = rays->epoch;
  result.evaluated_at_ns = evaluation_stamp_ns ? evaluation_stamp_ns : rays->stamp_ns;
  if (result.evaluated_at_ns < rays->stamp_ns)
    return result;
  result.ray_index = std::make_shared<const RayKernelIndex>(
      map, result.bounds, config, std::move(rays), result.evaluated_at_ns, cancel);
  // Connectivity is resolved per materialized target in materialize(): a
  // bounded reverse search from each predicted-free target toward observed
  // or declared free. The former forward full-window flood spent its budget
  // around the observed free volume and never reached the failed cells.
  return result;
}
} // namespace powerplant
