#include "px4_powerplant_mission_cpp/core.hpp"
#include "px4_powerplant_mission_cpp/raycast.hpp"

namespace powerplant {
void VoxelEvidenceConfig::validate() const {
  if (!std::isfinite(half_life_s) || half_life_s <= 0 ||
      !std::isfinite(confirmation_log_odds) || confirmation_log_odds <= 0 ||
      !std::isfinite(isolated_weight) || isolated_weight <= 0 ||
      !std::isfinite(ambiguous_weight) || ambiguous_weight < isolated_weight ||
      ambiguous_weight > 1 || !std::isfinite(min_vote_interval_s) ||
      min_vote_interval_s <= 0 || !std::isfinite(candidate_ttl_s) ||
      candidate_ttl_s <= min_vote_interval_s || max_candidates == 0)
    throw std::invalid_argument("invalid voxel temporal evidence configuration");
}

void VoxelGrid::expire_candidates(int64_t now_ns) {
  if (!evidence.enabled || now_ns <= 0 || now_ns <= expiration_watermark_ns_)
    return;
  expiration_watermark_ns_ = now_ns;
  bool removed_observation = false;
  auto it = candidate_times_.begin();
  while (it != candidate_times_.end() && it->first <= now_ns &&
         double(now_ns - it->first) * 1e-9 >= evidence.candidate_ttl_s) {
    removed_observation |= !cells.count(it->second);
    candidates_.erase(it->second);
    it = candidate_times_.erase(it);
  }
  if (removed_observation)
    ++revision;
}

void VoxelGrid::touch_candidate(const Key &k, Candidate &c, int64_t stamp) {
  if (c.updated_ns == stamp)
    return;
  if (c.updated_ns)
    candidate_times_.erase({c.updated_ns, k});
  candidate_times_.emplace(stamp, k);
  c.updated_ns = stamp;
}

void VoxelGrid::erase_candidate(const Key &k, const Candidate &c) {
  candidate_times_.erase({c.updated_ns, k});
  candidates_.erase(k);
}

bool VoxelGrid::independent_view(Candidate &c, const Key &k, MappingSource source,
                                 const std::optional<Vec3> &origin, int64_t stamp) const {
  auto recent = [&](int64_t t) {
    return t > 0 && stamp >= t && double(stamp - t) * 1e-9 < evidence.candidate_ttl_s;
  };
  // An optional point cloud may originate from the very same depth camera.
  // Only the distinct physical depth and laser streams certify independence.
  bool independent = false;
  if (source == MappingSource::depth) {
    independent = recent(c.lidar_ns);
    c.depth_ns = stamp;
  } else if (source == MappingSource::lidar) {
    independent = recent(c.depth_ns);
    c.lidar_ns = stamp;
  }
  if (!origin)
    return independent;
  if (!c.reference_origin || !recent(c.reference_ns)) {
    c.reference_origin = origin;
    c.reference_ns = stamp;
    return independent;
  }
  // A yaw change in place sees the same ray. Require both a voxel of baseline
  // and at least ten degrees of parallax about this candidate's fixed center.
  const Vec3 target = center(k, resolution);
  const Vec3 earlier = *c.reference_origin - target;
  const Vec3 current = *origin - target;
  const double norms = earlier.norm() * current.norm();
  constexpr double cos_ten_degrees = .984807753012208;
  return independent || ((*origin - *c.reference_origin).squaredNorm() >= resolution * resolution &&
                         norms > 1e-12 && earlier.dot(current) <= cos_ten_degrees * norms);
}

bool VoxelGrid::apply_filtered_endpoint(const Key &k, SurfaceClass surface,
                                        int64_t stamp, MappingSource source,
                                        const std::optional<Vec3> &origin,
                                        VoxelFusionResult &result) {
  const auto last = last_evidence_.find(k);
  if (last != last_evidence_.end() && stamp < last->second.stamp_ns)
    return false;
  const double weight = surface == SurfaceClass::strong ? 1. :
      (surface == SurfaceClass::ambiguous ? evidence.ambiguous_weight : evidence.isolated_weight);
  const double vote = hit * weight;
  const auto cell = cells.find(k);
  auto it = candidates_.find(k);
  if (it != candidates_.end() && stamp < it->second.updated_ns)
    return false;
  if (surface == SurfaceClass::strong || (cell != cells.end() && cell->second >= occupied_threshold)) {
    if (last != last_evidence_.end() && last->second.stamp_ns == stamp &&
        last->second.endpoint && it == candidates_.end())
      return false;
    if (it != candidates_.end())
      erase_candidate(k, it->second);
    update(k, vote);
    last_evidence_[k] = {stamp, true};
    result.occupied_hits += cells.at(k) >= occupied_threshold;
    result.reliable_hits += surface == SurfaceClass::strong;
    return true;
  }
  bool changed = false;
  if (cell != cells.end()) {
    // A new range return revokes a previously clear endpoint immediately.
    // Only a subsequent unobstructed ray can make it traversable again.
    if (cell->second <= free_threshold) {
      cell->second = (free_threshold + occupied_threshold) * .5;
      changed = true;
    }
    last_evidence_[k] = {stamp, true};
  }
  if (it == candidates_.end()) {
    if (candidates_.size() >= evidence.max_candidates) {
      ++result.tentative_hits;
      ++result.candidate_limit_drops;
      return changed;
    }
    it = candidates_.emplace(k, Candidate{}).first;
    changed |= cell == cells.end(); // New uncertain row in the observed snapshot.
  }
  auto &c = it->second;
  const double dt = double(stamp - c.updated_ns) * 1e-9;
  if (c.updated_ns && dt >= evidence.candidate_ttl_s) {
    candidate_times_.erase({c.updated_ns, k});
    c = {};
  }
  if (c.updated_ns && dt > 0)
    c.log_odds *= std::exp2(-dt / evidence.half_life_s);
  touch_candidate(k, c, stamp);
  if (!evidence.temporal_confirmation) {
    ++result.tentative_hits;
    return changed;
  }

  const double since_vote = double(stamp - c.last_vote_ns) * 1e-9;
  if (!c.last_vote_ns || since_vote >= evidence.min_vote_interval_s) {
    c.log_odds += vote;
    c.last_vote = vote;
    c.last_vote_ns = stamp;
  } else if (vote > c.last_vote) {
    // Correlated views inside one interval contribute the strongest vote,
    // including a better classification that arrives from a second source.
    c.log_odds += (vote - c.last_vote) * std::exp2(-since_vote / evidence.half_life_s);
    c.last_vote = vote;
  }
  const double threshold = std::max(evidence.confirmation_log_odds, occupied_threshold);
  if (!independent_view(c, k, source, origin, stamp))
    c.log_odds = std::min(c.log_odds, std::nextafter(threshold, 0.));
  if (c.log_odds < threshold) {
    ++result.tentative_hits;
    return changed;
  }
  const double confirmed = std::clamp(c.log_odds, minimum, maximum);
  update(k, cell == cells.end() ? confirmed : confirmed - cell->second);
  last_evidence_[k] = {stamp, true};
  erase_candidate(k, c);
  ++result.occupied_hits;
  ++result.reliable_hits;
  return true;
}

bool VoxelGrid::apply_filtered_miss(const Key &k, int64_t stamp) {
  const auto last = last_evidence_.find(k);
  if (last != last_evidence_.end() && stamp <= last->second.stamp_ns)
    return false;
  auto it = candidates_.find(k);
  if (it != candidates_.end()) {
    auto &c = it->second;
    if (stamp <= c.updated_ns)
      return false;
    const double dt = double(stamp - c.updated_ns) * 1e-9;
    c.log_odds = c.log_odds * std::exp2(-dt / evidence.half_life_s) + miss;
    if (c.log_odds > 0 && dt < evidence.candidate_ttl_s) {
      touch_candidate(k, c, stamp);
      return true; // Negative evidence, still insufficient to authorize free.
    }
    erase_candidate(k, c);
  }
  update(k, miss);
  last_evidence_[k] = {stamp, false};
  return true;
}

VoxelFusionResult VoxelGrid::fuse_frame(const Path &origins, const Path &endpoints,
                                        const std::vector<SurfaceClass> &classes,
                                        int64_t stamp, MappingSource source,
                                        const std::optional<Vec3> &view_origin) {
  if ((origins.size() > 1 && origins.size() != endpoints.size()) ||
      (!classes.empty() && classes.size() != endpoints.size()) ||
      (evidence.enabled && classes.size() != endpoints.size()) ||
      (view_origin && !view_origin->allFinite()) ||
      !std::isfinite(resolution) || resolution <= 0 || stamp <= 0)
    throw std::invalid_argument("invalid voxel fusion frame");
  VoxelFusionResult result;
  if (evidence.enabled) {
    evidence.validate();
    if (!std::isfinite(hit) || hit <= 0 || !std::isfinite(miss) || miss >= 0 ||
        !std::isfinite(occupied_threshold) || !std::isfinite(free_threshold) ||
        occupied_threshold <= free_threshold || maximum < evidence.confirmation_log_odds ||
        maximum < occupied_threshold || minimum > free_threshold)
      throw std::invalid_argument("invalid voxel log odds for temporal evidence");
    if (expiration_watermark_ns_ > stamp &&
        double(expiration_watermark_ns_ - stamp) * 1e-9 >= evidence.candidate_ttl_s)
      return result;
  }
  // Build the complete batch before changing any cells. Invalid geometry
  // cannot leave a partially fused frame behind.
  struct Stop { SurfaceClass kind; size_t index; };
  KeyMap<Stop> stops;
  KeyMap<bool> free;
  stops.reserve(endpoints.size());
  for (size_t i = 0; i < endpoints.size(); ++i) {
    Vec3 end = endpoints[i];
    if (!end.allFinite())
      continue;
    Vec3 origin;
    if (!origins.empty()) {
      origin = origins.size() == 1 ? origins.front() : origins[i];
      if (!origin.allFinite())
        continue;
    }
    const bool above_ground = ground_filter.accepts_endpoint(end.z());
    bool trusted_prefix = true;
    if (above_ground) {
      const Key end_key = key(end, resolution);
      const SurfaceClass surface = classes.empty() ? SurfaceClass::strong : classes[i];
      auto [it, added] = stops.emplace(end_key, Stop{surface, i});
      if (!added && surface > it->second.kind)
        it->second = {surface, i};
      trusted_prefix = !evidence.enabled || surface == SurfaceClass::strong;
    } else {
      ++result.ground_returns;
    }
    if (!origins.empty() && ground_filter.clip_ray(origin, end))
      walk_ray_positive(origin, end, resolution,
                        [&](const Key &cell, long double, long double) {
                          if (ground_filter.accepts_free_cell(cell[2])) {
                            auto [it, inserted] = free.emplace(cell, trusted_prefix);
                            if (!inserted && trusted_prefix)
                              it->second = true;
                          }
                        });
  }
  for (const auto &[k, trusted] : free) {
    if (stops.count(k))
      continue;
    if (evidence.enabled) {
      if (!apply_filtered_miss(k, stamp))
        continue;
    } else {
      update(k, miss);
    }
    ++result.free_cells;
    result.reliable_free_cells += trusted;
  }
  bool changed = result.free_cells > 0;
  for (const auto &[k, stop] : stops) {
    if (evidence.enabled) {
      std::optional<Vec3> view = view_origin;
      if (!origins.empty())
        view = origins.size() == 1 ? origins.front() : origins[stop.index];
      changed |= apply_filtered_endpoint(k, stop.kind, stamp, source, view, result);
    } else {
      update(k, hit);
      ++result.occupied_hits;
      ++result.reliable_hits;
      changed = true;
    }
  }
  if (changed)
    ++revision;
  return result;
}

void VoxelGrid::update(const Key &k, double delta) {
  auto [it, inserted] = cells.emplace(k, 0);
  if (inserted)
    order.push_back(k);
  it->second = std::clamp(it->second + delta, minimum, maximum);
}
void VoxelGrid::clear() {
  cells.clear();
  order.clear();
  candidates_.clear();
  candidate_times_.clear();
  last_evidence_.clear();
  expiration_watermark_ns_ = 0;
  ++revision;
}
size_t VoxelGrid::insert_points(const Path &points) {
  size_t n = 0;
  for (const auto &p : points)
    if (p.allFinite()) {
      update(key(p, resolution), hit);
      ++n;
    }
  if (n)
    ++revision;
  return n;
}
size_t VoxelGrid::insert_rays(const Path &origins, const Path &points) {
  if (origins.size() != points.size())
    throw std::invalid_argument("ray origin count mismatch");
  if (!std::isfinite(resolution) || resolution <= 0)
    throw std::invalid_argument("voxel resolution must be finite and positive");
  Keys hits, free;
  for (size_t i = 0; i < points.size(); ++i) {
    if (!origins[i].allFinite() || !points[i].allFinite())
      continue;
    const Key hk = key(points[i], resolution);
    hits.insert(hk);
    walk_ray_positive(origins[i], points[i], resolution,
                      [&](const Key &cell, long double, long double) {
                        free.insert(cell);
                      });
  }
  for (const auto &k : free)
    if (!hits.count(k))
      update(k, miss);
  for (const auto &k : hits)
    update(k, hit);
  if (!hits.empty())
    ++revision;
  return hits.size();
}
int VoxelGrid::classify(double log_odds) const {
  return log_odds >= occupied_threshold ? 1 : (log_odds <= free_threshold ? 0 : -1);
}

VoxelSnapshot VoxelGrid::snapshot(size_t limit) const {
  VoxelSnapshot s;
  s.points.reserve(std::min(limit, cells.size() + candidates_.size()));
  auto append = [&](const Key &k, int state) {
    ++s.observed;
    s.occupied += state == 1;
    s.free += state == 0;
    s.uncertain += state == -1;
    if (!s.bounds)
      s.bounds = Bounds{k, k};
    else
      for (int i = 0; i < 3; ++i) {
        (*s.bounds)[0][i] = std::min((*s.bounds)[0][i], k[i]);
        (*s.bounds)[1][i] = std::max((*s.bounds)[1][i], k[i]);
      }
    if (s.points.size() < limit) {
      auto p = center(k, resolution);
      s.points.push_back(
          {float(p.x()), float(p.y()), float(p.z()), float(state)});
    }
  };
  for (const auto &k : order)
    append(k, classify(cells.at(k)));
  // Candidate-only rows follow the permanent map and are deterministic for
  // equal-time measurements. Expiring a row leaves its space unknown.
  for (const auto &[stamp, k] : candidate_times_)
    if (!cells.count(k))
      append(k, -1);
  s.complete = s.observed <= limit;
  return s;
}
Path VoxelGrid::occupied_points(size_t limit) const {
  std::vector<Key> keys;
  for (const auto &k : order)
    if (classify(cells.at(k)) == 1)
      keys.push_back(k);
  Path points;
  if (!limit)
    return points;
  const size_t step = std::max(size_t(1), keys.size() / limit);
  for (size_t i = 0; i < keys.size() && points.size() < limit; i += step)
    points.push_back(center(keys[i], resolution));
  return points;
}
std::optional<Grid2D>
VoxelGrid::project(double zmin, double zmax,
                   std::optional<std::array<double, 4>> bounds,
                   double padding) const {
  Path free, uncertain, occupied;
  const auto append = [&](const Key &k, int state) {
    const auto p = center(k, resolution);
    if (p.z() < zmin || p.z() > zmax)
      return;
    if (state == 1)
      occupied.push_back(p);
    else if (state == 0)
      free.push_back(p);
    else if (evidence.enabled)
      uncertain.push_back(p);
  };
  for (const auto &k : order)
    append(k, classify(cells.at(k)));
  for (const auto &[k, candidate] : candidates_)
    if (!cells.count(k))
      append(k, -1);
  double xmin = inf, ymin = inf, xmax = -inf, ymax = -inf;
  if (bounds) {
    xmin = (*bounds)[0];
    ymin = (*bounds)[1];
    xmax = (*bounds)[2];
    ymax = (*bounds)[3];
  } else {
    if (free.empty() && uncertain.empty() && occupied.empty())
      return {};
    for (auto points : {&free, &uncertain, &occupied})
      for (const auto &p : *points) {
        xmin = std::min(xmin, p.x());
        ymin = std::min(ymin, p.y());
        xmax = std::max(xmax, p.x());
        ymax = std::max(ymax, p.y());
      }
    xmin = std::floor((xmin - padding) / resolution) * resolution;
    ymin = std::floor((ymin - padding) / resolution) * resolution;
    xmax = std::ceil((xmax + padding) / resolution) * resolution;
    ymax = std::ceil((ymax + padding) / resolution) * resolution;
  }
  if (!std::isfinite(xmin) || !std::isfinite(ymin) || !std::isfinite(xmax) ||
      !std::isfinite(ymax) || xmax <= xmin || ymax <= ymin)
    return {};
  Grid2D g;
  g.x = xmin;
  g.y = ymin;
  g.resolution = resolution;
  g.width = std::max(1, int(std::ceil((xmax - xmin) / resolution)));
  g.height = std::max(1, int(std::ceil((ymax - ymin) / resolution)));
  g.data.assign(size_t(g.width) * g.height, -1);
  const auto project_points = [&](const Path &points, int8_t state) {
    for (const auto &p : points) {
      int x = int((p.x() - xmin) / resolution),
          y = int((p.y() - ymin) / resolution);
      if (x >= 0 && x < g.width && y >= 0 && y < g.height)
        g.data[y * g.width + x] = state;
    }
  };
  // A tentative obstacle inside the projection band can make a column
  // unknown, even if a different height in the same column was traversed.
  project_points(free, 0);
  project_points(uncertain, -1);
  project_points(occupied, 100);
  return g;
}
bool PoseHistory::add(const StampedPose &p) {
  bool jumped = !samples.empty() && p.stamp < samples.back().stamp - 250000000;
  if (jumped)
    samples.clear();
  auto it =
      std::lower_bound(samples.begin(), samples.end(), p.stamp,
                       [](const auto &a, int64_t t) { return a.stamp < t; });
  if (it != samples.end() && it->stamp == p.stamp)
    *it = p;
  else
    samples.insert(it, p);
  int64_t cutoff = samples.back().stamp - horizon_ns;
  samples.erase(
      samples.begin(),
      std::lower_bound(samples.begin(), samples.end(), cutoff,
                       [](const auto &a, int64_t t) { return a.stamp < t; }));
  return jumped;
}
std::optional<StampedPose> PoseHistory::at(int64_t stamp) const {
  auto it =
      std::lower_bound(samples.begin(), samples.end(), stamp,
                       [](const auto &a, int64_t t) { return a.stamp < t; });
  if (it != samples.end() && it->stamp == stamp)
    return *it;
  if (it == samples.begin() || it == samples.end())
    return {};
  const auto &before = *(it - 1);
  if (it->stamp - before.stamp > 250000000)
    return {};
  double f = double(stamp - before.stamp) / double(it->stamp - before.stamp);
  Quat q1 = it->orientation, q0 = before.orientation;
  double dot = q0.dot(q1);
  if (dot < 0) {
    q1.coeffs() *= -1;
    dot = -dot;
  }
  Quat q;
  if (dot > .9995)
    q.coeffs() = q0.coeffs() + f * (q1.coeffs() - q0.coeffs());
  else
    q = q0.slerp(f, q1);
  return StampedPose{stamp,
                     before.position + f * (it->position - before.position),
                     q.normalized()};
}
bool YawScan::update(double actual, int64_t now, bool ready, double tolerance) {
  if (index >= steps)
    return true;
  if (!ready || std::abs(wrap_pi(target() - actual)) > tolerance) {
    reached_since = 0;
    return false;
  }
  if (!reached_since) {
    reached_since = now;
    return false;
  }
  if ((now - reached_since) * 1e-9 >= dwell) {
    ++index;
    reached_since = 0;
  }
  return index >= steps;
}
std::pair<Vec3, double> SlewState::update(const Vec3 &target, double y,
                                          int64_t now, double horizontal,
                                          double vertical, double yaw_rate) {
  if (!position)
    reset(target, y, now);
  double dt = (now - stamp) * 1e-9;
  if (dt <= 0 || dt > 1)
    dt = .1;
  stamp = now;
  Vec3 delta = target - *position;
  double xy = delta.head<2>().norm(), step = horizontal * dt;
  if (step > 0 && xy > step)
    position->head<2>() += delta.head<2>() * (step / xy);
  else
    position->head<2>() = target.head<2>();
  step = vertical * dt;
  (*position).z() += step > 0 && std::abs(delta.z()) > step
                         ? std::copysign(step, delta.z())
                         : delta.z();
  double dy = wrap_pi(y - heading);
  step = yaw_rate * dt;
  heading =
      wrap_pi(heading +
              (step > 0 && std::abs(dy) > step ? std::copysign(step, dy) : dy));
  return {*position, heading};
}
} // namespace powerplant
