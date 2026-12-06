#include "px4_powerplant_mission_cpp/planning_index.hpp"

namespace powerplant {
namespace {
constexpr std::array<Key, 6> neighbors = {Key{1, 0, 0}, Key{-1, 0, 0},
                                          Key{0, 1, 0}, Key{0, -1, 0},
                                          Key{0, 0, 1}, Key{0, 0, -1}};

std::optional<Key> checked_add(const Key &k, const Key &offset) {
  Key result;
  for (int axis = 0; axis < 3; ++axis) {
    const int64_t value = int64_t(k[axis]) + offset[axis];
    if (value < std::numeric_limits<int>::min() ||
        value > std::numeric_limits<int>::max())
      return {};
    result[axis] = static_cast<int>(value);
  }
  return result;
}

// Read-only classification lookup for one update. Inside the dense box a cell
// is one byte (0 unknown, 1 known free, 2 occupied, occupied wins); outside it
// falls back to the hash sets, so the box only affects cost, never results.
class ClassLookup {
public:
  static constexpr uint8_t unknown = 0, known = 1, blocked = 2;
  static constexpr int64_t max_cells = int64_t(1) << 24; // 16 MiB

  ClassLookup(const Keys &free, const Keys &occupied,
              const std::optional<Bounds> &region,
              const std::array<int64_t, 3> &margin)
      : free_(free), occupied_(occupied) {
    if (!region)
      return;
    int64_t volume = 1;
    for (int axis = 0; axis < 3; ++axis) {
      lo_[axis] = int64_t((*region)[0][axis]) - margin[axis];
      size_[axis] = int64_t((*region)[1][axis]) + margin[axis] - lo_[axis] + 1;
      if (size_[axis] <= 0 || size_[axis] > max_cells / volume)
        return;
      volume *= size_[axis];
    }
    cells_.assign(size_t(volume), unknown);
    dense_ = true;
    for (const auto &k : free)
      if (auto i = linear(k))
        cells_[*i] = known;
    for (const auto &k : occupied)
      if (auto i = linear(k))
        cells_[*i] = blocked;
  }

  uint8_t at(const Key &k) const {
    if (auto i = linear(k))
      return cells_[*i];
    return occupied_.count(k) ? blocked : free_.count(k) ? known : unknown;
  }

  // Linear deltas valid for any center whose whole footprint lies in the box.
  std::vector<int64_t> deltas(const std::vector<Key> &offsets) const {
    std::vector<int64_t> result;
    if (!dense_)
      return result;
    result.reserve(offsets.size());
    for (const auto &o : offsets)
      result.push_back(o[0] + size_[0] * (o[1] + size_[1] * int64_t(o[2])));
    return result;
  }

  // Same result as checking known_free at k + every offset with checked_add.
  bool footprint_known_free(const Key &k, const std::vector<Key> &offsets,
                            const std::vector<int64_t> &deltas,
                            const Key &extent) const {
    if (dense_ && footprint_in_box(k, extent)) {
      const int64_t base = *linear(k);
      for (const auto d : deltas)
        if (cells_[size_t(base + d)] != known)
          return false;
      return true;
    }
    for (const auto &offset : offsets) {
      const auto neighbor = checked_add(k, offset);
      if (!neighbor || at(*neighbor) != known)
        return false;
    }
    return true;
  }

private:
  const Keys &free_, &occupied_;
  bool dense_ = false;
  std::array<int64_t, 3> lo_{}, size_{};
  std::vector<uint8_t> cells_;

  std::optional<int64_t> linear(const Key &k) const {
    if (!dense_)
      return {};
    int64_t r[3];
    for (int axis = 0; axis < 3; ++axis) {
      r[axis] = int64_t(k[axis]) - lo_[axis];
      if (r[axis] < 0 || r[axis] >= size_[axis])
        return {};
    }
    return r[0] + size_[0] * (r[1] + size_[1] * r[2]);
  }

  bool footprint_in_box(const Key &k, const Key &extent) const {
    for (int axis = 0; axis < 3; ++axis)
      if (int64_t(k[axis]) - extent[axis] < lo_[axis] ||
          int64_t(k[axis]) + extent[axis] >= lo_[axis] + size_[axis])
        return false;
    return true;
  }
};

std::optional<Bounds> key_bounds(const Keys &keys) {
  std::optional<Bounds> result;
  for (const auto &k : keys) {
    if (!result) {
      result = Bounds{k, k};
      continue;
    }
    for (int axis = 0; axis < 3; ++axis) {
      (*result)[0][axis] = std::min((*result)[0][axis], k[axis]);
      (*result)[1][axis] = std::max((*result)[1][axis], k[axis]);
    }
  }
  return result;
}
} // namespace

bool PlanningIndex::matches(double resolution, double clearance_radius) const {
  return resolution == resolution_ && clearance_radius == clearance_radius_;
}

std::shared_ptr<const PlanningIndex>
PlanningIndex::update(const std::shared_ptr<const PlanningIndex> &previous,
                      const Keys &free, const Keys &occupied,
                      const Keys &changed, double resolution,
                      double clearance_radius) {
  if (!std::isfinite(resolution) || resolution <= 0 ||
      !std::isfinite(clearance_radius) || clearance_radius < 0)
    throw std::invalid_argument(
        "invalid planning index resolution or clearance");
  const bool rebuild =
      !previous || !previous->matches(resolution, clearance_radius);
  auto next =
      rebuild ? std::shared_ptr<PlanningIndex>(new PlanningIndex)
              : std::shared_ptr<PlanningIndex>(new PlanningIndex(*previous));
  next->stats_ = {};
  next->stats_.full_rebuild = rebuild;
  next->stats_.changed_voxels = changed.size();
  if (rebuild) {
    next->resolution_ = resolution;
    next->clearance_radius_ = clearance_radius;
    // Protect against unbounded configuration work. Reject rather than use a
    // smaller footprint, which would silently weaken the clearance guarantee.
    const double lattice_radius = std::ceil(clearance_radius / resolution);
    if (lattice_radius > 64)
      throw std::invalid_argument(
          "planning clearance footprint exceeds 64 voxels");
    const int n = static_cast<int>(lattice_radius);
    for (int x = -n; x <= n; ++x)
      for (int y = -n; y <= n; ++y)
        for (int z = -n; z <= n; ++z)
          if ((double(x) * x + double(y) * y + double(z) * z) * resolution *
                  resolution <=
              clearance_radius * clearance_radius + 1e-12) {
            next->offsets_.push_back({x, y, z});
            next->offset_extent_[0] =
                std::max(next->offset_extent_[0], std::abs(x));
            next->offset_extent_[1] =
                std::max(next->offset_extent_[1], std::abs(y));
            next->offset_extent_[2] =
                std::max(next->offset_extent_[2], std::abs(z));
          }
    for (auto &shard : next->shards_)
      shard = std::make_shared<Shard>();
  } else {
    next->stats_.frontier_count = previous->stats_.frontier_count;
    next->stats_.safe_count = previous->stats_.safe_count;
  }

  Keys frontier_dirty, safety_dirty;
  if (rebuild) {
    // Occupied wins if a caller supplies overlapping classifications.
    frontier_dirty = free;
    safety_dirty = free;
  } else {
    frontier_dirty.reserve(changed.size() * 7);
    safety_dirty.reserve(
        std::min<size_t>(changed.size() * next->offsets_.size(), 1u << 22));
    for (const auto &k : changed) {
      frontier_dirty.insert(k);
      for (const auto &offset : neighbors)
        if (auto neighbor = checked_add(k, offset))
          frontier_dirty.insert(*neighbor);
      // A center depends on cell k iff center + offset == k. The spherical
      // footprint is symmetric, hence k + offset enumerates these centers.
      for (const auto &offset : next->offsets_)
        if (auto candidate = checked_add(k, offset))
          safety_dirty.insert(*candidate);
    }
  }
  next->stats_.frontier_recomputed = frontier_dirty.size();
  next->stats_.safety_recomputed = safety_dirty.size();

  // Dirty centers lie within the seed bounds plus one footprint (or one face
  // step); their lookups reach one footprint further. Lookups outside the box
  // still use the hash sets.
  std::array<int64_t, 3> margin{};
  for (int axis = 0; axis < 3; ++axis) {
    const int64_t reach = std::max(next->offset_extent_[axis], 1);
    margin[axis] = rebuild ? reach : 2 * reach;
  }
  // Filling the box walks every classified cell, so use it only when the
  // footprint checks would cost more hash lookups than that walk.
  const bool dense = rebuild || safety_dirty.size() * next->offsets_.size() >=
                                    free.size() + occupied.size();
  const ClassLookup cells(
      free, occupied,
      dense ? key_bounds(rebuild ? free : changed) : std::nullopt, margin);
  const auto deltas = cells.deltas(next->offsets_);

  std::array<std::shared_ptr<Shard>, shard_count> writable{};
  auto write_shard = [&](const Key &k) -> Shard & {
    const size_t bucket = KeyHash{}(k) % shard_count;
    if (!writable[bucket]) {
      writable[bucket] = std::make_shared<Shard>(*next->shards_[bucket]);
      next->shards_[bucket] = writable[bucket];
      ++next->stats_.copied_shards;
    }
    return *writable[bucket];
  };

  for (const auto &k : frontier_dirty) {
    Keys unknown;
    if (cells.at(k) == ClassLookup::known)
      for (const auto &offset : neighbors)
        if (auto neighbor = checked_add(k, offset))
          if (cells.at(*neighbor) == ClassLookup::unknown)
            unknown.insert(*neighbor);
    const size_t bucket = KeyHash{}(k) % shard_count;
    const auto &old = next->shards_[bucket]->frontiers;
    const auto found = old.find(k);
    if ((unknown.empty() && found == old.end()) ||
        (found != old.end() && found->second == unknown))
      continue;
    auto &frontiers = write_shard(k).frontiers;
    if (unknown.empty()) {
      frontiers.erase(k);
      --next->stats_.frontier_count;
    } else {
      if (!frontiers.count(k))
        ++next->stats_.frontier_count;
      frontiers[k] = std::move(unknown);
    }
  }
  for (const auto &k : safety_dirty) {
    const bool safe =
        cells.at(k) == ClassLookup::known &&
        cells.footprint_known_free(k, next->offsets_, deltas,
                                   next->offset_extent_);
    const size_t bucket = KeyHash{}(k) % shard_count;
    const bool was_safe = next->shards_[bucket]->safe.count(k);
    if (safe == was_safe)
      continue;
    auto &safe_keys = write_shard(k).safe;
    if (safe) {
      safe_keys.insert(k);
      ++next->stats_.safe_count;
    } else {
      safe_keys.erase(k);
      --next->stats_.safe_count;
    }
  }
  return next;
}

bool PlanningIndex::footprint_inside(const Key &k, const Bounds &bounds) const {
  for (int axis = 0; axis < 3; ++axis)
    if (int64_t(k[axis]) - offset_extent_[axis] < bounds[0][axis] ||
        int64_t(k[axis]) + offset_extent_[axis] > bounds[1][axis])
      return false;
  return true;
}

bool PlanningIndex::is_safe(const Key &k, const Bounds &bounds) const {
  return footprint_inside(k, bounds) &&
         shards_[KeyHash{}(k) % shard_count]->safe.count(k);
}

Keys PlanningIndex::safe_in(const Bounds &bounds) const {
  Keys result;
  result.reserve(stats_.safe_count);
  for (const auto &shard : shards_)
    for (const auto &k : shard->safe)
      if (footprint_inside(k, bounds))
        result.insert(k);
  return result;
}

KeyMap<Keys> PlanningIndex::frontiers_in(const Bounds &bounds) const {
  KeyMap<Keys> result;
  result.reserve(stats_.frontier_count);
  for (const auto &shard : shards_)
    for (const auto &[k, neighbors] : shard->frontiers) {
      if (!inside(k, bounds))
        continue;
      Keys unknown;
      for (const auto &neighbor : neighbors)
        if (inside(neighbor, bounds))
          unknown.insert(neighbor);
      if (!unknown.empty())
        result.emplace(k, std::move(unknown));
    }
  return result;
}

} // namespace powerplant
