#include "px4_powerplant_mission_cpp/surface_filter.hpp"
#include <Eigen/Eigenvalues>
#include <numeric>

namespace powerplant {
namespace {
double dynamic_radius(double spacing, const SurfaceFilterConfig &config) {
  return std::clamp(config.radius_multiplier * spacing, config.min_radius_m,
                    config.max_radius_m);
}

// Neighbours must be reachable through adjacent measurements. Allow a local
// slope up to about two range units per lateral unit (with a near-range noise
// floor), independently of the wider radius for the full patch.
double max_adjacent_step(double spacing, double radius,
                         const SurfaceFilterConfig &config) {
  return std::min(radius, std::max(.5 * config.min_radius_m, 2. * spacing));
}

// Bit i represents row i/5 and column i%5 of a measured 5 x 5 neighbourhood.
constexpr uint32_t center_bit = 1u << 12;
constexpr uint32_t left_column = 1u | 1u << 5 | 1u << 10 | 1u << 15 | 1u << 20;
constexpr uint32_t right_column = left_column << 4;
constexpr uint32_t adjacent_pixels(uint32_t pixels) {
  const auto row = pixels | ((pixels & ~left_column) >> 1) |
                   ((pixels & ~right_column) << 1);
  return row | (row << 5) | (row >> 5);
}

uint32_t connected_support(uint32_t eligible, const std::array<Vec3, 25> &offsets,
                           double depth_span, double step_limit) {
  uint32_t connected = center_bit;
  if (depth_span <= step_limit) {
    // All admissible pairs pass the depth jump test. Grow the entire frontier
    // using integer masks, including narrow diagonal silhouettes.
    for (;;) {
      const uint32_t next = adjacent_pixels(connected) & eligible;
      if (next == connected)
        return connected;
      connected = next;
    }
  }
  uint32_t frontier = center_bit;
  while (frontier) {
    const int i = __builtin_ctz(frontier);
    frontier &= frontier - 1;
    uint32_t candidates = adjacent_pixels(1u << i) & eligible & ~connected;
    while (candidates) {
      const int j = __builtin_ctz(candidates);
      candidates &= candidates - 1;
      if (std::abs(offsets[j].z() - offsets[i].z()) <= step_limit) {
        connected |= 1u << j;
        frontier |= 1u << j;
      }
    }
  }
  return connected;
}

// Accumulate offsets around the measured endpoint, including the endpoint
// itself at zero. This keeps covariance stable even for a distant map origin.
struct Neighborhood {
  Eigen::Matrix3d second_moment = Eigen::Matrix3d::Zero();
  Vec3 sum = Vec3::Zero();
  int count = 1;
  double span_squared = 0, max_depth_delta = 0;

  void add(const Vec3 &offset, double distance_squared) {
    ++count;
    sum += offset;
    second_moment.selfadjointView<Eigen::Lower>().rankUpdate(offset);
    span_squared = std::max(span_squared, distance_squared);
    max_depth_delta = std::max(max_depth_delta, std::abs(offset.z()));
  }
  Eigen::Matrix3d scatter() const {
    Eigen::Matrix3d result = second_moment.selfadjointView<Eigen::Lower>();
    result.noalias() -= (sum * sum.transpose()) / count;
    return result;
  }
};

SurfaceClass classify_3d(const Neighborhood &neighbors, double min_span,
                         bool optical_frame) {
  if (neighbors.count == 1)
    return SurfaceClass::isolated;
  if (neighbors.count < 4 || neighbors.span_squared < min_span * min_span)
    return SurfaceClass::ambiguous;
  // A contiguous patch at constant optical depth already has a plane normal.
  // This cheap test avoids eigensolves on front-facing walls.
  if (optical_frame && neighbors.max_depth_delta * neighbors.max_depth_delta <=
                           1e-4 * neighbors.span_squared)
    return SurfaceClass::strong;
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver;
  solver.computeDirect(neighbors.scatter(), Eigen::EigenvaluesOnly);
  if (solver.info() != Eigen::Success)
    return SurfaceClass::ambiguous;
  const auto &values = solver.eigenvalues(); // ascending
  const bool line = values[1] <= .18 * values[2];
  const bool plane = values[0] <= .12 * values[1];
  return values[2] > 0 && (line || plane) ? SurfaceClass::strong
                                          : SurfaceClass::ambiguous;
}

// A bounded radius search for an optional unorganized cloud. Split indices
// are implicit in their median order. No per-query allocation or PCL copy.
class CloudIndex {
public:
  explicit CloudIndex(const Path &points)
      : points_(points), order_(points.size()) {
    std::iota(order_.begin(), order_.end(), size_t(0));
    build(0, order_.size(), 0);
  }
  SurfaceClass classify(size_t index, double radius, double min_span) const {
    Neighborhood neighbors;
    int visited = 0;
    query(index, radius * radius, 0, order_.size(), 0, neighbors, visited);
    const auto result = classify_3d(neighbors, min_span, false);
    // A visit limit cannot establish that a measured endpoint is isolated.
    return visited >= max_visits && result == SurfaceClass::isolated
               ? SurfaceClass::ambiguous
               : result;
  }

private:
  static constexpr int max_visits = 192, max_neighbors = 32;
  const Path &points_;
  std::vector<size_t> order_;
  void build(size_t first, size_t end, int axis) {
    if (first == end)
      return;
    const size_t mid = first + (end - first) / 2;
    std::nth_element(order_.begin() + first, order_.begin() + mid,
                     order_.begin() + end, [&](size_t a, size_t b) {
                       if (points_[a][axis] == points_[b][axis])
                         return a < b;
                       return points_[a][axis] < points_[b][axis];
                     });
    const int next_axis = (axis + 1) % 3;
    build(first, mid, next_axis);
    build(mid + 1, end, next_axis);
  }
  void query(size_t index, double radius_squared, size_t first, size_t end,
             int axis, Neighborhood &neighbors, int &visited) const {
    if (first == end || visited >= max_visits ||
        neighbors.count > max_neighbors)
      return;
    ++visited;
    const size_t mid = first + (end - first) / 2;
    const size_t other = order_[mid];
    const Vec3 offset = points_[other] - points_[index];
    const double distance_squared = offset.squaredNorm();
    if (other != index && distance_squared <= radius_squared)
      neighbors.add(offset, distance_squared);
    const bool left_first = offset[axis] >= 0;
    const int next_axis = (axis + 1) % 3;
    query(index, radius_squared, left_first ? first : mid + 1,
          left_first ? mid : end, next_axis, neighbors, visited);
    if (offset[axis] * offset[axis] <= radius_squared)
      query(index, radius_squared, left_first ? mid + 1 : first,
            left_first ? end : mid, next_axis, neighbors, visited);
  }
};
} // namespace

void validate_surface_filter_config(const SurfaceFilterConfig &config) {
  if (!std::isfinite(config.min_radius_m) || config.min_radius_m <= 0 ||
      !std::isfinite(config.max_radius_m) ||
      config.max_radius_m < config.min_radius_m ||
      !std::isfinite(config.radius_multiplier) ||
      config.radius_multiplier <= 0 || !std::isfinite(config.min_span_m) ||
      config.min_span_m <= 0 || config.min_span_m > config.max_radius_m ||
      !std::isfinite(config.cloud_angle_step_rad) ||
      config.cloud_angle_step_rad <= 0 || config.cloud_angle_step_rad >= pi ||
      !config.cloud_max_points)
    throw std::invalid_argument("invalid surface filter configuration");
}

DepthSurfaceFilter::DepthSurfaceFilter(const cv::Mat &depth, double fx,
                                       double fy, double cx, double cy,
                                       double min_depth, double max_depth,
                                       const SurfaceFilterConfig &config)
    : depth_(depth), inv_fx_(1. / fx), inv_fy_(1. / fy), cx_(cx), cy_(cy),
      min_depth_(min_depth), max_depth_(max_depth), config_(config) {
  validate_surface_filter_config(config);
  if (depth_.type() != CV_32FC1 || depth_.empty() || !std::isfinite(fx) ||
      !std::isfinite(fy) || fx <= 0 || fy <= 0 || !std::isfinite(cx) ||
      !std::isfinite(cy) || !std::isfinite(min_depth) || min_depth <= 0 ||
      !std::isfinite(max_depth) || max_depth <= min_depth)
    throw std::invalid_argument("invalid depth image or pinhole calibration");
}

SurfaceClass DepthSurfaceFilter::classify(const DepthPixel &pixel) const {
  const double z = pixel.depth;
  if (!std::isfinite(z) || z < min_depth_ || z > max_depth_ || pixel.x < 0 ||
      pixel.x >= depth_.cols || pixel.y < 0 || pixel.y >= depth_.rows ||
      depth_.ptr<float>(pixel.y)[pixel.x] != pixel.depth)
    return SurfaceClass::isolated;
  const double spacing_x = z * inv_fx_, spacing_y = z * inv_fy_;
  const double spacing = std::max(spacing_x, spacing_y);
  const double radius = dynamic_radius(spacing, config_);
  const double radius_squared = radius * radius;
  std::array<Vec3, 25> offsets;
  offsets[12].setZero();
  uint32_t eligible = center_bit;
  double lowest_dz = 0, highest_dz = 0;
  for (int oy = -2; oy <= 2; ++oy) {
    const int y = pixel.y + oy;
    if (y < 0 || y >= depth_.rows)
      continue;
    const auto *row = depth_.ptr<float>(y);
    for (int ox = -2; ox <= 2; ++ox) {
      const int x = pixel.x + ox;
      if ((!ox && !oy) || x < 0 || x >= depth_.cols)
        continue;
      const double other_z = row[x];
      if (!std::isfinite(other_z) || other_z < min_depth_ ||
          other_z > max_depth_)
        continue;
      const double dz = other_z - z;
      if (std::abs(dz) > radius)
        continue;
      const Vec3 offset(ox * spacing_x + (x - cx_) * dz * inv_fx_,
                        oy * spacing_y + (y - cy_) * dz * inv_fy_, dz);
      if (offset.squaredNorm() <= radius_squared) {
        const int index = (oy + 2) * 5 + (ox + 2);
        eligible |= 1u << index;
        offsets[index] = offset;
        lowest_dz = std::min(lowest_dz, dz);
        highest_dz = std::max(highest_dz, dz);
      }
    }
  }
  const uint32_t connected = connected_support(
      eligible, offsets, highest_dz - lowest_dz, max_adjacent_step(spacing, radius, config_));
  if (connected == center_bit)
    return SurfaceClass::isolated;
  Neighborhood neighbors;
  // These two measured anchors give a lower bound on true diameter, including
  // a thin pipe with meaningful length across the two sides of the centre.
  const Vec3 &first = offsets[__builtin_ctz(connected)];
  uint32_t supported = connected & ~center_bit;
  while (supported) {
    const Vec3 &offset = offsets[__builtin_ctz(supported)];
    supported &= supported - 1;
    neighbors.add(offset, offset.squaredNorm());
    neighbors.span_squared = std::max(neighbors.span_squared, (offset - first).squaredNorm());
  }
  return classify_3d(neighbors, config_.min_span_m, true);
}

std::vector<SurfaceClass>
classify_scan_surface(const std::vector<float> &ranges, double angle_increment,
                      double range_min, double range_max,
                      const SurfaceFilterConfig &config) {
  validate_surface_filter_config(config);
  const double angle = std::abs(angle_increment);
  if (!std::isfinite(angle) || (ranges.size() > 1 && angle == 0) ||
      angle > pi || !std::isfinite(range_min) || !std::isfinite(range_max) ||
      range_min < 0 || range_max <= range_min)
    throw std::invalid_argument("invalid laser scan geometry");
  const auto n = static_cast<int64_t>(ranges.size());
  std::vector<SurfaceClass> result(ranges.size(), SurfaceClass::isolated);
  if (n < 2)
    return result;
  // Some sensors include both -pi and +pi; they are the same direction.
  const bool duplicate = std::abs((n - 1) * angle - 2. * pi) < .25 * angle;
  const int64_t unique = n - (duplicate ? 1 : 0);
  const bool wrap = duplicate || std::abs(n * angle - 2. * pi) < .25 * angle;
  const std::array<double, 3> cosine{1., std::cos(angle), std::cos(2 * angle)};
  const std::array<double, 3> sine{0., std::sin(angle), std::sin(2 * angle)};
  const double angular_spacing = 2. * std::sin(angle * .5);
  for (int64_t i = 0; i < n; ++i) {
    const double r = ranges[i];
    if (!std::isfinite(r) || r < range_min || r > range_max)
      continue;
    const double spacing = r * angular_spacing;
    const double radius = dynamic_radius(spacing, config);
    const double step_limit = max_adjacent_step(spacing, radius, config);
    Neighborhood neighbors;
    for (int sign : {-1, 1}) {
      double previous = r;
      for (int step = 1; step <= 2; ++step) {
        // Do not count one beam twice on a short circular scan.
        if (wrap && step * 2 >= unique)
          break;
        int64_t j = (i == unique ? 0 : i) + sign * step;
        if (!wrap && (j < 0 || j >= n))
          break;
        if (wrap)
          j = (j + unique) % unique;
        const double other = ranges[j];
        if (!std::isfinite(other) || other < range_min || other > range_max ||
            std::abs(other - previous) > step_limit)
          break;
        const Vec3 offset(other * cosine[step] - r, sign * other * sine[step],
                          0.);
        const double squared = offset.squaredNorm();
        if (squared > radius * radius)
          break;
        neighbors.add(offset, squared);
        previous = other;
      }
    }
    if (neighbors.count == 1)
      continue;
    result[i] = SurfaceClass::ambiguous;
    if (neighbors.count < 3 ||
        neighbors.span_squared < config.min_span_m * config.min_span_m)
      continue;
    const Eigen::Matrix2d scatter = neighbors.scatter().topLeftCorner<2, 2>();
    const double trace = scatter.trace();
    // For eigenvalues a<=b, det/trace² = (a/b)/(1+a/b)².
    // This is the 2-D PCA line test, avoiding an eigensolve per beam.
    if (trace > 0 &&
        scatter.determinant() <= (.18 / (1.18 * 1.18)) * trace * trace)
      result[i] = SurfaceClass::strong;
  }
  return result;
}

std::vector<SurfaceClass>
classify_cloud_surface(const Path &points, const SurfaceFilterConfig &config,
                       bool has_trusted_origin) {
  validate_surface_filter_config(config);
  if (points.size() > config.cloud_max_points)
    throw std::length_error("surface filter cloud budget exceeded");
  std::vector<SurfaceClass> result(points.size(), SurfaceClass::isolated);
  Path representatives;
  representatives.reserve(points.size());
  KeyMap<size_t> samples;
  samples.reserve(points.size());
  const size_t missing = points.size();
  std::vector<size_t> mapping(points.size(), missing);
  const double sample_spacing =
      .25 * std::min(config.min_span_m, config.min_radius_m);
  for (size_t i = 0; i < points.size(); ++i) {
    if (!points[i].allFinite())
      continue;
    const auto [it, added] =
        samples.emplace(key(points[i], sample_spacing), representatives.size());
    if (added)
      representatives.push_back(points[i]);
    mapping[i] = it->second;
  }
  const CloudIndex index(representatives);
  const double angular_spacing =
      2. * std::sin(.5 * config.cloud_angle_step_rad);
  std::vector<SurfaceClass> classes;
  classes.reserve(representatives.size());
  for (size_t i = 0; i < representatives.size(); ++i)
    classes.push_back(index.classify(
        i, has_trusted_origin
               ? dynamic_radius(representatives[i].norm() * angular_spacing, config)
               : config.min_radius_m,
        config.min_span_m));
  for (size_t i = 0; i < points.size(); ++i)
    if (mapping[i] != missing)
      result[i] = classes[mapping[i]];
  return result;
}
} // namespace powerplant
