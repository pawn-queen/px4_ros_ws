#pragma once

#include <Eigen/Core>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace powerplant {

// Crop continuous map-frame ENU measurements before converting to voxel keys.
// The first layer may straddle the cutoff and contain genuine low obstacles.
class GroundFilter {
public:
  GroundFilter() = default;
  GroundFilter(double plane_z_m, double margin_m, double resolution_m)
      : cutoff_z_(plane_z_m + margin_m) {
    if (!std::isfinite(cutoff_z_) || !std::isfinite(margin_m) || margin_m < 0 ||
        !std::isfinite(resolution_m) || resolution_m <= 0)
      throw std::invalid_argument("invalid map ground plane, margin or resolution");
    const double layers = cutoff_z_ / resolution_m;
    const double nearest = std::round(layers);
    // A grid face can round to either side when divided by the resolution.
    const double first =
        nearest * resolution_m == cutoff_z_ ? nearest : std::floor(layers);
    if (!std::isfinite(first) || first < std::numeric_limits<int>::min() + 1024.0 ||
        first > std::numeric_limits<int>::max() - 1024.0)
      throw std::invalid_argument("map ground plane exceeds voxel coordinate limits");
    first_key_z_ = static_cast<int>(first);
    first_layer_z_ = first_key_z_ * resolution_m;
  }

  bool accepts_endpoint(double map_z) const {
    return std::isfinite(map_z) && map_z > cutoff_z_;
  }

  bool accepts_free_cell(int key_z) const { return key_z >= first_key_z_; }
  double cutoff_z() const { return cutoff_z_; }
  double first_layer_z() const { return first_layer_z_; }

  // Both arguments are in map ENU. The caller classifies the measured end
  // *before* clipping. An intersection is never itself a measured hit.
  bool clip_ray(Eigen::Vector3d &origin, Eigen::Vector3d &end) const {
    if (!origin.allFinite() || !end.allFinite() || origin == end ||
        (origin.z() <= cutoff_z_ && end.z() <= cutoff_z_))
      return false;
    if (origin.z() >= cutoff_z_ && end.z() >= cutoff_z_)
      return true;
    auto &low = origin.z() < cutoff_z_ ? origin : end;
    const auto &high = origin.z() < cutoff_z_ ? end : origin;
    const double fraction = (cutoff_z_ - low.z()) / (high.z() - low.z());
    low += fraction * (high - low);
    low.z() = cutoff_z_;
    return low != high;
  }

private:
  double cutoff_z_ = -std::numeric_limits<double>::infinity();
  double first_layer_z_ = -std::numeric_limits<double>::infinity();
  int first_key_z_ = std::numeric_limits<int>::min();
};

} // namespace powerplant
