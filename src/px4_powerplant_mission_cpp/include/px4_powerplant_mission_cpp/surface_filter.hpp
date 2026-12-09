#pragma once

#include "px4_powerplant_mission_cpp/core.hpp"
#include "px4_powerplant_mission_cpp/depth_sampling.hpp"
#include "px4_powerplant_mission_cpp/surface_class.hpp"

namespace powerplant {

struct SurfaceFilterConfig {
  double min_radius_m = .06;
  double max_radius_m = 2.;
  double radius_multiplier = 2.8;
  double min_span_m = .04;
  double cloud_angle_step_rad = pi / 180.;
  size_t cloud_max_points = 12000;
};

void validate_surface_filter_config(const SurfaceFilterConfig &config);

// One instance per rectified image. The caller selects measured pixels with
// sample_depth(); their neighbours come from the original image.
class DepthSurfaceFilter {
public:
  DepthSurfaceFilter(const cv::Mat &depth, double fx, double fy, double cx,
                     double cy, double min_depth, double max_depth,
                     const SurfaceFilterConfig &config);
  SurfaceClass classify(const DepthPixel &pixel) const;

private:
  const cv::Mat depth_;
  double inv_fx_, inv_fy_, cx_, cy_, min_depth_, max_depth_;
  SurfaceFilterConfig config_;
};

// Returns one classification per input beam, retaining gaps in the scan.
std::vector<SurfaceClass>
classify_scan_surface(const std::vector<float> &ranges, double angle_increment,
                      double range_min, double range_max,
                      const SurfaceFilterConfig &config);

// With a trusted origin, points are sensor-relative and the radius scales with
// range. Otherwise use min_radius_m in the input frame. Preserve input order.
std::vector<SurfaceClass>
classify_cloud_surface(const Path &points, const SurfaceFilterConfig &config,
                       bool has_trusted_origin = true);

} // namespace powerplant
