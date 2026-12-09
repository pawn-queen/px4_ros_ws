#pragma once

#include "px4_powerplant_mission_cpp/core.hpp"

namespace powerplant {

// One time-aligned physical return in map ENU. Cropping its free prefix never
// moves the measured endpoint or the optical origin used to compare views.
struct SensorRay {
  Vec3 origin = Vec3::Zero(), endpoint = Vec3::Zero();
  Vec3 free_begin = Vec3::Zero(), free_end = Vec3::Zero();
  Vec3 plane_normal = Vec3::Zero();
  int64_t stamp_ns = 0;
  MappingSource source = MappingSource::depth;
  bool has_free = false, has_hit = false, depth_edge = false;
  double depth_jump_m = 0., lateral_gap_m = 0., free_support_slope = 0.;
  SurfaceClass surface = SurfaceClass::strong;
};

struct SensorRaySnapshot {
  int64_t epoch = 0, revision = 0, stamp_ns = 0;
  std::vector<SensorRay> rays;
  int64_t status_sequence = 0;
};

inline constexpr size_t maximum_sensor_rays = 32768;

} // namespace powerplant
