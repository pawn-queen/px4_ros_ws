#pragma once

#include "px4_powerplant_mission_cpp/ray_evidence.hpp"
#include "px4_powerplant_mission_cpp/ros_support.hpp"

namespace powerplant {
namespace ray_wire {
using Cloud = sensor_msgs::msg::PointCloud2;
using Field = sensor_msgs::msg::PointField;

inline constexpr std::array field_names{
    "origin_x", "origin_y", "origin_z", "endpoint_x", "endpoint_y",
    "endpoint_z", "free_begin_x", "free_begin_y", "free_begin_z",
    "free_end_x", "free_end_y", "free_end_z", "plane_normal_x",
    "plane_normal_y", "plane_normal_z", "depth_jump_m", "lateral_gap_m",
    "free_support_slope", "stamp_low", "stamp_high", "source", "flags",
    "epoch_low", "epoch_high", "sequence_low", "sequence_high"};
inline constexpr size_t float_fields = 18;
inline constexpr uint32_t row_bytes = 4 * field_names.size();

inline uint8_t datatype(size_t column) {
  return column < float_fields ? Field::FLOAT32 : Field::UINT32;
}

inline void write_u32(uint8_t *&out, uint32_t value) {
  for (int shift = 0; shift < 32; shift += 8)
    *out++ = static_cast<uint8_t>(value >> shift);
}

inline uint32_t read_u32(const uint8_t *&in) {
  uint32_t value = 0;
  for (int shift = 0; shift < 32; shift += 8)
    value |= uint32_t(*in++) << shift;
  return value;
}

inline void write_u64(uint8_t *&out, uint64_t value) {
  write_u32(out, static_cast<uint32_t>(value));
  write_u32(out, static_cast<uint32_t>(value >> 32));
}

inline uint64_t read_u64(const uint8_t *&in) {
  const uint32_t low = read_u32(in);
  return (uint64_t(read_u32(in)) << 32) | low;
}

inline void write_float(uint8_t *&out, double value) {
  const float wire_value = static_cast<float>(value);
  static_assert(sizeof(wire_value) == sizeof(uint32_t));
  uint32_t bits;
  std::memcpy(&bits, &wire_value, sizeof(bits));
  write_u32(out, bits);
}

inline double read_float(const uint8_t *&in) {
  const uint32_t bits = read_u32(in);
  float value;
  std::memcpy(&value, &bits, sizeof(value));
  return value;
}

inline void validate_ray(const SensorRay &ray, int64_t snapshot_stamp) {
  const Vec3 direction = ray.endpoint - ray.origin;
  const double length = direction.norm();
  if (!ray.origin.allFinite() || !ray.endpoint.allFinite() ||
      !ray.free_begin.allFinite() || !ray.free_end.allFinite() ||
      !ray.plane_normal.allFinite() || length <= 0. ||
      ray.stamp_ns <= 0 || ray.stamp_ns > snapshot_stamp ||
      (!ray.has_free && !ray.has_hit) ||
      !std::isfinite(ray.depth_jump_m) || ray.depth_jump_m < 0. ||
      !std::isfinite(ray.lateral_gap_m) || ray.lateral_gap_m < 0. ||
      !std::isfinite(ray.free_support_slope) || ray.free_support_slope < 0. ||
      (ray.source != MappingSource::depth && ray.source != MappingSource::lidar) ||
      uint8_t(ray.surface) > uint8_t(SurfaceClass::strong))
    throw std::invalid_argument("invalid sensor ray record");
  const Vec3 unit = direction / length;
  // The PointCloud2 geometry is float32. Tolerate rounding at map coordinates
  // while still requiring the reported free prefix to lie on the raw beam.
  const double tolerance = 8 * std::numeric_limits<float>::epsilon() *
                           std::max({1., ray.origin.norm(), ray.endpoint.norm()});
  if (ray.has_free) {
    const Vec3 begin = ray.free_begin - ray.origin;
    const Vec3 end = ray.free_end - ray.origin;
    const double first = unit.dot(begin), last = unit.dot(end);
    if (first < -tolerance || last > length + tolerance || last <= first ||
        unit.cross(begin).norm() > tolerance || unit.cross(end).norm() > tolerance)
      throw std::invalid_argument("invalid sensor ray free prefix");
  }
  if (ray.source == MappingSource::lidar &&
      (std::abs(ray.plane_normal.norm() - 1.) > 1e-5 ||
       std::abs(ray.plane_normal.dot(direction)) > tolerance || ray.depth_edge ||
       ray.free_support_slope != 0.))
    throw std::invalid_argument("invalid lidar ray plane");
}
} // namespace ray_wire

// Look at a single row when choosing which payload to send to the decoder.
// The worker still checks the complete layout, every row and the fingerprint.
inline bool ray_wire_matches_identity(const sensor_msgs::msg::PointCloud2 &cloud,
                                      int64_t epoch, int64_t status_sequence) {
  using namespace ray_wire;
  if (epoch <= 0 || status_sequence <= 0 || cloud.height != 1 || cloud.is_bigendian ||
      cloud.width > maximum_sensor_rays || cloud.point_step != row_bytes ||
      cloud.row_step != cloud.width * row_bytes || cloud.data.size() != cloud.row_step)
    return false;
  if (!cloud.width)
    return true;
  const uint8_t *in = cloud.data.data() + row_bytes - 2 * sizeof(uint64_t);
  const uint64_t source_epoch = read_u64(in);
  const uint64_t source_sequence = read_u64(in);
  return source_epoch == uint64_t(epoch) && source_sequence == uint64_t(status_sequence);
}

inline sensor_msgs::msg::PointCloud2 encode_ray_evidence(
    const std_msgs::msg::Header &header, const SensorRaySnapshot &snapshot,
    int64_t status_sequence) {
  using namespace ray_wire;
  const int64_t sample = stamp_ns(header.stamp);
  if (header.frame_id.empty() || sample <= 0 || sample != snapshot.stamp_ns ||
      snapshot.epoch <= 0 || snapshot.revision < 0 || status_sequence <= 0 ||
      snapshot.rays.size() > maximum_sensor_rays)
    throw std::invalid_argument("invalid ray snapshot metadata");
  Cloud cloud;
  cloud.header = header;
  cloud.width = static_cast<uint32_t>(snapshot.rays.size());
  cloud.height = 1;
  cloud.point_step = row_bytes;
  cloud.row_step = cloud.width * row_bytes;
  cloud.is_dense = true;
  cloud.is_bigendian = false;
  for (size_t i = 0; i < field_names.size(); ++i) {
    Field field;
    field.name = field_names[i];
    field.offset = 4 * i;
    field.datatype = datatype(i);
    field.count = 1;
    cloud.fields.push_back(std::move(field));
  }
  cloud.data.resize(cloud.row_step);
  uint8_t *out = cloud.data.data();
  for (const auto &ray : snapshot.rays) {
    validate_ray(ray, sample);
    for (const Vec3 *point : {&ray.origin, &ray.endpoint, &ray.free_begin,
                              &ray.free_end, &ray.plane_normal})
      for (int axis = 0; axis < 3; ++axis)
        write_float(out, (*point)[axis]);
    write_float(out, ray.depth_jump_m);
    write_float(out, ray.lateral_gap_m);
    write_float(out, ray.free_support_slope);
    write_u64(out, static_cast<uint64_t>(ray.stamp_ns));
    write_u32(out, ray.source == MappingSource::depth ? 0 : 1);
    const uint32_t flags = uint32_t(ray.has_free) | (uint32_t(ray.has_hit) << 1) |
        (uint32_t(ray.depth_edge) << 2) | (uint32_t(ray.surface) << 3);
    write_u32(out, flags);
    write_u64(out, static_cast<uint64_t>(snapshot.epoch));
    write_u64(out, static_cast<uint64_t>(status_sequence));
  }
  return cloud;
}

inline std::shared_ptr<const SensorRaySnapshot> decode_ray_evidence(
    const sensor_msgs::msg::PointCloud2 &cloud, int64_t epoch, int64_t revision,
    int64_t status_sequence) {
  using namespace ray_wire;
  const int64_t sample = stamp_ns(cloud.header.stamp);
  if (cloud.header.frame_id.empty() || sample <= 0 || epoch <= 0 || revision < 0 ||
      status_sequence <= 0 ||
      cloud.height != 1 || cloud.width > maximum_sensor_rays || cloud.is_bigendian ||
      cloud.point_step != row_bytes || cloud.row_step != cloud.width * row_bytes ||
      cloud.data.size() != cloud.row_step || cloud.fields.size() != field_names.size())
    throw std::invalid_argument("invalid sensor ray cloud layout");
  for (size_t i = 0; i < field_names.size(); ++i) {
    const auto &field = cloud.fields[i];
    if (field.name != field_names[i] || field.offset != 4 * i ||
        field.datatype != datatype(i) || field.count != 1)
      throw std::invalid_argument("invalid sensor ray cloud field");
  }
  auto snapshot = std::make_shared<SensorRaySnapshot>();
  snapshot->epoch = epoch;
  snapshot->revision = revision;
  snapshot->stamp_ns = sample;
  snapshot->status_sequence = status_sequence;
  snapshot->rays.reserve(cloud.width);
  const uint8_t *in = cloud.data.data();
  for (size_t row = 0; row < cloud.width; ++row) {
    SensorRay ray;
    for (Vec3 *point : {&ray.origin, &ray.endpoint, &ray.free_begin,
                        &ray.free_end, &ray.plane_normal})
      for (int axis = 0; axis < 3; ++axis)
        (*point)[axis] = read_float(in);
    ray.depth_jump_m = read_float(in);
    ray.lateral_gap_m = read_float(in);
    ray.free_support_slope = read_float(in);
    const uint64_t stamp = read_u64(in);
    const uint32_t source = read_u32(in);
    const uint32_t flags = read_u32(in);
    if (stamp > uint64_t(sample) || source > 1 || flags >= 24)
      throw std::invalid_argument("invalid sensor ray cloud record tags");
    const uint64_t source_epoch = read_u64(in);
    const uint64_t source_sequence = read_u64(in);
    if (source_epoch != uint64_t(epoch) || source_sequence != uint64_t(status_sequence))
      throw std::invalid_argument("sensor ray cloud epoch or sequence mismatch");
    ray.stamp_ns = static_cast<int64_t>(stamp);
    ray.source = source == 0 ? MappingSource::depth : MappingSource::lidar;
    ray.has_free = (flags & 1) != 0;
    ray.has_hit = (flags & 2) != 0;
    ray.depth_edge = (flags & 4) != 0;
    ray.surface = SurfaceClass(flags >> 3);
    validate_ray(ray, sample);
    snapshot->rays.push_back(std::move(ray));
  }
  return snapshot;
}
} // namespace powerplant
