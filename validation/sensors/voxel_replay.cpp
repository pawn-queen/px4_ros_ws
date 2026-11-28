// Offline sensor replay. Links the same sampler, classifier, ray traversal and
// voxel evidence used by the ROS mapper. No ROS node or flight resources.
#include "px4_powerplant_mission_cpp/surface_filter.hpp"
#include <chrono>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <json/json.h>

namespace {
using namespace powerplant;
using Clock = std::chrono::steady_clock;
double ms(Clock::time_point a, Clock::time_point b) {
  return std::chrono::duration<double, std::milli>(b - a).count();
}
std::vector<float> read_measurements(const std::filesystem::path &file,
                                     size_t count) {
  std::ifstream stream(file, std::ios::binary | std::ios::ate);
  if (!stream || stream.tellg() != std::streamoff(count * sizeof(float)))
    throw std::runtime_error("measurement size mismatch: " + file.string());
  std::vector<float> data(count);
  stream.seekg(0);
  stream.read(reinterpret_cast<char *>(data.data()),
              data.size() * sizeof(float));
  if (!stream)
    throw std::runtime_error("truncated measurement file");
  return data;
}
void run(const std::filesystem::path &folder, const std::string &mode) {
  Json::Value clip;
  std::ifstream stream(folder / "clip.json");
  stream >> clip;
  const bool geometry = mode == "geometry" || mode == "full";
  if (!geometry && mode != "ground" && mode != "legacy")
    throw std::invalid_argument("unknown replay mode");
  VoxelGrid grid;
  if (mode != "legacy")
    grid.ground_filter = GroundFilter(0, .08, grid.resolution);
  grid.evidence.enabled = geometry;
  grid.evidence.temporal_confirmation = mode == "full";
  SurfaceFilterConfig config;
  const auto &rows = clip["frames"];
  for (const auto &row : rows) {
    int view = row["view"].asInt();
    const auto &p = clip["poses"][view];
    const auto kind = row["kind"].asString();
    const auto &mount = clip["mounts"][kind];
    const Eigen::AngleAxisd rotation(p[3].asDouble(), Vec3::UnitZ());
    const Vec3 origin =
        Vec3(p[0].asDouble(), p[1].asDouble(), p[2].asDouble()) +
        rotation *
            Vec3(mount[0].asDouble(), mount[1].asDouble(), mount[2].asDouble());
    const auto path = folder / row["file"].asString();
    const auto stamp = row["stamp_ns"].asInt64();
    Path points;
    std::vector<SurfaceClass> classes;
    double sample_ms = 0, geometry_ms = 0;
    if (kind == "depth") {
      const int width = row["width"].asInt(), height = row["height"].asInt();
      if (width <= 0 || height <= 0)
        throw std::invalid_argument("invalid depth shape");
      auto data = read_measurements(path, size_t(width) * height);
      cv::Mat image(height, width, CV_32FC1, data.data());
      const auto &k = row["K"];
      double fx = k[0].asDouble(), fy = k[4].asDouble(), cx = k[2].asDouble(),
             cy = k[5].asDouble();
      DepthSamplingConfig sampling;
      auto start = Clock::now();
      auto selected = sample_depth(image, fx, fy, sampling);
      auto sampled = Clock::now();
      sample_ms = ms(start, sampled);
      DepthSurfaceFilter filter(image, fx, fy, cx, cy, sampling.min_range,
                                sampling.max_range, config);
      points.reserve(selected.pixels.size());
      classes.reserve(selected.pixels.size());
      for (auto px : selected.pixels) {
        Vec3 ray(px.depth, -(px.x - cx) * px.depth / fx,
                 -(px.y - cy) * px.depth / fy);
        points.push_back(origin + rotation * ray);
        classes.push_back(
            geometry && grid.ground_filter.accepts_endpoint(points.back().z())
                ? filter.classify(px)
                : SurfaceClass::strong);
      }
      geometry_ms = ms(sampled, Clock::now());
    } else if (kind == "lidar") {
      auto data = read_measurements(path, row["count"].asUInt());
      double amin = row["angle_min"].asDouble(),
             step = row["angle_step"].asDouble(),
             rmin = row["range_min"].asDouble(),
             rmax = row["range_max"].asDouble();
      auto start = Clock::now();
      auto labels = geometry
                        ? classify_scan_surface(data, step, rmin, rmax, config)
                        : std::vector<SurfaceClass>{};
      for (size_t i = 0; i < data.size(); ++i) {
        if (!std::isfinite(data[i]) || data[i] < rmin || data[i] > rmax)
          continue;
        double angle = amin + i * step;
        points.push_back(origin + rotation * Vec3(data[i] * std::cos(angle),
                                                  data[i] * std::sin(angle),
                                                  0));
        classes.push_back(geometry ? labels[i] : SurfaceClass::strong);
      }
      geometry_ms = ms(start, Clock::now());
    } else
      throw std::invalid_argument("unknown sensor kind");
    auto start = Clock::now();
    grid.expire_candidates(stamp);
    if (mode == "legacy")
      grid.insert_rays(Path(points.size(), origin), points);
    else
      grid.fuse_frame({origin}, points, classes, stamp,
                      kind == "depth" ? MappingSource::depth
                                      : MappingSource::lidar,
                      origin);
    auto fused = Clock::now();
    Json::Value output;
    output["tick"] = row["tick"];
    output["stamp_ns"] = row["stamp_ns"];
    output["kind"] = kind;
    output["sampling_ms"] = sample_ms;
    output["geometry_projection_ms"] = geometry_ms;
    output["raycast_fusion_ms"] = ms(start, fused);
    Json::Value occupied(Json::arrayValue);
    for (const auto &v : grid.occupied_points(200000)) {
      const auto k = key(v, grid.resolution);
      Json::Value j(Json::arrayValue);
      for (auto axis : k)
        j.append(axis);
      occupied.append(std::move(j));
    }
    output["collect_occupied_ms"] = ms(fused, Clock::now());
    output["occupied"] = std::move(occupied);
    Json::StreamWriterBuilder writer;
    writer["indentation"] = "";
    std::cout << Json::writeString(writer, output) << '\n';
  }
}
} // namespace
int main(int argc, char **argv) {
  try {
    if (argc != 3)
      throw std::invalid_argument("usage: voxel_replay CLIP_FOLDER MODE");
    run(argv[1], argv[2]);
    return 0;
  } catch (const std::exception &error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
