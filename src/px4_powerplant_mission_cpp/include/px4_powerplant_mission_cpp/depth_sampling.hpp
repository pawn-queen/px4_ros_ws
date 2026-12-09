#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <limits>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <stdexcept>
#include <vector>

namespace powerplant {
struct DepthPixel {
  int x = 0, y = 0;
  float depth = 0;
  int spacing_px = 1;
};
struct DepthSamplingConfig {
  bool adaptive = true;
  int min_stride = 1, max_stride = 16, max_rays = 12000;
  double min_range = .25, max_range = 18, ray_spacing = .2,
         edge_threshold = .25;
};
struct DepthSamplingResult {
  std::vector<DepthPixel> pixels;
  size_t valid_pixels = 0, candidate_rays = 0;
  double valid_fraction = 0;
  bool budget_limited = false;
};
// Organized-depth sampling. Every input pixel is inspected for range/edges;
// only selected measured pixels are projected/raycast. Leaves contain their
// actual nearest-depth pixel, never a synthesized tile-centre measurement.
inline DepthSamplingResult sample_depth(const cv::Mat &depth, double fx,
                                        double fy,
                                        const DepthSamplingConfig &config) {
  if (depth.type() != CV_32FC1 || depth.empty() || !std::isfinite(fx) ||
      !std::isfinite(fy) || fx <= 0 || fy <= 0 || config.min_stride < 1 ||
      config.max_stride < config.min_stride || config.max_rays < 1 ||
      !std::isfinite(config.ray_spacing) || config.ray_spacing <= 0 ||
      !std::isfinite(config.edge_threshold) || config.edge_threshold < 0 ||
      !std::isfinite(config.min_range) || !std::isfinite(config.max_range) ||
      config.min_range <= 0 || config.max_range <= config.min_range)
    throw std::invalid_argument("invalid adaptive depth input/configuration");
  DepthSamplingResult result;
  auto valid = [&](float z) {
    return std::isfinite(z) && z >= config.min_range && z <= config.max_range;
  };
  for (int y = 0; y < depth.rows; ++y)
    for (int x = 0; x < depth.cols; ++x)
      result.valid_pixels += valid(depth.at<float>(y, x));
  result.valid_fraction =
      double(result.valid_pixels) / (double(depth.rows) * depth.cols);

  std::vector<std::vector<DepthPixel>> tiles;
  for (int top = 0; top < depth.rows; top += config.max_stride)
    for (int left = 0; left < depth.cols; left += config.max_stride) {
      std::vector<DepthPixel> leaves;
      std::function<void(int, int, int, int)> split = [&](int x0, int y0,
                                                          int x1, int y1) {
        float near = INFINITY, far = -INFINITY;
        DepthPixel nearest;
        size_t count = 0;
        for (int y = y0; y < y1; ++y)
          for (int x = x0; x < x1; ++x) {
            const float z = depth.at<float>(y, x);
            if (!valid(z))
              continue;
            ++count;
            if (z < near) {
              near = z;
              nearest = {x, y, z};
            }
            far = std::max(far, z);
          }
        if (!count)
          return;
        const int width = x1 - x0, height = y1 - y0;
        const bool can_x = width > config.min_stride;
        const bool can_y = height > config.min_stride;
        const bool edge = far - near > config.edge_threshold ||
                          count != size_t(width) * height;
        const bool too_wide =
            far * std::max(width / fx, height / fy) > config.ray_spacing;
        if ((can_x || can_y) && (edge || too_wide)) {
          const int middle_x = can_x ? x0 + width / 2 : x1;
          const int middle_y = can_y ? y0 + height / 2 : y1;
          split(x0, y0, middle_x, middle_y);
          if (middle_x < x1)
            split(middle_x, y0, x1, middle_y);
          if (middle_y < y1)
            split(x0, middle_y, middle_x, y1);
          if (middle_x < x1 && middle_y < y1)
            split(middle_x, middle_y, x1, y1);
        } else {
          nearest.spacing_px = std::max(width, height);
          leaves.push_back(nearest);
        }
      };
      if (config.adaptive)
        split(left, top, std::min(left + config.max_stride, depth.cols),
              std::min(top + config.max_stride, depth.rows));
      else {
        const float z = depth.at<float>(top, left);
        if (valid(z))
          leaves.push_back({left, top, z, config.max_stride});
      }
      if (!leaves.empty()) {
        // Preserve the closest observed obstacle from every coarse tile before
        // spending extra rays on fine detail. Equal depths use stable pixels.
        std::sort(leaves.begin(), leaves.end(),
                  [](const auto &a, const auto &b) {
                    if (a.depth != b.depth)
                      return a.depth < b.depth;
                    return std::pair(a.y, a.x) < std::pair(b.y, b.x);
                  });
        result.candidate_rays += leaves.size();
        tiles.push_back(std::move(leaves));
      }
    }
  result.budget_limited = result.candidate_rays > size_t(config.max_rays);
  result.pixels.reserve(
      std::min(result.candidate_rays, size_t(config.max_rays)));
  // Round-robin coarse tiles avoids consuming the entire budget in the first
  // image corner. If even one ray/tile exceeds budget, subsample tiles evenly.
  for (size_t round = 0; result.pixels.size() < size_t(config.max_rays);
       ++round) {
    std::vector<size_t> available;
    for (size_t index = 0; index < tiles.size(); ++index)
      if (round < tiles[index].size())
        available.push_back(index);
    if (available.empty())
      break;
    const size_t count = std::min(available.size(), size_t(config.max_rays) -
                                                        result.pixels.size());
    for (size_t i = 0; i < count; ++i) {
      const size_t bucket = count == 1
                                ? available.size() / 2
                                : i * (available.size() - 1) / (count - 1);
      result.pixels.push_back(tiles[available[bucket]][round]);
    }
  }
  return result;
}

struct DepthRaySupport {
  double depth_limit_m = 0., depth_jump_m = 0., free_support_slope = 0.;
  bool depth_edge = false;
};

// The organized input controls support between sampled beams. Measure how far
// the pixel lies from a depth jump, invalid region or the image boundary. A
// compact kernel may use less than this support, depending on its bandwidth.
class DepthRayEdges {
public:
  DepthRayEdges(const cv::Mat &depth, const DepthSamplingConfig &config)
      : depth_(depth), config_(config) {
    cv::Mat interior(depth.size(), CV_8UC1, cv::Scalar(0));
    for (int y = 1; y + 1 < depth.rows; ++y)
      for (int x = 1; x + 1 < depth.cols; ++x) {
        const float sample = depth.at<float>(y, x);
        if (!valid(sample))
          continue;
        const auto adjacent = neighbors(x, y);
        if (std::all_of(adjacent.begin(), adjacent.end(), [&](float z) {
              return valid(z) && std::abs(z - sample) <= config.edge_threshold;
            }))
          interior.at<uint8_t>(y, x) = 255;
      }
    cv::distanceTransform(interior, distance_px_, cv::DIST_L1, 3);
  }

  DepthRaySupport at(const DepthPixel &pixel, double fx, double fy,
                     double cx, double cy) const {
    DepthRaySupport out;
    out.depth_limit_m = pixel.depth;
    for (float z : neighbors(pixel.x, pixel.y)) {
      if (!valid(z))
        continue;
      const double jump = std::abs(double(z) - pixel.depth);
      if (jump > config_.edge_threshold) {
        out.depth_limit_m = std::min(out.depth_limit_m, double(z));
        out.depth_jump_m = std::max(out.depth_jump_m, jump);
      }
    }
    const double edge_distance = distance_px_.at<float>(pixel.y, pixel.x);
    out.depth_edge = edge_distance == 0.;
    // L1/sqrt(2) lower-bounds Euclidean pixel distance. Reserve a pixel for
    // the raster boundary, then inscribe an angular cone in the remaining
    // disk on the normalized pinhole image.
    const double margin = std::max(0., edge_distance / std::sqrt(2.) - 1.) /
                          std::max(fx, fy);
    const double off_axis = std::hypot((pixel.x - cx) / fx, (pixel.y - cy) / fy);
    const double sine = margin / (std::hypot(1., off_axis) *
                                  std::hypot(1., off_axis + margin));
    out.free_support_slope = sine / std::sqrt(1. - sine * sine);
    return out;
  }

private:
  const cv::Mat &depth_;
  DepthSamplingConfig config_;
  cv::Mat distance_px_;

  bool valid(float z) const {
    return std::isfinite(z) && z >= config_.min_range && z <= config_.max_range;
  }

  std::array<float, 4> neighbors(int x, int y) const {
    constexpr float missing = std::numeric_limits<float>::quiet_NaN();
    return {x > 0 ? depth_.at<float>(y, x - 1) : missing,
            x + 1 < depth_.cols ? depth_.at<float>(y, x + 1) : missing,
            y > 0 ? depth_.at<float>(y - 1, x) : missing,
            y + 1 < depth_.rows ? depth_.at<float>(y + 1, x) : missing};
  }
};
} // namespace powerplant
