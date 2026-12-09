#include "px4_powerplant_mission_cpp/surface_filter.hpp"
#include <gtest/gtest.h>

namespace powerplant {
namespace {

TEST(DepthSurface, UsesOriginalImageForSparseAndFarFieldCandidates) {
  cv::Mat image(41, 41, CV_32FC1, cv::Scalar(15.f));
  image.at<float>(11, 12) = 4.f;
  DepthSurfaceFilter filter(image, 400, 400, 20, 20, .25, 18., {});
  EXPECT_EQ(filter.classify({12, 11, 4.f}), SurfaceClass::isolated);
  EXPECT_EQ(filter.classify({25, 25, 15.f}), SurfaceClass::strong);
  EXPECT_EQ(filter.classify({0, 0, 15.f}), SurfaceClass::strong);
}

TEST(DepthSurface, FitsSlopedPlaneAndPreservesOnePixelWideTube) {
  cv::Mat image(51, 51, CV_32FC1);
  for (int y = 0; y < image.rows; ++y)
    for (int x = 0; x < image.cols; ++x)
      image.at<float>(y, x) = 6.f / (1.f - .3f * (x - 25) / 400.f);
  for (int y = 0; y < image.rows; ++y)
    image.at<float>(y, 10) = 4.f;
  DepthSurfaceFilter filter(image, 400, 400, 25, 25, .25, 18., {});
  EXPECT_EQ(filter.classify({10, 25, 4.f}), SurfaceClass::strong);
  EXPECT_EQ(filter.classify({25, 25, 6.f}), SurfaceClass::strong);
}

TEST(DepthSurface, CompactMultipixelPatchDoesNotImmediatelyConfirm) {
  cv::Mat image(61, 61, CV_32FC1, cv::Scalar(8.f));
  // At 1 m, 11 pixels across project to only 2.5 cm.
  image(cv::Rect(25, 25, 11, 11)).setTo(1.f);
  DepthSurfaceFilter filter(image, 400, 400, 30, 30, .25, 18., {});
  EXPECT_EQ(filter.classify({30, 30, 1.f}), SurfaceClass::ambiguous);
  EXPECT_EQ(filter.classify({0, 0, NAN}), SurfaceClass::isolated);
}

TEST(DepthSurface, DoesNotBridgeDisconnectedPixelsOrJumpToBackground) {
  cv::Mat image(21, 21, CV_32FC1, cv::Scalar(8.f));
  // The near returns form a ring, separated from the centre by one full pixel.
  for (int y = -2; y <= 2; ++y)
    for (int x = -2; x <= 2; ++x)
      if (std::abs(x) == 2 || std::abs(y) == 2)
        image.at<float>(10 + y, 10 + x) = 4.f;
  image.at<float>(10, 10) = 4.f;
  DepthSurfaceFilter filter(image, 400, 400, 10, 10, .25, 18., {});
  EXPECT_EQ(filter.classify({10, 10, 4.f}), SurfaceClass::isolated);

  // All 24 background points fit in the DROR sphere, but the foreground
  // measurement is separated from them by an actual depth discontinuity.
  image.setTo(4.045f);
  image.at<float>(10, 10) = 4.f;
  EXPECT_EQ(filter.classify({10, 10, 4.f}), SurfaceClass::isolated);
}

TEST(DepthSurface, DiagonalThinContourContributesButPixelsOutsideFiveByFiveDoNot) {
  cv::Mat image(31, 31, CV_32FC1, cv::Scalar(8.f));
  for (int i = -2; i <= 2; ++i)
    image.at<float>(15 + i, 15 + i) = 4.f;
  DepthSurfaceFilter filter(image, 400, 400, 15, 15, .25, 18., {});
  EXPECT_EQ(filter.classify({15, 15, 4.f}), SurfaceClass::strong);
  image.setTo(8.f);
  for (int y : {-4, 0, 4})
    for (int x : {-4, 0, 4})
      image.at<float>(15 + y, 15 + x) = 4.f;
  EXPECT_EQ(filter.classify({15, 15, 4.f}), SurfaceClass::isolated);
}

TEST(ScanSurface, RangeScaledLineSupportAndIsolatedNarrowReturn) {
  const double angle = pi / 180;
  std::vector<float> ranges(31);
  for (size_t i = 0; i < ranges.size(); ++i)
    ranges[i] = 30 / std::cos((double(i) - 15) * angle);
  ranges[18] = 5;
  ranges[17] = NAN;
  auto classes = classify_scan_surface(ranges, angle, .15, 35, {});
  EXPECT_EQ(classes[15], SurfaceClass::strong);
  EXPECT_EQ(classes[18], SurfaceClass::isolated);
  EXPECT_EQ(classes[17], SurfaceClass::isolated);
  ranges.assign(31, NAN);
  ranges[2] = 5;
  ranges[3] = 5;
  classes = classify_scan_surface(ranges, angle, .15, 35, {});
  EXPECT_EQ(classes[2], SurfaceClass::ambiguous);
}

TEST(ScanSurface, WrapsOnlyRealNeighboursAndExcludesDuplicateDirection) {
  const double angle = pi / 180;
  std::vector<float> ranges(361, NAN);
  ranges[359] = ranges[360] = ranges[0] = ranges[1] = 10;
  auto classes = classify_scan_surface(ranges, angle, .15, 35, {});
  EXPECT_EQ(classes[0], SurfaceClass::strong);
  EXPECT_EQ(classes[360], SurfaceClass::strong);
  ranges[1] = ranges[359] = NAN;
  classes = classify_scan_surface(ranges, angle, .15, 35, {});
  EXPECT_EQ(classes[0], SurfaceClass::isolated);
  EXPECT_EQ(classes[360], SurfaceClass::isolated);
  ranges.resize(180);
  ranges.back() = 10;
  classes = classify_scan_surface(ranges, angle, .15, 35, {});
  EXPECT_EQ(classes[0], SurfaceClass::isolated);
}

TEST(ScanSurface, BreaksOnAdjacentRangeJumpButRetainsThreeBeamPipe) {
  std::vector<float> ranges(15, 10.40f);
  ranges[7] = 10.f;
  auto classes = classify_scan_surface(ranges, pi / 180, .15, 35., {});
  EXPECT_EQ(classes[7], SurfaceClass::isolated);
  ranges[6] = ranges[8] = 10.f;
  classes = classify_scan_surface(ranges, pi / 180, .15, 35., {});
  EXPECT_EQ(classes[7], SurfaceClass::strong);
}

TEST(CloudSurface, DistinguishesPlanesLinesCompactCloudsAndDuplicateReturns) {
  Path points;
  for (int x = -2; x <= 2; ++x)
    for (int y = -2; y <= 2; ++y)
      points.emplace_back(4 + x * .04, y * .04, .1 * x * .04);
  const size_t line = points.size();
  for (int x = -2; x <= 2; ++x)
    points.emplace_back(8 + x * .06, 0, 1);
  const size_t blob = points.size();
  points.emplace_back(8, 1, 2);
  for (int sign : {-1, 1})
    for (int axis = 0; axis < 3; ++axis)
      points.push_back(points[blob] + sign * .1 * Vec3::Unit(axis));
  const size_t duplicate = points.size();
  points.insert(points.end(), 30, Vec3(10, 1, 4));
  points.emplace_back(NAN, NAN, NAN);
  const auto classes = classify_cloud_surface(points, {});
  EXPECT_EQ(classes[12], SurfaceClass::strong);
  EXPECT_EQ(classes[line + 2], SurfaceClass::strong);
  EXPECT_EQ(classes[blob], SurfaceClass::ambiguous);
  EXPECT_EQ(classes[duplicate], SurfaceClass::isolated);
  EXPECT_EQ(classes.back(), SurfaceClass::isolated);
}

TEST(SurfaceConfiguration, RejectsInvalidInputsAndEnforcesCloudBudget) {
  SurfaceFilterConfig config;
  config.cloud_max_points = 1;
  EXPECT_THROW(classify_cloud_surface(Path(2, Vec3::Ones()), config),
               std::length_error);
  EXPECT_EQ(classify_scan_surface({1.f}, 0, .15, 35, config).front(),
            SurfaceClass::isolated);
  EXPECT_THROW(classify_scan_surface({1.f, 2.f}, 0, .15, 35, config),
               std::invalid_argument);
  config.max_radius_m = NAN;
  EXPECT_THROW(validate_surface_filter_config(config), std::invalid_argument);
  EXPECT_THROW(DepthSurfaceFilter(cv::Mat(), 400, 400, 0, 0, .25, 18., {}),
               std::invalid_argument);
}

TEST(CloudSurface, WithoutTrustedOriginUsesFixedRadiusAtAnyMapTranslation) {
  Path plane;
  for (int x = -1; x <= 1; ++x)
    for (int y = -1; y <= 1; ++y)
      plane.emplace_back(8., .09 * x, .09 * y);
  EXPECT_EQ(classify_cloud_surface(plane, {}, true)[4], SurfaceClass::strong);
  const auto fixed = classify_cloud_surface(plane, {}, false);
  EXPECT_EQ(fixed[4], SurfaceClass::isolated);
  for (auto &point : plane)
    point += Vec3(120., -80., 20.);
  EXPECT_EQ(classify_cloud_surface(plane, {}, false), fixed);
}

} // namespace
} // namespace powerplant
