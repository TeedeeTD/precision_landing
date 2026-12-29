#pragma once
#include <array>
#include <opencv2/core.hpp>
#include <string>
#include <vector>
namespace dib {
using Quad = std::array<cv::Point2f, 4>;
struct Hit {
  int id = -1, used = 0, errors = 0, inliers = 0;
  double cost = 1, gap = 0, support = 0;
  Quad corners{}; // canonical TL, TR, BR, BL (not sorted by image position)
  cv::Point2f center;
  std::string source;
};
struct Pose {
  cv::Vec3d rvec, tvec;
  double reprojection_px;
};
class Detector {
public:
  explicit Detector(const std::string &yml);
  // One physical DIB pad. Input must be grayscale or BGR/BGRA, 8 bits/channel.
  std::vector<Hit> detect(const cv::Mat &image) const;
  // Expects undistorted input and its effective K. Diagnostic only.
  Pose pose(const Hit &hit, const cv::Matx33d &K, double outer_m) const;

private:
  std::array<cv::Mat1b, 3> bits;
  std::array<double, 3> scale{};
};
} // namespace dib
