#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <opencv2/imgproc.hpp>
#include <vector>
#ifdef __SSE2__
#include <emmintrin.h>
#elif defined(__aarch64__)
#include <arm_neon.h>
#endif
namespace dib::detail {
// V3 only consumes the first 900 maxima. Preserve descending votes and
// the (angle, rho) tie break of the OpenCV 4.10 scalar transform.
inline void houghRows(const cv::Mat &e, int threshold,
                      std::vector<cv::Vec2f> &lines, bool bounded = true) {
  constexpr int bins = 360;
  constexpr float step = float(CV_PI / 360.);
  static const auto trig = [] {
    std::array<cv::Vec2f, bins> table;
    float t = 0;
    for (auto &a : table) {
      a = {float(std::cos(double(t))), float(std::sin(double(t)))};
      t += float(CV_PI / 360.);
    }
    return table;
  }();
  lines.clear();
  std::vector<cv::Point> pts;
  cv::findNonZero(e, pts);
  if (pts.size() <= size_t(threshold))
    return;
  const int radius =
      int(std::ceil(std::hypot(double(e.cols), double(e.rows)))) + 2;
  const int span = 2 * radius + 3;
  // At angle j we need only rows j-2,j-1,j to close the peak test for j-1.
  std::vector<int> history(size_t(span) * 3, 0);
  auto row = [&](int j) {
    return history.data() + ((j + 3) % 3) * span + radius + 1;
  };
  struct Peak {
    int votes, angle, rho;
  };
  std::vector<Peak> hits;
  hits.reserve(1024);
  const size_t count = pts.size();
  std::vector<float> coords(count * 2);
  float *xs = coords.data(), *ys = xs + count;
  for (size_t i = 0; i < count; ++i) {
    xs[i] = float(pts[i].x);
    ys[i] = float(pts[i].y);
  }
  // Votes are computed in original image coordinates. Only the peak
  // search is bounded. Leave halo bins for adjacent-angle comparisons.
  const auto box = bounded ? cv::boundingRect(pts) : cv::Rect();
  for (int j = 0; j <= bins; ++j) {
    int *curr = row(j);
    std::fill(curr - radius, curr + radius + 1, 0);
    if (j < bins) {
      const float c = trig[j][0], s = trig[j][1];
      size_t k = 0;
#if defined(__SSE2__) || defined(__aarch64__)
      for (; k + 4 <= count; k += 4) {
        alignas(16) int rr[4];
#ifdef __SSE2__
        const auto x = _mm_mul_ps(_mm_loadu_ps(xs + k), _mm_set1_ps(c));
        const auto y = _mm_mul_ps(_mm_loadu_ps(ys + k), _mm_set1_ps(s));
        _mm_store_si128(reinterpret_cast<__m128i *>(rr),
                        _mm_cvtps_epi32(_mm_add_ps(x, y)));
#else
        auto x = vmulq_n_f32(vld1q_f32(xs + k), c);
        auto y = vmulq_n_f32(vld1q_f32(ys + k), s);
        vst1q_s32(rr, vcvtnq_s32_f32(vaddq_f32(x, y)));
#endif
        ++curr[rr[0]];
        ++curr[rr[1]];
        ++curr[rr[2]];
        ++curr[rr[3]];
      }
#endif
      for (; k < count; ++k)
        ++curr[cvRound(xs[k] * c + ys[k] * s)];
    }
    if (!j)
      continue;
    const int *mid = row(j - 1), *prev = row(j - 2);
    int left = trig[j - 1][0] < 0 ? -e.cols - 1 : -1;
    int right = radius;
    if (bounded) {
      const float c = trig[j - 1][0], s = trig[j - 1][1];
      const float x0 = c * box.x, x1 = c * box.br().x;
      const float y0 = s * box.y, y1 = s * box.br().y;
      left = std::max(left, cvFloor(std::min(x0, x1) + std::min(y0, y1)) - 2);
      right = std::min(right, cvCeil(std::max(x0, x1) + std::max(y0, y1)) + 2);
    }
    for (int r = left; r <= right; ++r) {
      int v = mid[r];
      if (v <= threshold || v <= mid[r - 1] || v < mid[r + 1] || v <= prev[r] ||
          v < curr[r])
        continue;
      hits.push_back({v, j - 1, r});
    }
  }
  auto better = [](const Peak &a, const Peak &b) {
    if (a.votes != b.votes)
      return a.votes > b.votes;
    if (a.angle != b.angle)
      return a.angle < b.angle;
    return a.rho < b.rho;
  };
  if (hits.size() > 900) {
    std::nth_element(hits.begin(), hits.begin() + 900, hits.end(), better);
    hits.resize(900);
  }
  std::sort(hits.begin(), hits.end(), better);
  lines.reserve(hits.size());
  for (auto &p : hits)
    lines.emplace_back(float(p.rho), step * p.angle);
}
} // namespace dib::detail
