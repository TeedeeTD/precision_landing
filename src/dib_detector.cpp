#include "hough_rows.hpp"
#include "precision_landing/dib_detector.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <stdexcept>
namespace dib {
namespace {
using P = cv::Point2f;
using Line = cv::Vec3d;
using H = cv::Matx33d;
const Quad unit = {P(0, 0), P(1, 0), P(1, 1), P(0, 1)};
H mapping(const Quad &q) {
  return H(cv::getPerspectiveTransform(unit.data(), q.data()));
}
P at(const H &h, double x, double y) {
  auto p = h * cv::Vec3d(x, y, 1);
  return P(p[0] / p[2], p[1] / p[2]);
}
double sizeOf(const Quad &q) {
  double s = 0;
  for (int i = 0; i < 4; i++)
    s += cv::norm(q[i] - q[(i + 1) % 4]);
  return s / 4;
}
bool inside(P p, cv::Size sz) {
  return p.x >= 0 && p.y >= 0 && p.x <= sz.width - 1 && p.y <= sz.height - 1;
}
bool orient(Quad &q, cv::Size sz) {
  double lo = 1e9, hi = 0, sign = 0;
  for (int i = 0; i < 4; i++) {
    if (!inside(q[i], sz))
      return false;
    P a = q[(i + 1) % 4] - q[i], b = q[(i + 2) % 4] - q[(i + 1) % 4];
    double s = cv::norm(a), cr = a.cross(b);
    if (s < 13 || std::abs(cr) < .38 * s * cv::norm(b) || cr * sign < 0)
      return false;
    sign = cr;
    lo = std::min(lo, s);
    hi = std::max(hi, s);
  }
  if (sign < 0)
    std::reverse(q.begin(), q.end());
  return hi < 2.4 * lo;
}
bool intersect(Line a, Line b, P &p) {
  auto v = a.cross(b);
  if (std::abs(v[2]) < .38)
    return false;
  p = P(v[0] / v[2], v[1] / v[2]);
  return true;
}
// Signed offsets at the image centre avoid duplicate hypotheses near 0/180
// degrees.
std::vector<Line> peaks(const cv::Mat &e, int cap) {
  std::vector<cv::Vec2f> raw;
  int m = std::min(e.cols, e.rows);
  detail::houghRows(e, std::max(7, std::min(23, cvRound(.07 * m))), raw);
  std::vector<Line> out;
  Line c(e.cols * .5, e.rows * .5, 1);
  for (size_t k = 0; k < std::min<size_t>(raw.size(), 900); k++) {
    double t = raw[k][1];
    Line l(std::cos(t), std::sin(t), -raw[k][0]);
    bool dup = false;
    for (auto b : out) {
      double dot = b[0] * l[0] + b[1] * l[1];
      if (std::abs(dot) > std::cos(CV_PI / 45) &&
          std::abs(l.dot(c) - (dot > 0 ? 1 : -1) * b.dot(c)) <
              std::clamp(.018 * m, 2.5, 7.0)) {
        dup = true;
        break;
      }
    }
    if (!dup)
      out.push_back(l);
    if (int(out.size()) == cap)
      break;
  }
  return out;
}
// Strong NMS Sobel edge in a 5x5 window substitutes for dilated Canny on clear
// candidates; ambiguous candidates fall back to the dense Canny band.
struct SupportMap {
  const cv::Mat1b &im, &dense;
  cv::Rect bounds;
  bool sparse;
  inline int gradient(int y, int x, int &gx, int &gy) const {
    auto a = im.ptr<uchar>(y - 1) + x, b = im.ptr<uchar>(y) + x,
         c = im.ptr<uchar>(y + 1) + x;
    gx = (a[1] - a[-1]) + 2 * (b[1] - b[-1]) + (c[1] - c[-1]);
    gy = (c[-1] - a[-1]) + 2 * (c[0] - a[0]) + (c[1] - a[1]);
    return std::abs(gx) + std::abs(gy);
  }
  inline bool strong(int y, int x) const {
    int gx, gy, u, v;
    int m = gradient(y, x, gx, gy);
    if (m <= 150)
      return false;
    const int ay = std::abs(gy) << 15, ax = std::abs(gx), limit = ax * 13573;
    int dx = 1, dy = 0;
    if (ay > limit + (ax << 16)) {
      dx = 0;
      dy = 1;
    } else if (ay >= limit) {
      dy = 1;
      dx = (gx ^ gy) < 0 ? -1 : 1;
    }
    return m > gradient(y - dy, x - dx, u, v) &&
           m >= gradient(y + dy, x + dx, u, v) + int(dx && dy);
  }
  uchar operator()(int y, int x) const {
    if (!bounds.contains({x, y}))
      return 0;
    if (!sparse)
      return dense(y, x);
    const auto b = bounds.tl(), e = bounds.br();
    for (int d = 0; d <= 2; ++d)
      for (int j = std::max(y - d, b.y + 2); j <= std::min(y + d, e.y - 3); ++j)
        for (int i = std::max(x - d, b.x + 2); i <= std::min(x + d, e.x - 3);
             ++i)
          if ((std::abs(x - i) == d || std::abs(y - j) == d) && strong(j, i))
            return 255;
    return 0;
  }
};
// Reject lines crossing the image without enough measured edge segments.
template <class Band>
double coverage(const Quad &q, const Band &band, int minimum = 0) {
  int cnt = 0;
  for (int j = 0; j < 4; j++) {
    int n = 0;
    for (int k = 0; k < 24; k++) {
      auto p = q[j] + (q[(j + 1) % 4] - q[j]) * float((k + .5) / 24);
      n += band(cvRound(p.y), cvRound(p.x)) != 0;
    }
    if (n < 6)
      return 0;
    cnt += n;
    if (minimum && cnt + (3 - j) * 24 < minimum)
      return 0;
  }
  return cnt / 96.;
}
float readCell(const cv::Mat1b &im, const H &h, int x, int y, int n) {
  // Nine interior samples. The outer 30% on each side is masked.
  float sum = 0;
  for (double u : {.3, .5, .7})
    for (double v : {.3, .5, .7}) {
      P p = at(h, (x + u) / n, (y + v) / n);
      if (!inside(p, im.size()))
        return -1;
      sum += im(cvRound(p.y), cvRound(p.x));
    }
  return sum / 9;
}
Hit decode(const cv::Mat1b &im, const Quad &q, int n,
           const std::array<cv::Mat1b, 3> &dict, bool allowSmall = false) {
  Hit fail;
  H h = mapping(q);
  float a[8][8] = {};
  std::vector<float> ref;
  for (int y = 0; y < n; y++)
    for (int x = 0; x < n; x++) {
      if (n == 8 && x >= 3 && x < 5 && y >= 3 && y < 5)
        continue; // child area
      float v = readCell(im, h, x, y, n);
      if (v < 0)
        return fail;
      a[y][x] = v;
      ref.push_back(v);
    }
  std::sort(ref.begin(), ref.end());
  float black = ref[ref.size() / 8], range = ref[ref.size() * 7 / 8] - black;
  if (range < 55)
    return fail;
  double edge = 0, white = 0;
  int ne = 0, nw = 0;
  struct Cell {
    int x, y;
    float value, weight;
  };
  std::vector<Cell> data;
  for (int y = 0; y < n; y++)
    for (int x = 0; x < n; x++) {
      float b = std::clamp((a[y][x] - black) / range, 0.f, 1.f);
      int depth = std::min({x, y, n - 1 - x, n - 1 - y});
      if (depth == 0) {
        edge += b;
        ne++;
      } else if (depth == 1 || n == 6) {
        float conf = std::abs(2 * b - 1);
        data.push_back(
            {x - 1, y - 1, b, conf < .18f ? 0.f : .45f + .55f * conf});
      } else if (depth == 2) {
        white += 1 - b;
        nw++;
      }
    }
  edge /= ne;
  if (nw)
    white /= nw;
  if (edge > .24 || white > .28)
    return fail;
  double best = 2, second = 2;
  int winner = -1, turn = 0, err = 0, used = 0;
  for (int id = (n == 6 ? 2 : 0); id < (n == 6 ? 3 : 2); id++) {
    for (int r = 0; r < 4; r++) {
      double sum = 0, wt = 0;
      int e = 0, u = 0;
      for (auto cell : data) {
        int x = cell.x, y = cell.y;
        for (int j = 0; j < r; j++) {
          int tmp = x;
          x = y;
          y = n - 3 - tmp;
        }
        float d = std::abs(cell.value - dict[id](y, x));
        if (cell.weight > 0) {
          u++;
          e += d > .5f;
        }
        sum += cell.weight * d;
        wt += cell.weight;
      }
      if (wt < (n == 8 ? 13 : 12))
        return fail;
      double loss = sum / wt;
      if (loss < best) {
        second = best;
        best = loss;
        err = e;
        used = u;
        winner = id;
        turn = r;
      } else
        second = std::min(second, loss);
    }
  }
  double cost = best + .68 * edge + .3 * white;
  // Only the small outer marker can use the reserve lane. Limit the
  // uncertainty on the white ring where the apertures project. Do not
  // change the payload or rotation tests. No global relaxation.
  double limit = n == 8 ? .225 : .15;
  if (allowSmall && winner == 0 && cost > limit && second - best >= .20 &&
      best <= .125 && edge <= .21 && white <= .21) {
    double side = 1e10;
    for (int i = 0; i < 4; i++)
      side = std::min(side, cv::norm(q[i] - q[(i + 1) % 4]));
    limit += .017 * std::clamp((32. - side) / 12., 0., 1.);
  }
  if (best > (n == 8 ? .157 : .085) || cost > limit || err > (n == 8 ? 2 : 0) ||
      second - best < .115)
    return fail;
  Hit v;
  v.id = winner;
  v.used = used;
  v.errors = err;
  v.cost = cost;
  v.gap = second - best;
  for (int i = 0; i < 4; i++)
    v.corners[i] = q[(i + turn) % 4];
  v.center = at(h, .5, .5);
  return v;
}
// Fit a robust line to local intensity transitions on each visible side.
// Missing intervals at bar crossings do not contribute to the fit.
bool snapEdges(const cv::Mat1b &im, Quad &q, bool broad = false,
               bool *clipped = nullptr) {
  double len = sizeOf(q);
  int radius = std::clamp(int(len * .037), 2, 8);
  if (broad)
    radius = std::clamp(int(.11 * len), 4, 14);
  Line lines[4];
  for (int i = 0; i < 4; i++) {
    P start = q[i], d = q[(i + 1) % 4] - start;
    P inward(-d.y / cv::norm(d), d.x / cv::norm(d));
    std::vector<P> obs;
    for (int k = 0; k < 48; k++) {
      P c = start + d * ((k + .5f) / 48.f);
      auto gray = [&](float t) {
        P p = c + inward * t;
        if (p.x < 0 || p.y < 0 || p.x >= im.cols - 1 || p.y >= im.rows - 1)
          return -1.f;
        int x = int(p.x), y = int(p.y);
        float u = p.x - x, v = p.y - y;
        return (1 - v) * ((1 - u) * im(y, x) + u * im(y, x + 1)) +
               v * ((1 - u) * im(y + 1, x) + u * im(y + 1, x + 1));
      };
      // If a Hough line joins two unrelated segments, its endpoints
      // can be outside the narrow refinement window. Search for a
      // white-to-black transition, without crossing a missing pixel.
      if (broad) {
        float peak = 0, pos = 0;
        for (float j = -radius; j <= radius; j += .5f) {
          float a = gray(j - 1), b = gray(j + 1);
          if (a < 0 || b < 0)
            continue;
          float v = a - b - 2 * std::abs(j);
          if (v > peak) {
            peak = v;
            pos = j;
          }
        }
        if (peak >= 70)
          obs.push_back(c + inward * pos);
        continue;
      }
      float hi = gray(-radius), lo = gray(radius);
      if (lo < 0 || hi - lo < 70)
        continue;
      float mid = .5f * (hi + lo), prev = hi;
      for (float j = -radius + .5f; j <= radius; j += .5f) {
        float next = gray(j);
        if (prev >= mid && next < mid) {
          obs.push_back(c + inward *
                                (j - .5f + .5f * (prev - mid) / (prev - next)));
          break;
        }
        prev = next;
      }
    }
    if (obs.size() < 15)
      return false;
    cv::Vec4f f;
    cv::fitLine(obs, f, cv::DIST_HUBER, 0, .01, .001);
    lines[i] = Line(-f[1], f[0], f[1] * f[2] - f[0] * f[3]);
  }
  Quad snapped;
  for (int i = 0; i < 4; i++) {
    if (!intersect(lines[(i + 3) % 4], lines[i], snapped[i]) ||
        cv::norm(q[i] - snapped[i]) > radius * 1.6)
      return false;
  }
  if (clipped)
    for (P p : snapped)
      // Pixel centres are integer. Keep the original in-frame estimate if a
      // fit is within the footprint of the last pixel. Never output a corner
      // outside the image, even in this half-pixel uncertainty band.
      if (p.x < -.5f || p.y < -.5f || p.x > im.cols - .5f ||
          p.y > im.rows - .5f)
        *clipped = true;
  if (!orient(snapped, im.size()))
    return false;
  q = snapped;
  return true;
}
// Sample only the central part of each cell. The four outer corners and the
// central child are excluded. This avoids hole edges and the ID 2 payload.
float sample(const cv::Mat1b &im, P p) {
  if (!inside(p, im.size()))
    return -1;
  int x = int(p.x), y = int(p.y);
  int r = std::min(x + 1, im.cols - 1), b = std::min(y + 1, im.rows - 1);
  float u = p.x - x, v = p.y - y;
  return (1 - v) * ((1 - u) * im(y, x) + u * im(y, r)) +
         v * ((1 - u) * im(b, x) + u * im(b, r));
}

// A parent only nominates a region. Require the child's own border,
// contrast, binary code and rotation to agree with the dictionary.
template <class Band>
Hit guidedMiddle(const cv::Mat1b &im, const Hit &anchor, double ratio,
                 const std::array<cv::Mat1b, 3> &dict, const Band &band) {
  H a = mapping(anchor.corners);
  Quad q;
  for (int i = 0; i < 4; i++) {
    P c = unit[i] - P(.5, .5);
    q[i] = at(a, .5 + ratio * c.x, .5 + ratio * c.y);
  }
  if (!orient(q, im.size()))
    return {};
  // Extrapolation from a smaller marker requires observed edge fits.
  if (ratio > 1 && !snapEdges(im, q))
    return {};
  double support = coverage(q, band);
  if (support < .68)
    return {};
  auto h = mapping(q);
  struct Cell {
    int x, y;
    double b;
  };
  std::vector<Cell> data;
  double black = 0, white = 0;
  for (int y = 0; y < 8; y++)
    for (int x = 0; x < 8; x++) {
      int dx = std::min(x, 7 - x), dy = std::min(y, 7 - y),
          depth = std::min(dx, dy);
      if (depth == 3 || (!dx && !dy))
        continue;
      double value = 0;
      for (double u : {.39, .61})
        for (double v : {.39, .61}) {
          float g = sample(im, at(h, (x + u) / 8, (y + v) / 8));
          if (g < 0)
            return {};
          value += .25 * g;
        }
      if (!depth)
        black += value / 24;
      else if (depth == 2)
        white += value / 12;
      else
        data.push_back({x - 1, y - 1, value});
    }
  if (white - black < 65)
    return {};
  double mid = (white + black) * .5, cost = 0, alternative = 1;
  int errors = 0;
  for (int id : {0, 1})
    for (int rot = 0; rot < 4; rot++) {
      double loss = 0;
      int err = 0;
      for (auto c : data) {
        int x = c.x, y = c.y;
        for (int i = 0; i < rot; i++) {
          int tmp = x;
          x = y;
          y = 5 - tmp;
        }
        int bit = dict[id](y, x);
        err += int(c.b > mid) != bit;
        loss += std::abs(std::clamp((c.b - black) / (white - black), 0., 1.) -
                         bit) /
                20;
      }
      if (id == 1 && rot == 0) {
        cost = loss;
        errors = err;
      } else
        alternative = std::min(alternative, loss);
    }
  if (errors > 2 || cost > .22 || alternative - cost < .115)
    return {};
  Hit v;
  v.id = 1;
  v.source = anchor.id == 0 ? "parent-verified" : "child-verified";
  v.corners = q;
  v.center = at(h, .5, .5);
  v.used = 20;
  v.errors = errors;
  v.gap = alternative - cost;
  v.cost = cost;
  v.support = support;
  return v;
}

// Predict high-contrast grid junctions from the decoded template, refine local
// observations, and require distributed RANSAC inliers before moving the quad.
void refine(const cv::Mat1b &im, Hit &v, const std::array<cv::Mat1b, 3> &dict) {
  int n = v.id == 2 ? 6 : 8;
  auto h = mapping(v.corners);
  double pitch = sizeOf(v.corners) / n;
  if (pitch < 4.5)
    return;
  int win = std::clamp(int(.23 * pitch), 2, 6);
  std::vector<P> local, obs;
  auto bit = [&](int x, int y) -> int {
    if (x < 0 || y < 0 || x >= n || y >= n)
      return 1;
    if (!x || !y || x == n - 1 || y == n - 1)
      return 0;
    return dict[v.id](y - 1, x - 1);
  };
  for (int y = 0; y <= n; y++)
    for (int x = 0; x <= n; x++) {
      if (n == 8 && x >= 3 && x <= 5 && y >= 3 && y <= 5)
        continue;
      if (bit(x - 1, y - 1) + bit(x, y) == bit(x - 1, y) + bit(x, y - 1))
        continue;
      P uv(x / float(n), y / float(n)), p = at(h, uv.x, uv.y);
      if (p.x <= win + 1 || p.y <= win + 1 || p.x >= im.cols - win - 2 ||
          p.y >= im.rows - win - 2)
        continue;
      auto roi = im(cv::Rect(cvRound(p.x) - win, cvRound(p.y) - win,
                             2 * win + 1, 2 * win + 1));
      double a, b;
      cv::minMaxLoc(roi, &a, &b);
      if (b - a < 50)
        continue;
      local.push_back(uv);
      obs.push_back(p);
    }
  if (obs.size() < 7)
    return;
  cv::cornerSubPix(im, obs, {win, win}, {-1, -1},
                   {cv::TermCriteria::EPS | cv::TermCriteria::COUNT, 20, .01});
  std::vector<uchar> in;
  cv::Mat m = cv::findHomography(local, obs, cv::RANSAC,
                                 std::clamp(.09 * pitch, .85, 1.6), in);
  if (m.empty() || cv::countNonZero(in) < 7)
    return;
  std::vector<P> pts;
  for (size_t k = 0; k < in.size(); k++)
    if (in[k])
      pts.push_back(local[k]);
  std::vector<P> hull;
  cv::convexHull(pts, hull);
  if (cv::contourArea(hull) < .32)
    return;
  Quad q;
  for (int i = 0; i < 4; i++) {
    q[i] = at(H(m), unit[i].x, unit[i].y);
    if (cv::norm(q[i] - v.corners[i]) > std::max(2.5, .15 * pitch))
      return;
  }
  if (!orient(q, im.size()))
    return;
  Hit test = decode(im, q, n, dict);
  if (test.id != v.id || test.cost > v.cost + .02 ||
      cv::norm(test.corners[0] - q[0]) > .01)
    return;
  test.source = v.source;
  test.support = v.support;
  test.inliers = int(pts.size());
  v = test;
}
// Half-scale intensity mask proposes candidate outlines; all edge fitting,
// decoding, and coverage checks still run on full-resolution pixels.
std::vector<Hit> pyramidSearch(const cv::Mat1b &im,
                               const std::array<cv::Mat1b, 3> &bits,
                               int phase = 0) {
  struct Workspace {
    cv::Mat1b reduced, ink, mask, opened, joined, band, binary, edges;
    std::array<cv::Mat1b, 8> pool;
    void bind(cv::Mat1b &view, size_t slot, cv::Size size) {
      auto &backing = pool.at(slot);
      if (backing.total() < size_t(size.area()))
        backing.create((size.height + 31) & ~31, (size.width + 31) & ~31);
      view = cv::Mat1b(size.height, size.width, backing.data);
    }
  };
  static thread_local Workspace work;
  auto input = im(
      cv::Rect(phase, phase, (im.cols - phase) & ~1, (im.rows - phase) & ~1));
  const cv::Size half(input.cols / 2, input.rows / 2);
  work.bind(work.reduced, 0, half);
  work.bind(work.ink, 1, half);
  auto &coarse = work.reduced;
  auto &ink = work.ink;
  cv::resize(input, coarse, {}, .5, .5, cv::INTER_AREA);
  double lo = 0, hi = 0;
  cv::minMaxLoc(coarse, &lo, &hi);
  if (hi - lo < 55)
    return {};
  cv::threshold(coarse, ink, lo + .30 * (hi - lo), 255, cv::THRESH_BINARY_INV);
  auto box = cv::boundingRect(ink);
  if (box.width < 11 || box.height < 11)
    return {};
  std::vector<Quad> proposals;
  proposals.reserve(12);
  work.bind(work.opened, 3, ink.size());
  auto propose = [&](const std::vector<cv::Point> &points) {
    if (points.size() < 4 || proposals.size() >= 6)
      return;
    std::vector<cv::Point> hull, poly;
    cv::convexHull(points, hull);
    if (cv::contourArea(hull) < 100)
      return;
    cv::approxPolyDP(hull, poly, .022 * cv::arcLength(hull, true), true);
    if (poly.size() != 4)
      return;
    Quad q;
    for (int i = 0; i < 4; ++i) {
      auto p = poly[i];
      if (!p.x || !p.y || p.x >= ink.cols - 1 || p.y >= ink.rows - 1)
        return;
      q[i] = P((p.x + .5f) * 2.f - .5f + phase,
               (p.y + .5f) * 2.f - .5f + phase);
    }
    if (orient(q, im.size()) && sizeOf(q) >= 22)
      proposals.push_back(q);
  };
  if (box.x > 0 && box.y > 0 && box.br().x < ink.cols &&
      box.br().y < ink.rows) {
    cv::Mat1b clean = ink;
    const int width = std::min(box.width, box.height);
    if (width >= 64) {
      int radius = std::clamp(cvRound(.012 * width), 1, 6);
      auto area = (box + cv::Size(4 * radius, 4 * radius) -
                   cv::Point(2 * radius, 2 * radius)) &
                  cv::Rect(0, 0, ink.cols, ink.rows);
      clean = work.opened;
      cv::morphologyEx(ink(area), clean(area), cv::MORPH_OPEN, cv::Mat(),
                       {-1, -1}, radius);
    }
    std::vector<cv::Point> pts;
    pts.reserve(2 * size_t(box.height));
    for (int y = box.y; y < box.br().y; ++y) {
      auto row = clean[y];
      int a = box.x, b = box.br().x - 1;
      while (a <= b && !row[a])
        ++a;
      if (a > b)
        continue;
      while (b > a && !row[b])
        --b;
      pts.emplace_back(a, y);
      pts.emplace_back(b, y);
    }
    propose(pts);
  }
  auto collectRemaining = [&]() -> bool {
    if (proposals.empty() || box.height > .60 * ink.rows) {
      auto &joined = work.joined;
      work.bind(joined, 4, ink.size());
      cv::morphologyEx(ink, joined, cv::MORPH_CLOSE, cv::Mat(), {-1, -1}, 3);
      std::vector<std::vector<cv::Point>> contours;
      cv::findContours(joined, contours, cv::RETR_LIST, cv::CHAIN_APPROX_SIMPLE);
      if (contours.size() > 2048)
        return false;
      std::vector<std::pair<double, int>> order;
      for (int i = 0; i < int(contours.size()); ++i) {
        double area = cv::contourArea(contours[i]);
        if (area >= 100)
          order.emplace_back(-area, i);
      }
      std::sort(order.begin(), order.end());
      for (auto item : order)
        propose(contours[item.second]);
    }
    if (box.height > .48 * ink.rows) {
      auto &clean = work.opened;
      const int radius =
          std::clamp(cvRound(.012 * std::min(box.width, box.height)), 1, 5);
      cv::morphologyEx(ink, clean, cv::MORPH_OPEN, cv::Mat(), {-1, -1}, radius);
      cv::morphologyEx(clean, clean, cv::MORPH_CLOSE, cv::Mat(), {-1, -1}, 1);
      std::vector<std::vector<cv::Point>> pieces;
      cv::findContours(clean, pieces, cv::RETR_LIST, cv::CHAIN_APPROX_SIMPLE);
      if (pieces.size() < 1024) {
        std::vector<std::pair<double, int>> ranked;
        for (int i = 0; i < int(pieces.size()); i++) {
          double area = cv::contourArea(pieces[i]);
          if (area >= 225)
            ranked.emplace_back(-area, i);
        }
        std::sort(ranked.begin(), ranked.end());
        for (auto item : ranked)
          propose(pieces[item.second]);
      }
    }
    if (box.height > .55 * ink.rows && im.total() >= 300000 &&
        proposals.size() < 6) {
      std::vector<std::vector<cv::Point>> inner;
      cv::findContours(ink, inner, cv::RETR_LIST, cv::CHAIN_APPROX_SIMPLE);
      if (inner.size() < 256)
        for (auto &cnt : inner) {
          auto bounds = cv::boundingRect(cnt);
          if (std::min(bounds.width, bounds.height) < 10 ||
              std::max(bounds.width, bounds.height) > .22 * ink.rows)
            continue;
          propose(cnt);
        }
    }
    return true;
  };
  bool deferred = !proposals.empty() && box.height > .48 * ink.rows;
  if (!deferred && !collectRemaining())
    return {};
  size_t directCount = proposals.size();
  const bool clippedScene = box.height > .55 * ink.rows;
  auto projectParents = [&](bool refit) {
    const size_t limit = proposals.size() + (refit ? 3 : 4);
    for (size_t i = 0; i < directCount && proposals.size() < limit; ++i) {
      auto child = proposals[i];
      if (sizeOf(child) > (refit ? .115 : .19) * std::min(im.rows, im.cols))
        continue;
      if (refit) {
        if (!snapEdges(im, child, true))
          continue;
        snapEdges(im, child, false);
      }
      P center{};
      for (auto p : child)
        center += .25f * p;
      Quad parent;
      for (int j = 0; j < 4; ++j)
        parent[j] = center + 4.f * (child[j] - center);
      if (orient(parent, im.size()))
        proposals.push_back(parent);
    }
  };
  if (!deferred && clippedScene)
    projectParents(false);
  auto projectInner = [&]() {
    const auto count = proposals.size();
    for (size_t i = 0; i < directCount && proposals.size() < count + 3; i++) {
      auto child = proposals[i];
      if (sizeOf(child) < 18 ||
          sizeOf(child) > .19 * std::min(im.rows, im.cols))
        continue;
      if (!snapEdges(im, child, true))
        continue;
      snapEdges(im, child, false);
      auto small = decode(im, child, 6, bits);
      if (small.id != 2)
        continue;
      auto h = mapping(child);
      Quad parent;
      for (int j = 0; j < 4; j++)
        parent[j] = at(h, 4 * unit[j].x - 1.5, 4 * unit[j].y - 1.5);
      if (orient(parent, im.size()))
        proposals.push_back(parent);
    }
  };
  auto clippedSeeds = [&]() {
    cv::Mat1b &mask = work.opened;
    cv::morphologyEx(ink, mask, cv::MORPH_OPEN, cv::Mat(), {-1, -1},
                     std::clamp(cvRound(.012 * ink.rows), 2, 9));
    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(mask, contours, cv::RETR_EXTERNAL,
                     cv::CHAIN_APPROX_SIMPLE);
    const size_t limit = proposals.size() + 4;
    for (auto &seq : contours) {
      if (seq.size() < 4 || proposals.size() >= limit)
        continue;
      auto bb = cv::boundingRect(seq);
      if (bb.height < .42 * ink.rows || bb.width < .38 * ink.rows)
        continue;
      auto box2 = cv::minAreaRect(seq);
      if (std::min(box2.size.width, box2.size.height) <
          .75 * std::max(box2.size.width, box2.size.height))
        continue;
      Quad outer;
      box2.points(outer.data());
      for (auto &p : outer)
        p = p * 2.f + P(.5f + phase, .5f + phase);
      Quad middle;
      const P mid = box2.center * 2.f + P(.5f + phase, .5f + phase);
      for (int j = 0; j < 4; j++)
        middle[j] = mid + (outer[j] - mid) * .25f;
      for (auto &p : outer) {
        p.x = std::clamp(p.x, 0.f, float(im.cols - 1));
        p.y = std::clamp(p.y, 0.f, float(im.rows - 1));
      }
      if (orient(outer, im.size()))
        proposals.push_back(outer);
      if (orient(middle, im.size()))
        proposals.push_back(middle);
    }
  };
  size_t clippedFirst = std::numeric_limits<size_t>::max();
  bool allowClipped = clippedScene && im.total() >= 300000;
  bool allowProjective = allowClipped;
  bool allowRefit = clippedScene;
  for (size_t index = 0;; ++index) {
    if (index == proposals.size()) {
      if (deferred) {
        deferred = false;
        if (!collectRemaining())
          return {};
        directCount = proposals.size();
        if (clippedScene)
          projectParents(false);
      }
      if (index == proposals.size() && allowProjective) {
        allowProjective = false;
        projectInner();
      }
      if (index == proposals.size() && allowRefit) {
        allowRefit = false;
        projectParents(true);
      }
      if (index == proposals.size() && allowClipped) {
        allowClipped = false;
        clippedFirst = proposals.size();
        clippedSeeds();
      }
      if (index == proposals.size())
        break;
    }
    auto q = proposals[index];
    auto bb = cv::boundingRect(std::vector<P>(q.begin(), q.end()));
    const int halo = std::clamp(cvRound(.08 * sizeOf(q)), 9, 36);
    auto patch = (bb + cv::Size(halo * 2, halo * 2) - cv::Point(halo, halo)) &
                 cv::Rect(0, 0, im.cols, im.rows);
    cv::Mat1b pixels = im(patch);
    cv::Point origin = patch.tl();
    for (auto &p : q)
      p -= P(origin);
    if (sizeOf(q) < 160) {
      auto &mask = work.mask;
      work.bind(mask, 2, pixels.size());
      double dark = 0, light = 0;
      cv::minMaxLoc(pixels, &dark, &light);
      cv::threshold(pixels, mask, dark + .30 * (light - dark), 255,
                    cv::THRESH_BINARY_INV);
      if (sizeOf(q) >= 75)
        cv::morphologyEx(mask, mask, cv::MORPH_OPEN, cv::Mat(), {-1, -1}, 1);
      std::vector<cv::Point> ends;
      ends.reserve(2 * size_t(mask.rows));
      for (int y = 0; y < mask.rows; y++) {
        const auto row = mask[y];
        int l = 0, h = mask.cols - 1;
        while (l <= h && !row[l])
          ++l;
        if (l > h)
          continue;
        while (h > l && !row[h])
          --h;
        ends.emplace_back(l, y);
        ends.emplace_back(h, y);
      }
      if (ends.size() > 8) {
        std::vector<cv::Point> hull, poly;
        cv::convexHull(ends, hull);
        cv::approxPolyDP(hull, poly, .022 * cv::arcLength(hull, true), true);
        if (poly.size() == 4) {
          Quad exact = {P(poly[0]), P(poly[1]), P(poly[2]), P(poly[3])};
          if (orient(exact, pixels.size()) &&
              std::abs(sizeOf(exact) - sizeOf(q)) <
                  std::max(4., .08 * sizeOf(q)))
            q = exact;
        }
      }
    }
    if (index >= directCount) {
      if (!snapEdges(pixels, q, true))
        continue;
      snapEdges(pixels, q, false);
    } else if (!snapEdges(pixels, q, false) && !snapEdges(pixels, q, true))
      continue;
    Hit v = decode(pixels, q, 8, bits);
    if (v.id < 0 || v.cost > .20 || v.gap < .14)
      continue;
    if (v.id == 1) {
      H m = mapping(v.corners);
      Quad parent;
      bool parentVisible = true;
      for (int i = 0; i < 4; ++i) {
        parent[i] = at(m, 4 * unit[i].x - 1.5, 4 * unit[i].y - 1.5) + P(origin);
        parentVisible &= parent[i].x >= -8.f && parent[i].y >= -8.f &&
                         parent[i].x <= im.cols - 1 + 8.f &&
                         parent[i].y <= im.rows - 1 + 8.f;
      }
      if (parentVisible) {
        bool p0Clipped = false;
        if (orient(parent, im.size()) &&
            (snapEdges(im, parent, true, &p0Clipped) ||
             snapEdges(im, parent, false, &p0Clipped)) &&
            !p0Clipped) {
          snapEdges(im, parent, false, &p0Clipped);
          if (!p0Clipped) {
            auto h0 = decode(im, parent, 8, bits);
            if (h0.id == 0 && h0.cost <= .20 && h0.gap >= .14)
              continue;
          }
        }
      }
    }
    const int pad = 16;
    auto r = (cv::boundingRect(std::vector<P>(q.begin(), q.end())) +
              cv::Size(2 * pad, 2 * pad) - cv::Point(pad, pad)) &
             cv::Rect(0, 0, pixels.cols, pixels.rows);
    SupportMap band{pixels, work.band, r, true};
    v.support = coverage(v.corners, band);
    if (v.support < .86) {
      band.sparse = false;
      work.bind(work.edges, 7, r.size());
      work.bind(work.band, 5, pixels.size());
      cv::Canny(pixels(r), work.edges, 50, 150);
      if (r.area() != pixels.rows * pixels.cols)
        work.band.setTo(0);
      cv::dilate(work.edges, work.band(r), cv::Mat(), {-1, -1}, 2);
      v.support = coverage(v.corners, band);
    }
    if (v.support < .72)
      continue;
    auto &binary = work.binary;
    work.bind(binary, 6, pixels.size());
    cv::threshold(pixels, binary, 0, 255,
                  cv::THRESH_BINARY_INV | cv::THRESH_OTSU);
    struct NativeBuffers {
      std::vector<std::vector<cv::Point>> contours;
      std::vector<cv::Point> hull, poly;
    };
    static thread_local NativeBuffers buf;
    cv::findContours(binary(r), buf.contours, cv::RETR_LIST,
                     cv::CHAIN_APPROX_SIMPLE, r.tl());
    Hit native;
    for (const auto &contour : buf.contours) {
      if (contour.size() < 4)
        continue;
      auto b = cv::boundingRect(contour);
      if (b.width < r.width * .35 || b.height < r.height * .35 ||
          cv::contourArea(contour) < 155)
        continue;
      cv::convexHull(contour, buf.hull);
      cv::approxPolyDP(buf.hull, buf.poly, .018 * cv::arcLength(buf.hull, true),
                       true);
      if (buf.poly.size() != 4)
        continue;
      Quad original = {P(buf.poly[0]), P(buf.poly[1]), P(buf.poly[2]),
                       P(buf.poly[3])};
      if (!orient(original, pixels.size()))
        continue;
      double sup = coverage(original, band, 82);
      if (sup < .85)
        continue;
      auto candidate = decode(pixels, original, 8, bits);
      if (candidate.id != v.id || candidate.cost > .14 || candidate.gap < .14)
        continue;
      bool consistent = true;
      for (int j = 0; j < 4; j++)
        if (cv::norm(candidate.corners[j] - v.corners[j]) >
            std::max(2.5, .035 * sizeOf(q))) {
          consistent = false;
          break;
        }
      if (!consistent)
        continue;
      candidate.support = sup;
      if (native.id < 0 ||
          candidate.cost - .065 * sup < native.cost - .065 * native.support)
        native = candidate;
    }
    if (native.id == v.id)
      v = native;
    v.source = "pyramid";
    if (sizeOf(v.corners) >= 90)
      refine(pixels, v, bits);
    Quad aligned = v.corners;
    bool clipped = false;
    if (snapEdges(pixels, aligned, false, &clipped)) {
      auto improved = decode(pixels, aligned, 8, bits);
      if (improved.id == v.id && improved.cost < v.cost + .01 &&
          cv::norm(improved.corners[0] - aligned[0]) < .01) {
        improved.inliers = v.inliers;
        improved.source = v.source;
        v = improved;
      }
    }
    if (clipped)
      continue;
    if (v.id == 0 && sizeOf(v.corners) < 65) {
      Quad recentered = v.corners;
      if (snapEdges(pixels, recentered, true)) {
        snapEdges(pixels, recentered, false);
        auto verified = decode(pixels, recentered, 8, bits);
        if (verified.id == v.id && verified.cost <= .20 &&
            verified.gap >= .14 &&
            cv::norm(verified.corners[0] - recentered[0]) < .01 &&
            coverage(recentered, band) >= .72) {
          verified.source = v.source;
          v = verified;
        }
      }
    }
    if (index >= clippedFirst && v.id == 0) {
      bool touches = false;
      for (auto point : v.corners) {
        const P p = point + P(origin);
        touches |= p.x < .5f || p.y < .5f || p.x > im.cols - 1.5f ||
                   p.y > im.rows - 1.5f;
      }
      if (touches) {
        Hit child = guidedMiddle(pixels, v, .25, bits, band);
        if (child.id != 1)
          continue;
        auto middle = child.corners;
        if (!snapEdges(pixels, middle, false) &&
            !snapEdges(pixels, middle, true))
          continue;
        auto checked = decode(pixels, middle, 8, bits);
        if (checked.id != 1 || cv::norm(checked.corners[0] - middle[0]) > .01)
          continue;
        checked.source = "middle-refit";
        v = checked;
      }
    }
    v.support = coverage(v.corners, band);
    if (v.support < .72 || v.cost > .20 || v.gap < .14)
      continue;
    std::vector<Hit> out{v};
    if (v.id == 0) {
      auto mid = guidedMiddle(pixels, v, .25, bits, band);
      if (mid.id == 1)
        out.push_back(mid);
    }
    H m = mapping(v.corners);
    double ratio = v.id == 0 ? .0625 : .25;
    Quad inner;
    for (int i = 0; i < 4; i++)
      inner[i] =
          at(m, .5 + ratio * (unit[i].x - .5), .5 + ratio * (unit[i].y - .5));
    double innerVotes = 0.;
    if (orient(inner, pixels.size()) &&
        (innerVotes = coverage(inner, band, 74)) >= .77) {
      auto child = decode(pixels, inner, 6, bits);
      if (child.id == 2 && cv::norm(child.corners[0] - inner[0]) < .01) {
        child.support = innerVotes;
        child.source = "inner-verified";
        out.push_back(child);
      }
    }
    for (auto &hit : out) {
      for (auto &c : hit.corners)
        c += P(origin);
      hit.center += P(origin);
      hit.source = "local-" + hit.source;
    }
    return out;
  }
  return {};
}
} // anonymous namespace
Detector::Detector(const std::string &file) {
  cv::FileStorage fs(file, cv::FileStorage::READ);
  if (!fs.isOpened() || fs["fractal_external_id"].empty() ||
      int(fs["fractal_levels"]) != 3 || int(fs["fractal_external_id"]) != 0 ||
      int(fs["mInfoType"]) != 2)
    throw std::runtime_error("Expected a normalized DIB 3-level dictionary");
  for (auto node : fs["markers"]) {
    if (node["id"].empty())
      throw std::runtime_error("Missing id");
    int i = node["id"];
    if (i < 0 || i > 2 || !bits[i].empty())
      throw std::runtime_error("Invalid/duplicate marker id");
    int n = i == 2 ? 4 : 6;
    std::vector<int> b;
    node["bits"] >> b;
    if (int(b.size()) != n * n || node["corners"].size() != 4)
      throw std::runtime_error("Invalid marker dimensions");
    bits[i].create(n, n);
    for (int k = 0; k < n * n; k++) {
      if (b[k] != 0 && b[k] != 1)
        throw std::runtime_error("Non-binary code");
      bits[i](k / n, k % n) = uchar(b[k]);
    }
    scale[i] = std::pow(.25, i);
    for (int j = 0; j < 4; j++) {
      std::vector<double> p;
      node["corners"][j] >> p;
      if (p.size() != 3 ||
          !(std::abs(p[0] - scale[i] * (2 * unit[j].x - 1)) < 1e-6 &&
            std::abs(p[1] - scale[i] * (1 - 2 * unit[j].y)) < 1e-6 &&
            std::abs(p[2]) < 1e-6))
        throw std::runtime_error("Unsupported marker layout");
    }
  }
  for (auto &b : bits)
    if (b.empty())
      throw std::runtime_error("Missing marker");
}
std::vector<Hit> Detector::detect(const cv::Mat &image) const {
  if (image.empty() || image.depth() != CV_8U)
    throw std::invalid_argument("Expected an 8-bit image");
  cv::Mat1b im;
  if (image.channels() == 1)
    im = image;
  else if (image.channels() == 3 || image.channels() == 4)
    cv::cvtColor(image, im, cv::COLOR_BGR2GRAY);
  else
    throw std::invalid_argument("Bad input channels");
  if (std::min(im.cols, im.rows) < 20)
    return {};
  if (im.total() < 300000) {
    double low = 0, high = 0;
    cv::minMaxLoc(im, &low, &high);
    if (high - low < 55)
      return {};
  }
  if (std::min(im.cols, im.rows) >= 160) {
    auto out = pyramidSearch(im, bits, 0);
    if (out.empty() && im.total() >= 300000) {
      double lo = 0, hi = 0;
      cv::minMaxLoc(im, &lo, &hi);
      if (hi - lo >= 55)
        out = pyramidSearch(im, bits, 1);
    }
    if (!out.empty())
      return out;
  }
  cv::Mat1b e, band, binary;
  cv::Canny(im, e, 50, 150);
  cv::dilate(e, band, cv::Mat(), {-1, -1},
             std::min(im.rows, im.cols) > 400 ? 2 : 1);
  std::array<Hit, 3> best, reserve;
  bool outerCacheValid = false, outerCacheVal = false;
  auto submit = [&](Quad q, const char *source, bool extra = false) {
    if (!orient(q, im.size()))
      return;
    double sup = coverage(q, band);
    if (sup < .53)
      return;
    for (int n : {8, 6}) {
      if (n == 6 && sup < .77)
        continue;
      // Additional Hough lines only serve ID 0 and ID 1.
      if (extra && n == 6)
        continue;
      auto v = decode(im, q, n, bits, sup >= .80);
      if (v.id < 0)
        continue;
      v.support = sup;
      v.source = source;
      bool soft = v.id == 0 && v.cost > .225;
      if (extra || soft) {
        if (v.gap < .16 || sup < .70)
          continue;
        v.source += soft ? "-small" : "-extended";
      }
      auto &cur = (extra || soft) ? reserve[v.id] : best[v.id];
      if (cur.id < 0 || v.cost - .065 * sup < cur.cost - .065 * cur.support) {
        cur = v;
        if (!extra && !soft && v.id > 0)
          outerCacheValid = false;
      }
    }
  };
  // Independent contour candidates are particularly useful for the smaller
  // layers.
  cv::threshold(im, binary, 0, 255, cv::THRESH_BINARY_INV | cv::THRESH_OTSU);
  std::vector<std::vector<cv::Point>> contours;
  cv::findContours(binary, contours, cv::RETR_LIST, cv::CHAIN_APPROX_SIMPLE);
  for (const auto &cnt : contours) {
    if (cv::contourArea(cnt) < 155)
      continue;
    std::vector<cv::Point> poly, hull;
    cv::convexHull(cnt, hull);
    cv::approxPolyDP(hull, poly, .018 * cv::arcLength(hull, true), true);
    if (poly.size() == 4)
      submit({P(poly[0]), P(poly[1]), P(poly[2]), P(poly[3])}, "contour");
  }
  auto outerOutOfFrame = [&]() {
    if (outerCacheValid)
      return outerCacheVal;
    outerCacheValid = true;
    int id = best[1].id >= 0 ? 1 : (best[2].id >= 0 ? 2 : -1);
    if (id < 0)
      return outerCacheVal = false;
    const double r = scale[0] / scale[id];
    const float margin = (id == 1 ? 8.0f : 16.0f);
    auto exceeds = [&](const Quad &q) {
      const auto h = mapping(q);
      for (int i = 0; i < 4; i++) {
        P c = unit[i] - P(.5f, .5f);
        P p = at(h, .5 + r * c.x, .5 + r * c.y);
        if (p.x < -margin || p.y < -margin ||
            p.x > im.cols - 1 + margin || p.y > im.rows - 1 + margin)
          return true;
      }
      return false;
    };
    if (!exceeds(best[id].corners))
      return outerCacheVal = false;
    // Refine noisy contour corners before skipping ID 0 search near borders.
    Quad q = best[id].corners;
    snapEdges(im, q);
    return outerCacheVal = exceeds(q);
  };
  auto scan = [&](const cv::Mat1b &edges, int count, double scale,
                  P offset = P()) {
    // Evaluate core Hough lines first; only extend to 30 lines if primary target
    // is still missing (reserve[0]/reserve[1] are unused whenever best[0] exists).
    const bool allowExtra =
        best[0].id < 0 && (!outerOutOfFrame() || best[1].id < 0);
    int cap = allowExtra ? std::max(count, 30) : count;
    auto l = peaks(edges, cap);
    for (auto &line : l)
      line[2] = (line[2] + (line[0] + line[1]) * (scale - 1) * .5) / scale -
                line[0] * offset.x - line[1] * offset.y;
    const int n = int(l.size());
    struct Pair {
      int a, b;
    };
    std::vector<Pair> corePairs, extPairs;
    std::vector<P> cross(n * n);
    std::vector<unsigned char> valid(n * n);
    for (int i = 0; i < n; i++)
      for (int j = i + 1; j < n; j++) {
        if (std::abs(l[i][0] * l[j][0] + l[i][1] * l[j][1]) >= .69) {
          if (j < count)
            corePairs.push_back({i, j});
          else
            extPairs.push_back({i, j});
        }
        P p;
        if (intersect(l[i], l[j], p) && inside(p, im.size())) {
          cross[i * n + j] = cross[j * n + i] = p;
          valid[i * n + j] = valid[j * n + i] = 1;
        }
      }
    const char *srcName = offset == P() ? "hough" : "roi-hough";
    auto evalPair = [&](Pair p1, Pair p2, bool extra) {
      int i = p1.a, j = p1.b, k = p2.a, m = p2.b;
      if (k == i || k == j || m == i || m == j)
        return;
      if (!valid[i * n + k] || !valid[j * n + k] || !valid[j * n + m] ||
          !valid[i * n + m])
        return;
      submit({cross[i * n + k], cross[j * n + k], cross[j * n + m],
              cross[i * n + m]},
             srcName, extra);
    };
    for (size_t a = 0; a < corePairs.size(); a++)
      for (size_t b = a + 1; b < corePairs.size(); b++)
        evalPair(corePairs[a], corePairs[b], false);
    if (!extPairs.empty() && best[0].id < 0 &&
        (!outerOutOfFrame() || best[1].id < 0)) {
      for (auto p1 : corePairs)
        for (auto p2 : extPairs)
          evalPair(p1, p2, true);
      for (size_t a = 0; a < extPairs.size(); a++)
        for (size_t b = a + 1; b < extPairs.size(); b++)
          evalPair(extPairs[a], extPairs[b], true);
    }
  };
  bool mainHoughRan = false;
  auto runHoughSearch = [&](bool runMain) {
    if (runMain && cv::countNonZero(e) < .30 * e.total()) {
      mainHoughRan = true;
      scan(e, std::min(e.rows, e.cols) <= 160 ? 28 : 21, 1.);
    }
    if (best[0].id < 0 && !outerOutOfFrame() && std::max(e.cols, e.rows) < 500 &&
        cv::countNonZero(e) < .29 * e.total()) {
      cv::Mat1b large, edges;
      cv::resize(im, large, {}, 2., 2., cv::INTER_LINEAR);
      cv::Canny(large, edges, 35, 95);
      scan(edges, 24, 2.);
      if (best[0].id < 0 && std::max(im.cols, im.rows) < 160) {
        cv::resize(im, large, {}, 3., 3., cv::INTER_CUBIC);
        cv::Canny(large, edges, 25, 75);
        scan(edges, 26, 3.);
      }
    }
    // Re-vote in compact edge clusters: long rails can dominate a full-frame
    // accumulator.
    if (best[0].id < 0 && !outerOutOfFrame() &&
        std::max(im.rows, im.cols) >= 400) {
      cv::Mat1b blobs;
      cv::dilate(e, blobs, cv::Mat(), {-1, -1}, 4);
      std::vector<std::vector<cv::Point>> groups;
      cv::findContours(blobs, groups, cv::RETR_LIST, cv::CHAIN_APPROX_SIMPLE);
      std::vector<std::pair<double, cv::Rect>> boxes;
      for (auto &g : groups) {
        auto r = cv::boundingRect(g);
        int a = std::max(r.width, r.height), b = std::min(r.width, r.height);
        if (b < 24 || a > 2.5 * b || a > 420)
          continue;
        int count = cv::countNonZero(e(r));
        if (count < b * 3 || count > .31 * r.area())
          continue;
        auto box = cv::Rect(r.x - a / 5, r.y - a / 5, r.width + 2 * (a / 5),
                            r.height + 2 * (a / 5)) &
                   cv::Rect(0, 0, im.cols, im.rows);
        boxes.emplace_back(count / std::sqrt(double(r.area())), box);
      }
      std::sort(boxes.begin(), boxes.end(),
                [](const auto &a, const auto &b) { return a.first > b.first; });
      for (size_t i = 0; i < std::min<size_t>(boxes.size(), 5) && best[0].id < 0;
           i++) {
        auto r = boxes[i].second;
        scan(e(r), 24, 1., P(r.tl()));
        if (best[0].id < 0 && r.width < 280) {
          cv::Mat1b large, edges;
          cv::resize(im(r), large, {}, 2., 2., cv::INTER_LINEAR);
          cv::Canny(large, edges, 35, 95);
          scan(edges, 24, 2., P(r.tl()));
        }
      }
    }
  };
  const bool strongContour =
      (best[0].id == 0 && best[0].cost <= .14 && best[0].support >= .85) ||
      (outerOutOfFrame() && best[1].id == 1 && best[1].cost <= .14 &&
       best[1].support >= .85);
  runHoughSearch(!strongContour);
  auto verify = [&](bool &best0Clipped) {
    // Original candidates take priority. Avoid activating a new large
    // anchor if a smaller layer was already observed independently.
    auto cand = best;
    if (cand[0].id < 0 && cand[1].id < 0 && cand[2].id < 0 && reserve[0].id == 0)
      cand[0] = reserve[0];
    const bool extendedMiddle = cand[1].id < 0 && reserve[1].id == 1;
    if (extendedMiddle)
      cand[1] = reserve[1];
    std::vector<Hit> out;
    for (int idx = 0; idx < 3; ++idx) {
      auto v = cand[idx];
      if (v.id >= 0) {
        if (v.id == 1 && extendedMiddle && !out.empty())
          continue;
        refine(im, v, bits);
        Quad snap = v.corners;
        bool clipped = false;
        bool fitted = snapEdges(im, snap, false, &clipped);
        if (!fitted && !clipped && v.id != 2) {
          fitted = snapEdges(im, snap, true, &clipped);
        }
        if (clipped) {
          if (idx == 0)
            best0Clipped = true;
          best[idx] = Hit{};
          if (idx > 0)
            outerCacheValid = false;
          continue;
        }
        if (fitted) {
          auto improved = decode(im, snap, v.id == 2 ? 6 : 8, bits);
          if (improved.id == v.id && improved.cost < v.cost + .01 &&
              cv::norm(improved.corners[0] - snap[0]) < .01) {
            improved.support = coverage(snap, band);
            improved.source = v.source;
            improved.inliers = v.inliers;
            if (improved.support >= .53)
              v = improved;
          }
        }
        if (!out.empty()) {
          const auto &base = out.front();
          double ratio = scale[v.id] / scale[base.id],
                 tol = std::max(3., .09 * sizeOf(v.corners));
          auto h = mapping(base.corners);
          bool ok = true;
          for (int i = 0; i < 4; i++) {
            P c = unit[i] - P(.5, .5);
            if (cv::norm(at(h, .5 + ratio * c.x, .5 + ratio * c.y) -
                         v.corners[i]) > tol)
              ok = false;
          }
          if (!ok)
            continue;
        }
        out.push_back(v);
      }
    }
    return out;
  };
  bool best0Clipped = false;
  std::vector<Hit> out = verify(best0Clipped);
  if (!mainHoughRan && (out.empty() || (best0Clipped && !outerOutOfFrame()))) {
    runHoughSearch(true);
    out = verify(best0Clipped);
  }
  if (!out.empty() && std::none_of(out.begin(), out.end(),
                                   [](const Hit &v) { return v.id == 1; })) {
    auto v = guidedMiddle(im, out.front(), scale[1] / scale[out.front().id],
                          bits, band);
    if (v.id == 1)
      out.insert(out.begin() + (out.front().id == 0), v);
  }
  // A global Otsu change can turn the inner contour into a pentagon.
  // Recover via the calibrated nested geometry, checking the child's
  // own border, orientation and 16-bit payload independently.
  if (!out.empty() && out.back().id != 2) {
    auto &base = out.front();
    auto h = mapping(base.corners);
    const double factor = scale[2] / scale[base.id];
    Quad q;
    for (int i = 0; i < 4; ++i) {
      auto c = unit[i] - P(.5f, .5f);
      q[i] = at(h, .5 + factor * c.x, .5 + factor * c.y);
    }
    if (orient(q, im.size()) && coverage(q, band) >= .77) {
      auto test = [&](const Quad &quad, const char *source) {
        Hit v = decode(im, quad, 6, bits);
        if (v.id != 2 || cv::norm(v.corners[0] - quad[0]) > .01)
          return false;
        for (int j = 0; j < 4; ++j)
          if (cv::norm(v.corners[j] - q[j]) > std::max(2., .06 * sizeOf(q)))
            return false;
        v.support = coverage(quad, band);
        if (v.support < .77)
          return false;
        v.source = source;
        out.push_back(v);
        return true;
      };
      if (!test(q, "inner-verified")) {
        Quad aligned = q;
        if (snapEdges(im, aligned))
          test(aligned, "inner-edge");
      }
    }
  }
  return out;
}
Pose Detector::pose(const Hit &v, const cv::Matx33d &K, double outer_m) const {
  if (v.id < 0 || v.id > 2 ||
      !(outer_m > 0 && std::isfinite(outer_m) && K(0, 0) > 0 && K(1, 1) > 0))
    throw std::invalid_argument("Bad pose parameters");
  double r = .5 * outer_m * scale[v.id];
  std::vector<cv::Point3d> model = {
      {-r, r, 0}, {r, r, 0}, {r, -r, 0}, {-r, -r, 0}};
  std::vector<cv::Point2d> pixels, proj;
  for (auto p : v.corners)
    pixels.push_back(p);
  Pose p{};
  if (!cv::solvePnP(model, pixels, K, cv::noArray(), p.rvec, p.tvec, false,
                    cv::SOLVEPNP_IPPE_SQUARE) ||
      !(p.tvec[2] > 0))
    throw std::runtime_error("No positive-depth pose");
  cv::solvePnPRefineLM(model, pixels, K, cv::noArray(), p.rvec, p.tvec);
  cv::projectPoints(model, p.rvec, p.tvec, K, cv::noArray(), proj);
  p.reprojection_px = cv::norm(proj, pixels) / 2;
  if (!(p.tvec[2] > 0) || !std::isfinite(p.reprojection_px))
    throw std::runtime_error("Invalid pose");
  return p;
}
} // namespace dib
