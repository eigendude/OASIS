// Copyright (C) 2026 Garrett Brown
// SPDX-License-Identifier: Apache-2.0
#include "travel.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/video/tracking.hpp>

namespace station::travel
{
namespace
{
#include "calibration.inc"

bool supported(const Exposure& e, const Observation& p, int64_t lock)
{
  return lock > 0 && e.version == 1 && e.generation > 0 && e.ordinal > 0 && e.sequence >= 0 &&
         e.sensor_ns > 0 && e.header_ns > 0 && e.exposure_us > 0 && e.cols == width &&
         e.rows == height && e.format == int(Format::Bt601Full) && e.crop_w > 0 && e.crop_h > 0 &&
         p.reason == Reason::Observed && p.stripes == 1 && p.median_px >= 0 && p.median_px <= .8 &&
         p.worst_px >= p.median_px && p.worst_px <= 2 && p.contrast >= 20 &&
         !std::memcmp(p.registration, registration, sizeof registration) &&
         p.s_m >= observed_span_m[0] && p.s_m <= observed_span_m[1] &&
         p.side_m * 1000 >= track_y_mm + 3 && p.side_m * 1000 <= track_y_mm + 25 && p.u >= 76 &&
         p.u <= 590 && p.v >= 240 && p.v < 370;
}

bool adjacent(const Sample& a, const Sample& b)
{
  const auto& u = a.e;
  const auto& v = b.e;
  // Reject clock steps and intervals outside one reported frame slot.
  // At 1.5 periods the nearest slot count becomes ambiguous.
  if (u.frame_us != v.frame_us && (u.frame_us <= 0 || v.frame_us <= 0))
    return false;
  const auto period = std::max(u.frame_us, v.frame_us);
  if (period < 0 || period > 100000)
    return false;
  for (const auto dt : {v.sensor_ns - u.sensor_ns, v.header_ns - u.header_ns})
    if (dt <= 0 || dt > 100000000 || (period && (dt <= 500 * period || dt >= 1500 * period)))
      return false;
  return a.lock == b.lock && u.generation == v.generation && v.ordinal - u.ordinal == 1 &&
         v.sequence - u.sequence == 1 && v.sensor_ns > u.sensor_ns &&
         v.sensor_ns - u.sensor_ns <= 100000000 && v.header_ns > u.header_ns &&
         v.dropped == u.dropped && v.failed == u.failed && u.crop_x == v.crop_x &&
         u.crop_y == v.crop_y && u.crop_w == v.crop_w && u.crop_h == v.crop_h;
}

double median(std::vector<double> values)
{
  std::sort(values.begin(), values.end());
  return (values[values.size() / 2] + values[(values.size() - 1) / 2]) * .5;
}

// Project both endpoints onto the same side plane. A common longitudinal
// contact offset cancels. Do not difference absolute fixes to derive flow.
double edge(double u, double side)
{
  static const cv::Matx44d inverse = cv::Matx44d(camera_from_T0_mm).inv();
  std::vector<cv::Point2d> input{{u, 291.5 + panel_shift_px}}, output;
  cv::undistortPoints(input, output, cv::Matx33d(K), cv::Vec<double, 5>(D));
  const auto ray = inverse * cv::Vec4d(output[0].x, output[0].y, 1, 0);
  return .001 * (inverse(0, 3) + ray[0] * (side * 1000 - inverse(1, 3)) / ray[1]);
}
} // namespace

std::optional<Sample> crop(const Image& image, const Observation& panel, int64_t lock) noexcept
{
  if (!supported(image.e, panel, lock))
    return {};
  Sample s{image.e, panel, lock, int(panel.u) - 74, 246 + panel_shift_px, {}};
  if (s.x < 0 || s.x + s.cols > width || s.y < 0 || s.y + s.rows > height)
    return {};
  for (int y = 0; y < s.rows; ++y)
    std::memcpy(s.luma.data() + y * s.cols, image.pixels.data() + (s.y + y) * width + s.x, s.cols);
  return s;
}

std::optional<Motion> Tracker::update(const std::optional<Sample>& sample)
{
  auto prior = std::exchange(previous, std::nullopt);
  if (!sample || !supported(sample->e, sample->panel, sample->lock) ||
      sample->x != int(sample->panel.u) - 74 || sample->y != 246 + panel_shift_px)
    return {};
  // A duplicate or clock regression cannot become a replacement anchor.
  if (prior && prior->e.generation == sample->e.generation &&
      (sample->e.sequence <= prior->e.sequence || sample->e.ordinal <= prior->e.ordinal ||
       sample->e.sensor_ns <= prior->e.sensor_ns || sample->e.header_ns <= prior->e.header_ns))
    return {};
  previous = sample;
  if (!prior || !adjacent(*prior, *sample))
    return {};
  auto& a = *prior;
  auto& b = *previous;
  cv::Mat left(a.rows, a.cols, CV_8U, a.luma.data()), right(b.rows, b.cols, CV_8U, b.luma.data());
  cv::Mat mask = cv::Mat::zeros(left.size(), CV_8U);
  // Inside the bright side and stripe, excluding the grille and background.
  const cv::Rect panel(10, 20, 61, 61);
  mask(panel).setTo(255);
  std::vector<cv::Point2f> points, moved, back;
  cv::goodFeaturesToTrack(left, points, 32, .015, 3, mask);
  if (points.size() < 4)
    return {};
  std::vector<uchar> forward, reverse;
  std::vector<float> err, rev;
  cv::calcOpticalFlowPyrLK(left, right, points, moved, forward, err, {15, 15}, 2);
  cv::calcOpticalFlowPyrLK(right, left, moved, back, reverse, rev, {15, 15}, 2);
  Motion m{};
  m.attempted = points.size();
  std::vector<double> shifts;
  for (size_t i = 0; i < points.size(); ++i)
  {
    if (!forward[i] || !reverse[i] || !(err[i] < 20 && rev[i] < 20))
      continue;
    const auto p = points[i], q = moved[i];
    const auto round = cv::norm(p - back[i]);
    if (!(round < .8 && cv::Rect2f(panel).contains(q) && std::abs(p.y - q.y) < 1.5))
      continue;
    // A periodic patch can close both ways at the wrong stripe. Check
    // disjoint peaks at least a half-window away along the travel axis.
    // Keep 15x15 LK support and reject a second peak within 10 percent.
    const cv::Point center(cvRound(q.x), cvRound(q.y));
    cv::Mat patch, scores;
    cv::getRectSubPix(left, {15, 15}, p, patch);
    cv::matchTemplate(right.rowRange(center.y - 7, center.y + 8), patch, scores,
                      cv::TM_CCOEFF_NORMED);
    const int peak = center.x - 7;
    const float match = scores.at<float>(0, peak);
    if (!(match > 0))
      continue;
    bool unique = true;
    for (int j = 0; j < scores.cols; ++j)
      if (std::abs(j - peak) >= 8 && scores.at<float>(0, j) >= .9f * match)
        unique = false;
    if (!unique)
      continue;
    m.reverse.push_back({rev[i], back[i].x + a.x, back[i].y + a.y});
    // Account for the motion of the patch origin in the native frame.
    m.features.push_back({p.x + a.x, p.y + a.y, q.x + b.x, q.y + b.y, err[i], round});
    shifts.push_back(q.x - p.x + (b.x - a.x));
  }
  // Losing a majority is ambiguous even if four survivors agree
  if (shifts.size() < 4 || shifts.size() * 2 <= points.size())
    return {};
  const double dx = median(shifts);
  std::vector<double> errors;
  for (double x : shifts)
    errors.push_back(std::abs(x - dx));
  const auto scatter = median(errors);
  if (!(scatter < .8 && std::abs(b.panel.u - a.panel.u - dx) < 1.5))
    return {};
  // Enforce one motion population. Reject a stationary subgroup when
  // the measured panel moved beyond the existing agreement tolerance.
  for (double x : shifts)
    if (std::abs(x - dx) >= 1.5 || (std::abs(b.panel.u - a.panel.u) >= 1.5 && std::abs(x) < .8))
      return {};
  const double side = .5 * (a.panel.side_m + b.panel.side_m);
  const double origin = edge(a.panel.u, side);
  const double ds = edge(a.panel.u + dx, side) - origin;
  const double step = std::abs(edge(a.panel.u + 1, side) - origin);
  if (!(step > 0 && step < .01 && std::abs(ds - (b.panel.s_m - a.panel.s_m)) < 2 * step))
    return {};
  m.from = a.e;
  m.to = b.e;
  m.previous = a.panel;
  m.current = b.panel;
  m.lock = a.lock;
  m.dt_s = (b.e.sensor_ns - a.e.sensor_ns) * 1e-9;
  m.dx_px = dx;
  m.scatter_m = step * scatter;
  m.displacement_m = ds;
  m.velocity_mps = ds / m.dt_s;
  // One pixel perturbation floor. Shared calibration, timing, lock and
  // placement errors have no measured distribution. Never divide by N.
  const double q = std::pow(step * std::max(1., 1.4826 * scatter), 2);
  m.scale_matrix = {q, q / m.dt_s, q / m.dt_s, q / (m.dt_s * m.dt_s)};
  return m;
}

bool Channel::offer(const Image& image, const Observation& panel, int64_t lock) noexcept
{
  if (ready.load(std::memory_order_acquire))
  {
    missed = true;
    return false;
  }
  slot = crop(image, panel, lock);
  cut = std::exchange(missed, false);
  ready.store(true, std::memory_order_release);
  return true;
}

bool Channel::poll(std::optional<Motion>& motion)
{
  motion.reset();
  if (!ready.load(std::memory_order_acquire))
    return false;
  const auto sample = slot;
  const bool reset = cut;
  ready.store(false, std::memory_order_release);
  if (reset)
    tracker = {};
  motion = tracker.update(sample);
  return true;
}
} // namespace station::travel
