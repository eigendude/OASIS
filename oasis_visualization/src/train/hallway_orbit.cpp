/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "hallway_orbit.hpp"

#include "boxcar_rim.hpp"
#include "hallway_simd.hpp"

#include <algorithm>
#include <atomic>
#include <bit>
#include <cmath>

namespace OASIS::TRAIN
{
namespace
{
// First spare bit above packed BGR, below the inverse depth sort key
constexpr uint64_t BOXCAR = uint64_t{1} << 24;

void DrawBoxcarRim(cv::Mat& image, std::span<const uint64_t> nearest, cv::Rect body)
{
  if (body.empty())
    return;
  const auto bounds = RimBounds(body, image.size());
  cv::Mat scene(bounds.size(), CV_32F), car(bounds.size(), CV_32F);
  for (int y = 0; y < bounds.height; ++y)
  {
    const auto* row = nearest.data() + (bounds.y + y) * image.cols + bounds.x;
    auto* depth = scene.ptr<float>(y);
    auto* coverage = car.ptr<float>(y);
    for (int x = 0; x < bounds.width; ++x)
    {
      depth[x] = std::bit_cast<float>(static_cast<uint32_t>(row[x] >> 32));
      coverage[x] = (row[x] & BOXCAR) ? depth[x] : 0.f;
    }
  }

  // Close gaps between projected samples and ignore enclosed holes. Only
  // the outside edge of the expanded silhouette should carry the stroke.
  cv::Mat expanded;
  cv::dilate(car, expanded, RimBrush());
  const cv::Mat footprint = expanded > 0;
  std::vector<std::vector<cv::Point>> contours;
  cv::findContours(footprint, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
  cv::Mat inside = cv::Mat::zeros(bounds.size(), CV_8U);
  cv::drawContours(inside, contours, -1, 255, cv::FILLED);
  // The tile ends at the outer rim. Treat its surroundings as background
  // even along a flat edge that reaches the tile boundary.
  cv::erode(inside, inside, RimBrush(), {-1, -1}, 1, cv::BORDER_CONSTANT, cv::Scalar());

  // Compare the nearest adjacent car depth with foreground in this view
  cv::Mat modelMm, sceneMm;
  cv::divide(1000., expanded, modelMm, CV_16U);
  cv::divide(1000., scene, sceneMm, CV_16U);
  const cv::Mat rim = footprint & ~inside & (car == 0);
  image(bounds).setTo(RIM_COLOR, rim & ~ForegroundMask(modelMm, sceneMm));
}

// Millimetres. Ignore Kinect near-field spikes and saturated readings.
bool ValidDepth(int mm)
{
  return mm >= 300 && mm <= 4500;
}

int Median(std::vector<int>& readings)
{
  if (readings.empty())
    return 0;
  const auto mid = readings.begin() + readings.size() / 2;
  std::nth_element(readings.begin(), mid, readings.end());
  return *mid;
}

// Project a person's landmarks with the same camera rays as the live
// depth image. Connect them after projection so the strokes stay intact.
struct PoseProjection
{
  const cv::Mat& depth; // Kinect optical millimetres on the rectified grid
  const cv::Matx33f& rays; // Source pixel to destination ray
  cv::Vec3f offset; // Destination projection of the source origin
  const cv::Matx33f& world; // Source pixel to T0 ray
  float eyeY; // Source optical center in T0 metres
  float zScale; // Image width divided by the source focal length
  float fallback; // Optical metres to the desk center when depth is missing

  static bool Visible(const cv::Point3f& p) { return p.x >= 0 && p.x <= 1 && p.y >= 0 && p.y <= 1; }

  // Body Z is hip-relative, in units of image width. Pinhole scale
  // at the hips turns that offset into a fraction of hip distance.
  float RelativeZ(const cv::Point3f& point) const
  {
    return std::isfinite(point.z) ? point.z * zScale : 0.f;
  }

  float HipDepth(const std::vector<cv::Point3f>& body) const
  {
    std::vector<int> samples, hips;
    auto measure = [&](const cv::Point3f& joint)
    {
      if (!Visible(joint))
        return;
      const int u = cvRound(joint.x * (depth.cols - 1));
      const int v = cvRound(joint.y * (depth.rows - 1));
      // Sample approximately one joint radius around the landmark
      constexpr int radius = 5;
      samples.clear();
      for (int y = std::max(0, v - radius); y <= std::min(depth.rows - 1, v + radius); ++y)
        for (int x = std::max(0, u - radius); x <= std::min(depth.cols - 1, u + radius); ++x)
        {
          const int mm = depth.at<uint16_t>(y, x);
          const float rayY = world(1, 0) * x + world(1, 1) * y + world(1, 2);
          if (ValidDepth(mm) && eyeY + rayY * (mm * .001f) > WALL_Y)
            samples.push_back(mm);
        }
      // A few distant returns can flicker at the edge of depth coverage.
      // Require a majority of the joint's patch before trusting its median.
      constexpr int diameter = 2 * radius + 1;
      if (samples.size() <= diameter * diameter / 2)
        return;
      const float ratio = 1.f + RelativeZ(joint);
      if (ratio > 0)
      {
        const float mm = Median(samples) / ratio;
        if (mm >= 300 && mm <= 4500)
          hips.push_back(cvRound(mm));
      }
    };

    // Shoulders and hips in MediaPipe order, then any supported joints
    for (size_t i : {11, 12, 23, 24})
      if (i < body.size())
        measure(body[i]);
    if (hips.empty())
      for (const auto& point : body)
        measure(point);
    return hips.empty() ? fallback : Median(hips) * .001f;
  }

  void Draw(cv::Mat& image, const POSE::Person& person) const
  {
    const float w = image.cols - 1, h = image.rows - 1;
    const float hips = HipDepth(person.body);
    auto project = [&](std::vector<cv::Point3f>& points, float origin)
    {
      for (auto& uv : points)
      {
        if (!Visible(uv))
          continue;
        const float z = hips * (1.f + origin + RelativeZ(uv));
        const auto p = offset + (rays * cv::Vec3f(uv.x * w, uv.y * h, 1)) * z;
        // Clip both optical cameras at the renderer's 5 cm near plane
        if (z < .05f || p[2] < .05f)
        {
          uv.x = uv.y = -1;
          continue;
        }
        uv.x = p[0] / p[2] / w;
        uv.y = p[1] / p[2] / h;
      }
    };
    auto projected = person;
    project(projected.body, 0);
    // Face and hand outputs have independent origins. Align the nose
    // tip and each wrist to its corresponding body joint in depth.
    auto detail = [&](std::vector<cv::Point3f>& points, size_t anchor, size_t joint)
    {
      if (anchor < points.size() && joint < person.body.size())
        project(points, RelativeZ(person.body[joint]) - RelativeZ(points[anchor]));
    };
    detail(projected.face, 1, 0);
    detail(projected.leftHand, 0, 15);
    detail(projected.rightHand, 0, 16);
    POSE::DrawPose(image, projected);
  }
};
} // namespace

HallwayOrbit::HallwayOrbit(const cv::Affine3d& fromT0,
                           std::span<const cv::Affine3d, 3> desks,
                           const Lens& lens,
                           std::shared_ptr<HallwayGpu> gpu)
  : m_gpu(std::move(gpu)), m_home(fromT0), m_lens(lens)
{
  std::copy(desks.begin(), desks.end(), m_desks.begin());
  for (const auto& desk : m_desks)
    m_center += desk.translation();
  m_center *= 1. / m_desks.size();
}

cv::Affine3d HallwayOrbit::View(double elapsed, const std::optional<OrbitFocus>& focus) const
{
  if (elapsed <= 0 || elapsed >= DURATION)
    return m_home;
  // Integrate a trapezoidal angular velocity. Two 1 s linear ramps
  // contribute one full second at cruise, leaving 15 s of effective travel.
  constexpr double ramp = 1.;
  const double t = std::min(elapsed, DURATION - elapsed);
  const double travel = t < ramp ? t * t / (2 * ramp) : t - ramp / 2;
  const double angle = 2 * CV_PI * travel / (DURATION - ramp);
  const auto home = m_home.inv();
  double turnAngle = elapsed < DURATION / 2 ? angle : -angle;
  if (focus)
  {
    // The real Kinect is off axis. Ease the angular correction from zero
    // to the Station bearing at mid-shot and back, with no endpoint kick.
    const auto a = home.translation() - m_center;
    const auto b = focus->nearTurn - m_center;
    const double error = std::atan2(-a.cross(b)[2], -a[0] * b[0] - a[1] * b[1]);
    turnAngle += error * (.5 - .5 * std::cos(angle));
  }
  const cv::Affine3d turn(cv::Vec3d(0, 0, turnAngle));
  auto offset = turn * (home.translation() - m_center);
  if (focus)
  {
    // Pull in by up to 12% on each straight at constant height. Squared
    // sine gives zero radial speed at the apexes and the closest framing.
    const double straight = std::sin(2 * CV_PI * elapsed / DURATION);
    const double radius = 1. - .12 * focus->weight * straight * straight;
    offset[0] *= radius;
    offset[1] *= radius;
  }
  const auto eye = m_center + offset;

  // Bisect the horizontal bearings to the two outer tops. The real camera
  // is aimed off center, so holding that offset clips the nearer desk when
  // the ends exchange places. Keep the original pitch, roll and yaw trim.
  auto bearing = [&](const cv::Vec3d& position)
  {
    // Timed views aim three quarters of a half-top out from each center.
    // Use the inner quarter for tracking so passing the far end does
    // not whip the gaze around as the train pulls ahead. Width in metres.
    const double inset = (focus ? .25 : .75) * 1.38430 / 2;
    const auto axis = cv::normalize(m_desks.back().translation() - m_desks.front().translation());
    const auto a = m_desks.front().translation() - axis * inset - position;
    const auto b = m_desks.back().translation() + axis * inset - position;
    const auto mid = cv::normalize(cv::Vec2d(a[0], a[1])) + cv::normalize(cv::Vec2d(b[0], b[1]));
    return std::atan2(mid[1], mid[0]);
  };
  const cv::Affine3d yaw(cv::Vec3d(0, 0, bearing(eye) - bearing(home.translation())));
  const auto base = yaw.rotation() * home.rotation();
  if (!focus || focus->weight <= 0.)
    return cv::Affine3d(base, eye).inv();

  // Optical axes are right, down, forward. Level the horizon during lock
  // and blend in rotation space so the wall pass has no yaw wrap.
  const auto forward = cv::normalize(focus->target - eye);
  const auto right = cv::normalize(forward.cross(cv::Vec3d(0, 0, 1)));
  if (cv::norm(right) < .5)
    return cv::Affine3d(base, eye).inv();
  const auto down = forward.cross(right);
  const cv::Matx33d aim(right[0], down[0], forward[0], right[1], down[1], forward[1], right[2],
                        down[2], forward[2]);
  const auto trim = cv::Affine3d(aim * base.t()).rvec();
  return cv::Affine3d(cv::Affine3d(trim * focus->weight).rotation() * base, eye).inv();
}

Lens HallwayOrbit::LensAt(double elapsed) const
{
  // Shorten both focal lengths by 23% (about 99 degrees horizontally)
  // over 1.5 s at each end. Keep the principal point and pixel aspect.
  const double t = std::clamp(std::min(elapsed, DURATION - elapsed) / 1.5, 0., 1.);
  const double scale = 1. - .23 * (.5 - .5 * std::cos(CV_PI * t));
  auto lens = m_lens;
  lens.k(0, 0) *= scale;
  lens.k(1, 1) *= scale;
  return lens;
}

HudView HallwayOrbit::Render(cv::Mat& image,
                             const cv::Mat& depthMm,
                             const HudDepth& paint,
                             const cv::Affine3d& fromT0,
                             double elapsed,
                             const cv::Affine3d& boardInT0,
                             std::span<const POSE::Person> people,
                             const Display& display,
                             std::span<const TagCorners> tags,
                             const Bridges* bridges,
                             const std::optional<OrbitFocus>& focus,
                             const CameraLayer* cameras,
                             const TvCabinet* cabinet)
{
  if (elapsed <= 0 || elapsed >= DURATION)
    return {fromT0, m_lens};
  const auto view = View(elapsed, focus);
  const auto lens = LensAt(elapsed);
  const auto toWorld = fromT0.inv();
  const bool showWall = (view * boardInT0).inv().translation()[2] > 0;

  // Map a source pixel ray directly to homogeneous destination pixels.
  // The third component remains optical Z in metres.
  const auto toView = view * toWorld;
  const cv::Matx33f rays = lens.k * toView.rotation() * m_lens.k.inv();
  const cv::Vec3f offset = lens.k * toView.translation();
  const cv::Matx33f world = toWorld.rotation() * m_lens.k.inv();
  const float eyeY = toWorld.translation()[1];
  const float scale = lens.k(0, 0) / m_lens.k(0, 0);
  const OrbitProjection projection{rays, offset, world, eyeY, scale, showWall};
  std::span<uint64_t> pixels;
  if (m_gpu)
    pixels = m_gpu->Project(image, depthMm, paint, projection);
  if (pixels.empty())
  {
    ProjectCpu(image, depthMm, paint, projection);
    pixels = m_nearest;
  }

  // The opposite faces and open bores are invisible to the source camera
  if (bridges)
    bridges->Draw(image, view, lens, {}, {}, pixels);
  DrawDisplay(image, display, lens.k, view, {}, pixels);
  if (cabinet)
    cabinet->Draw(image, display, lens.k, view, {}, pixels);
  if (cameras)
    cameras->Draw(image.size(), view, lens, pixels);

  // Finish all reads of the live image before replacing its pixels
  std::vector<cv::Rect> carRows(image.rows);
  auto resolve = [&](const cv::Range& rows)
  {
    for (int y = rows.start; y < rows.end; ++y)
    {
      auto* row = image.ptr<cv::Vec3b>(y);
      const auto* nearest = pixels.data() + y * image.cols;
      for (int x = 0; x < image.cols; ++x)
      {
        const uint64_t value = nearest[x];
        row[x] = {static_cast<uint8_t>(value), static_cast<uint8_t>(value >> 8),
                  static_cast<uint8_t>(value >> 16)};
        if (value & BOXCAR)
          carRows[y] |= cv::Rect(x, y, 1, 1);
      }
    }
  };
  cv::parallel_for_(cv::Range(0, image.rows), resolve);
  cv::Rect body;
  for (const auto& row : carRows)
    body |= row;
  DrawBoxcarRim(image, pixels, body);
  DrawOrbitTags(image, tags, view, lens, pixels);

  const PoseProjection pose{depthMm,
                            rays,
                            offset,
                            world,
                            eyeY,
                            static_cast<float>(image.cols / m_lens.k(0, 0)),
                            static_cast<float>((fromT0 * m_center)[2])};
  for (const auto& person : people)
    pose.Draw(image, person);
  return {view, lens};
}

void HallwayOrbit::ProjectCpu(const cv::Mat& image,
                              const cv::Mat& depthMm,
                              const HudDepth& paint,
                              const OrbitProjection& projection)
{
  const auto& [rays, offset, world, eyeY, scale, showWall] = projection;
  const cv::Vec3f step(rays(0, 0), rays(1, 0), rays(2, 0));
  // Both the measured and virtual lenses can change. Rebuild the
  // column terms once per view and clear all prior depth decisions.
  std::vector<cv::Vec3f> columns(image.cols);
  for (int x = 0; x < image.cols; ++x)
    columns[x] = step * x;
  m_nearest.resize(image.total());
  auto clear = [&](const cv::Range& rows)
  {
    std::fill(m_nearest.begin() + rows.start * image.cols,
              m_nearest.begin() + rows.end * image.cols, 0);
  };
  cv::parallel_for_(cv::Range(0, image.rows), clear);

  auto emit = [&](float inverse, int u, int v, int radius, cv::Vec3b color, bool boxcar)
  {
    const int end = std::max(1, radius);
    const int x0 = std::max(0, u - radius);
    const int x1 = std::min(image.cols - 1, u + end);
    if (x0 > x1)
      return;
    // Positive floats sort in bit order. Keep depth and color together
    // so overlapping source rows always select the same nearest pixel.
    const uint64_t pixel = (uint64_t{std::bit_cast<uint32_t>(inverse)} << 32) |
                           (boxcar ? BOXCAR : 0) | (color[2] << 16) | (color[1] << 8) | color[0];
    auto update = [pixel](uint64_t& value)
    {
      std::atomic_ref<uint64_t> dst(value);
      auto old = dst.load(std::memory_order_relaxed);
      while (old < pixel && !dst.compare_exchange_weak(old, pixel, std::memory_order_relaxed))
      {
      }
    };
    // Most returns cover a fully visible 2 x 2 footprint. Keep the
    // clipped path for every edge and for magnified surfaces.
    if (!radius && u >= 0 && u < image.cols - 1 && v >= 0 && v < image.rows - 1)
    {
      auto* top = m_nearest.data() + v * image.cols + u;
      update(top[0]);
      update(top[1]);
      update(top[image.cols]);
      update(top[image.cols + 1]);
      return;
    }
    for (int y = std::max(0, v - radius); y <= std::min(image.rows - 1, v + end); ++y)
    {
      auto* row = m_nearest.data() + y * image.cols;
      for (int x = x0; x <= x1; ++x)
        update(row[x]);
    }
  };

  auto splat = [&](const cv::Vec3f& p, float z, cv::Vec3b color, bool boxcar)
  {
    // Clip against the same 5 cm near plane as the train renderer
    if (p[2] < .05f)
      return;
    const float inverse = 1.f / p[2];
    const float xPixel = p[0] * inverse;
    const float yPixel = p[1] * inverse;
    // Two pixels per axis at native scale. Expand beyond 25% magnification
    // but limit silhouette growth to a three-pixel radius.
    const float width = z * inverse * scale;
    const int radius = width > 1.25f ? std::min(3, cvRound(width)) : 0;
    const int u = radius ? cvRound(xPixel) : cvFloor(xPixel);
    const int v = radius ? cvRound(yPixel) : cvFloor(yPixel);
    emit(inverse, u, v, radius, color, boxcar);
  };
#if defined(__x86_64__) && defined(__GNUC__)
  const bool vectorize = cv::checkHardwareSupport(CV_CPU_AVX2);
#endif
  auto project = [&](const cv::Range& rows)
  {
    // Visit the near end of each source strip first. A nearer return
    // already in the buffer saves atomic writes on overlapping desks.
    for (int y = rows.end - 1; y >= rows.start; --y)
    {
      const auto* pixels = image.ptr<cv::Vec3b>(y);
      const auto* mm = depthMm.ptr<uint16_t>(y);
      const auto* painted = paint.mm.ptr<uint16_t>(y);
      const auto* surface = paint.surface.ptr<uint8_t>(y);
      const auto start = rays * cv::Vec3f(0, y, 1);
      const float rayY = world(1, 1) * y + world(1, 2);
#if defined(__x86_64__) && defined(__GNUC__)
      // Vectorize runs of sensor pixels. Any paint in a group needs
      // the scalar path for surface tags and vertical interpolation.
      const auto sensors = [&](int x) __attribute__((target("avx2")))
      {
        for (; x <= image.cols - 8; x += 8)
        {
          const auto ink = _mm_loadu_si128(reinterpret_cast<const __m128i*>(painted + x));
          if (!_mm_testz_si128(ink, ink))
            break;
          const auto packed = LoadBgr8(pixels + x);
          const auto d =
              _mm256_cvtepu16_epi32(_mm_loadu_si128(reinterpret_cast<const __m128i*>(mm + x)));
          auto ok = _mm256_and_si256(_mm256_cmpgt_epi32(packed, _mm256_setzero_si256()),
                                     _mm256_cmpgt_epi32(d, _mm256_set1_epi32(299)));
          ok = _mm256_and_si256(ok, _mm256_cmpgt_epi32(_mm256_set1_epi32(4501), d));
          auto valid = _mm256_castsi256_ps(ok);
          if (!_mm256_movemask_ps(valid))
            continue;
          const auto z = _mm256_cvtepi32_ps(d) * _mm256_set1_ps(.001f);
          const auto col = _mm256_setr_ps(x, x + 1, x + 2, x + 3, x + 4, x + 5, x + 6, x + 7);
          if (!showWall)
          {
            const auto wy = _mm256_set1_ps(eyeY) +
                            (_mm256_set1_ps(rayY) + col * _mm256_set1_ps(world(1, 0))) * z;
            valid = _mm256_and_ps(valid, _mm256_cmp_ps(wy, _mm256_set1_ps(WALL_Y), _CMP_GT_OQ));
          }
          __m256 p[3];
          for (int i = 0; i < 3; ++i)
            p[i] = _mm256_set1_ps(offset[i]) +
                   (_mm256_set1_ps(start[i]) + col * _mm256_set1_ps(step[i])) * z;
          valid = _mm256_and_ps(valid, _mm256_cmp_ps(p[2], _mm256_set1_ps(.05f), _CMP_GE_OQ));
          int mask = _mm256_movemask_ps(valid);
          if (!mask)
            continue;
          // Avoid division by zero in rejected lanes. Keep full precision
          // for the depth sort key and match the scalar rounding at each scale.
          const auto inv = _mm256_set1_ps(1.f) / _mm256_max_ps(p[2], _mm256_set1_ps(.05f));
          const auto width = z * inv * _mm256_set1_ps(scale);
          const auto wide = _mm256_cmp_ps(width, _mm256_set1_ps(1.25f), _CMP_GT_OQ);
          const auto r =
              _mm256_and_si256(_mm256_castps_si256(wide),
                               _mm256_min_epi32(_mm256_set1_epi32(3), _mm256_cvtps_epi32(width)));
          const auto u = p[0] * inv, v = p[1] * inv;
          alignas(32) int us[8], vs[8], rs[8];
          alignas(32) float inverses[8];
          _mm256_store_ps(inverses, inv);
          _mm256_store_si256(reinterpret_cast<__m256i*>(us),
                             _mm256_cvtps_epi32(_mm256_blendv_ps(_mm256_floor_ps(u), u, wide)));
          _mm256_store_si256(reinterpret_cast<__m256i*>(vs),
                             _mm256_cvtps_epi32(_mm256_blendv_ps(_mm256_floor_ps(v), v, wide)));
          _mm256_store_si256(reinterpret_cast<__m256i*>(rs), r);
          while (mask)
          {
            const int i = std::countr_zero(static_cast<unsigned>(mask));
            emit(inverses[i], us[i], vs[i], rs[i], pixels[x + i],
                 surface[x + i] == HudDepth::Boxcar);
            mask &= mask - 1;
          }
        }
        return x;
      };
#endif
      for (int x = 0; x < image.cols; ++x)
      {
#if defined(__x86_64__) && defined(__GNUC__)
        if (vectorize && x % 8 == 0 && !painted[x])
        {
          x = sensors(x);
          if (x == image.cols)
            break;
        }
#endif
        // Reject near-field spikes and returns beyond the 4.5 m palette.
        // The visible desk and rail paint has its own optical depth.
        if (!painted[x] && (!ValidDepth(mm[x]) || pixels[x] == cv::Vec3b()))
          continue;
        const float z = (painted[x] ? painted[x] : mm[x]) * .001f;
        if (!showWall && (painted[x] ? surface[x] == HudDepth::Print
                                     : eyeY + (rayY + world(1, 0) * x) * z <= WALL_Y))
          continue;
        const auto ray = start + columns[x];
        const auto p = offset + ray * z;
        splat(p, z, pixels[x], surface[x] == HudDepth::Boxcar);

        // At the far desk adjacent rows span up to 34 mm. Use 5 mm steps
        // (about one pixel at 4 m), stopping at gaps and discontinuities.
        if (!painted[x] || surface[x] == HudDepth::Print || y == 0)
          continue;
        const int above = paint.mm.at<uint16_t>(y - 1, x);
        const int gap = std::abs(above - painted[x]);
        // Never bridge a depth gap between the car and the track
        if (gap <= 5 || gap > 40 || !above || paint.surface.at<uint8_t>(y - 1, x) != surface[x])
          continue;
        const auto q =
            offset + (ray - cv::Vec3f(rays(0, 1), rays(1, 1), rays(2, 1))) * (above * .001f);
        const int steps = (gap + 4) / 5;
        const auto other = image.at<cv::Vec3b>(y - 1, x);
        for (int i = 1; i < steps; ++i)
        {
          const float t = static_cast<float>(i) / steps;
          splat(p + (q - p) * t, z, t < .5f ? pixels[x] : other, surface[x] == HudDepth::Boxcar);
        }
      }
    }
  };
  cv::parallel_for_(cv::Range(0, image.rows), project);
}
} // namespace OASIS::TRAIN
