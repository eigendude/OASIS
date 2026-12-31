/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "depth_mesh.hpp"
#include "hallway_gpu.hpp"
#include "hallway_simd.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

#include <opencv2/imgproc.hpp>

namespace OASIS::TRAIN
{
namespace
{
// Half the Fredrik tabletop dimensions, in metres
constexpr float HALF_LENGTH = 1.38430f / 2;
constexpr float HALF_WIDTH = .720725f / 2;

// Clear the measured desktop scatter while retaining the 19.2 mm rails
constexpr float MIN_HEIGHT = .012f;

// Group adjacent Kinect samples in 8 px cells on the HD grid. Require
// some part of a group within 25 cm of its support, so a tall object can
// extend above the back edge without also selecting the overhead display.
constexpr int CELL = 8;
constexpr float SUPPORT_HEIGHT = .25f;

// Cover registration gaps of about two native depth pixels on the HD grid
constexpr int RADIUS = 10;

constexpr uint8_t BACKGROUND = 1;
constexpr uint8_t OBJECT = 2;

#if defined(__x86_64__) && defined(__GNUC__)
// Each lane is one pixel in an eight-pixel cell row. Level desks share
// one height and support test, even when their yaw angles differ.
__attribute__((target("avx2"))) int ClassifyLevel(const uint16_t* depth,
                                                  const cv::Vec3b* color,
                                                  uint8_t* samples,
                                                  uint8_t* cells,
                                                  int width,
                                                  const cv::Vec3f& origin,
                                                  const cv::Vec3f& start,
                                                  const cv::Vec3f& step,
                                                  std::span<const cv::Affine3f> desks)
{
  static_assert(CELL == 8);
  const auto zero = _mm256_setzero_ps();
  const auto sign = _mm256_set1_ps(-0.f);
  int x = 0;
  for (; x <= width - CELL; x += CELL)
  {
    const auto mm =
        _mm256_cvtepu16_epi32(_mm_loadu_si128(reinterpret_cast<const __m128i*>(depth + x)));
    const auto pixel = LoadBgr8(color + x);
    const auto valid = _mm256_cmpgt_epi32(_mm256_min_epi32(mm, pixel), _mm256_setzero_si256());
    const auto z = _mm256_cvtepi32_ps(mm);
    const auto column = _mm256_setr_ps(x, x + 1, x + 2, x + 3, x + 4, x + 5, x + 6, x + 7);
    // Keep the scalar order of ray construction and affine evaluation
    const auto wy = _mm256_set1_ps(origin[1]) +
                    (_mm256_set1_ps(start[1]) + column * _mm256_set1_ps(step[1])) * z;
    const auto wz = _mm256_set1_ps(origin[2]) +
                    (_mm256_set1_ps(start[2]) + column * _mm256_set1_ps(step[2])) * z;
    auto possible = _mm256_and_ps(_mm256_castsi256_ps(valid),
                                  _mm256_cmp_ps(wy, _mm256_set1_ps(WALL_Y), _CMP_GT_OQ));
    possible = _mm256_and_ps(possible, _mm256_cmp_ps(wz, _mm256_set1_ps(MIN_HEIGHT), _CMP_GT_OQ));
    auto object = zero;
    if (_mm256_movemask_ps(possible))
    {
      const auto wx = _mm256_set1_ps(origin[0]) +
                      (_mm256_set1_ps(start[0]) + column * _mm256_set1_ps(step[0])) * z;
      for (const auto& desk : desks)
      {
        const auto* m = desk.matrix.val;
        const auto a = _mm256_set1_ps(m[0]) * wx + _mm256_set1_ps(m[1]) * wy +
                       _mm256_set1_ps(m[2]) * wz + _mm256_set1_ps(m[3]);
        const auto b = _mm256_set1_ps(m[4]) * wx + _mm256_set1_ps(m[5]) * wy +
                       _mm256_set1_ps(m[6]) * wz + _mm256_set1_ps(m[7]);
        auto inside =
            _mm256_cmp_ps(_mm256_andnot_ps(sign, a), _mm256_set1_ps(HALF_LENGTH), _CMP_LE_OQ);
        inside = _mm256_and_ps(inside, _mm256_cmp_ps(_mm256_andnot_ps(sign, b),
                                                     _mm256_set1_ps(HALF_WIDTH), _CMP_LE_OQ));
        object = _mm256_or_ps(object, inside);
      }
      object = _mm256_and_ps(object, possible);
      if (_mm256_movemask_ps(object))
      {
        const auto low = _mm256_cmp_ps(wz, _mm256_set1_ps(SUPPORT_HEIGHT), _CMP_LE_OQ);
        cells[x / CELL] |= _mm256_movemask_ps(_mm256_and_ps(low, object)) ? 2 : 1;
      }
    }
    // Comparison masks are -1 for true. Objects are always valid.
    static_assert(BACKGROUND == 1 && OBJECT == 2);
    const auto code = _mm256_sub_epi32(_mm256_setzero_si256(),
                                       _mm256_add_epi32(valid, _mm256_castps_si256(object)));
    const auto words =
        _mm_packs_epi32(_mm256_castsi256_si128(code), _mm256_extracti128_si256(code, 1));
    _mm_storel_epi64(reinterpret_cast<__m128i*>(samples + x), _mm_packus_epi16(words, words));
  }
  return x;
}
#endif

// Classify missing pixels from real measurements only. Search by image
// distance and break ties in favor of the smaller optical Z in mm.
std::span<const cv::Point> SearchOffsets()
{
  static const auto offsets = []
  {
    std::vector<cv::Point> result;
    for (int j = -RADIUS; j <= RADIUS; ++j)
      for (int i = -RADIUS; i <= RADIUS; ++i)
        if (i * i + j * j <= RADIUS * RADIUS && (i || j))
          result.emplace_back(i, j);
    std::sort(result.begin(), result.end(),
              [](cv::Point a, cv::Point b) { return a.dot(a) < b.dot(b); });
    return result;
  }();

  return offsets;
}

uint16_t NearestObject(const cv::Mat& samples, const cv::Mat& depth, int x, int y)
{
  int distance = RADIUS * RADIUS;
  int nearest = 0;
  bool object = false;
  for (auto delta : SearchOffsets())
  {
    if (delta.dot(delta) > distance)
      break;
    const cv::Point p(x + delta.x, y + delta.y);
    if (p.x < 0 || p.y < 0 || p.x >= samples.cols || p.y >= samples.rows)
      continue;
    const auto sample = samples.at<uint8_t>(p);
    if (!sample)
      continue;
    const int mm = depth.at<uint16_t>(p);
    if (!nearest || mm < nearest)
    {
      distance = delta.dot(delta);
      nearest = mm;
      object = sample == OBJECT;
    }
  }
  return object ? nearest : 0;
}
} // namespace

cv::Mat TabletopMask(const cv::Mat& viridis,
                     const cv::Mat& depthMm,
                     const cv::Affine3d& fromT0,
                     const Lens& lens,
                     std::span<const cv::Affine3d> desks,
                     cv::Mat* objectMm,
                     HallwayGpu* gpu)
{
  if (desks.empty() || depthMm.empty() || depthMm.type() != CV_16U || viridis.type() != CV_8UC3 ||
      depthMm.size() != viridis.size())
  {
    if (objectMm)
      objectMm->release();
    return {};
  }

  // Rotate the unit-Z pixel ray into T0 and scale millimetres to metres
  const auto toWorld = fromT0.inv();
  const cv::Matx33f rays = toWorld.rotation() * lens.k.inv() * .001;
  const cv::Vec3f origin = toWorld.translation();
  std::vector<cv::Affine3f> local;
  for (const auto& desk : desks)
    local.emplace_back(desk.inv().matrix);

  // A level survey shares an exact height test. A tilted or raised desk
  // must use its own transform, even if only one of the three has moved.
  const bool level = std::all_of(local.begin(), local.end(), [](const auto& desk)
                                 { return desk.matrix.row(2) == cv::Matx14f(0, 0, 1, 0); });

  // The column term is common to all rows of this exposure. Factor it
  // before scaling by the measured depth, without incremental ray drift.
  std::vector<cv::Vec3f> columns(depthMm.cols);
  const cv::Vec3f step(rays(0, 0), rays(1, 0), rays(2, 0));
  for (int x = 0; x < depthMm.cols; ++x)
    columns[x] = step * x;

  // Sample codes are 0 for missing, 1 for background and 2 for objects
  cv::Mat samples = cv::Mat::zeros(depthMm.size(), CV_8U);
  cv::Mat cells =
      cv::Mat::zeros((samples.rows + CELL - 1) / CELL, (samples.cols + CELL - 1) / CELL, CV_8U);
  // Give each worker whole cell rows so group flags have one writer
  auto classify = [&](const cv::Range& rows)
  {
    for (int y = rows.start * CELL; y < std::min(rows.end * CELL, samples.rows); ++y)
    {
      const auto* depth = depthMm.ptr<uint16_t>(y);
      const auto* bgr = viridis.ptr<cv::Vec3b>(y);
      auto* sample = samples.ptr<uint8_t>(y);
      auto* cell = cells.ptr<uint8_t>(y / CELL);
      const cv::Vec3f start = rays * cv::Vec3f(0, y, 1);
      int x = 0;
#if defined(__x86_64__) && defined(__GNUC__)
      if (level && cv::checkHardwareSupport(CV_CPU_AVX2))
        x = ClassifyLevel(depth, bgr, sample, cell, samples.cols, origin, start, step, local);
#endif
      for (; x < samples.cols; ++x)
      {
        if (!depth[x] || bgr[x] == cv::Vec3b())
          continue;
        sample[x] = BACKGROUND;
        const auto world = origin + (start + columns[x]) * depth[x];
        if (world[1] <= WALL_Y || (level && world[2] <= MIN_HEIGHT))
          continue;
        for (const auto& desk : local)
        {
          // Evaluate the long axis first. Preserve Affine3f's order of
          // operations at the footprint edges and depth thresholds.
          const auto axis = [&](int i)
          {
            const float* row = desk.matrix.val + 4 * i;
            return row[0] * world[0] + row[1] * world[1] + row[2] * world[2] + row[3];
          };
          if (std::abs(axis(0)) > HALF_LENGTH || std::abs(axis(1)) > HALF_WIDTH)
            continue;
          const float height = level ? world[2] : axis(2);
          if (height <= MIN_HEIGHT)
            continue;
          sample[x] = OBJECT;
          // Nonzero cells touch an object, 2 also marks a possible base
          cell[x / CELL] |= height <= SUPPORT_HEIGHT ? 2 : 1;
          break;
        }
      }
    }
  };
  cv::parallel_for_(cv::Range(0, cells.rows), classify);

  cv::Mat groups;
  const int count = cv::connectedComponents(cells, groups);
  std::vector<bool> supported(count);
  for (int y = 0; y < cells.rows; ++y)
    for (int x = 0; x < cells.cols; ++x)
      if (cells.at<uint8_t>(y, x) & 2)
        supported[groups.at<int>(y, x)] = true;

  // Remove detached groups before filling gaps across cell boundaries
  for (int y = 0; y < cells.rows; ++y)
    for (int x = 0; x < cells.cols; ++x)
      if (cells.at<uint8_t>(y, x) && !supported[groups.at<int>(y, x)])
      {
        const cv::Rect cell(x * CELL, y * CELL, CELL, CELL);
        auto patch = samples(cell & cv::Rect(cv::Point(), samples.size()));
        patch.setTo(BACKGROUND, patch == OBJECT);
        cells.at<uint8_t>(y, x) = 0;
      }

  // Dilation only bounds the search. A closer wall or desk sample must
  // still win over an object, and a filled pixel cannot seed another fill.
  // Bound the expensive pixel search by the union of occupied cells,
  // including the full search radius. The nearest measurement may still
  // be outside this rectangle, so keep the full source for tie breaking.
  cv::Rect bounds = cv::boundingRect(cells);
  cv::Mat mask = cv::Mat::zeros(samples.size(), CV_8U);
  if (objectMm)
    *objectMm = cv::Mat::zeros(samples.size(), CV_16U);
  if (bounds.empty())
    return mask;
  bounds = cv::Rect(bounds.tl() * CELL, bounds.br() * CELL);
  bounds += cv::Size(2 * RADIUS, 2 * RADIUS);
  bounds -= cv::Point(RADIUS, RADIUS);
  bounds &= cv::Rect({}, samples.size());
  const int width = 2 * RADIUS + 1;
  cv::dilate(samples(bounds), mask(bounds),
             cv::getStructuringElement(cv::MORPH_RECT, {width, width}));

  if (gpu && gpu->Fill(samples, depthMm, bounds, SearchOffsets(), mask, objectMm))
    return mask;

  // Filled colors travel with their supporting samples during an orbit.
  // They never become measurements for foreground clipping.
  auto fill = [&](const cv::Range& rows)
  {
    for (int y = rows.start; y < rows.end; ++y)
    {
      auto* out = mask.ptr<uint8_t>(y);
      auto* object = objectMm ? objectMm->ptr<uint16_t>(y) : nullptr;
      const auto* sample = samples.ptr<uint8_t>(y);
      const auto* depth = depthMm.ptr<uint16_t>(y);
      for (int x = bounds.x; x < bounds.br().x; ++x)
      {
        uint16_t z = 0;
        if (sample[x] == OBJECT)
          z = depth[x];
        else if (!sample[x] && out[x] == OBJECT)
          z = NearestObject(samples, depthMm, x, y);
        if (object)
          object[x] = z;
        out[x] = z ? 255 : 0;
      }
    }
  };
  cv::parallel_for_(cv::Range(bounds.y, bounds.br().y), fill);
  return mask;
}
} // namespace OASIS::TRAIN
