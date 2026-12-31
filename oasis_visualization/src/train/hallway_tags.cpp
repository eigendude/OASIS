/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "hallway_tags.hpp"

#include "apriltag/tag_overlay.hpp"

#include <algorithm>
#include <bit>
#include <cmath>
#include <vector>

#include <opencv2/imgproc.hpp>

namespace OASIS::TRAIN
{
namespace
{
struct Print
{
  int id;
  bool television;
  double maxFraction = 1.; // Bound the foreground margin as a fraction of Z
  std::string family;
  Quad corners; // Projected pixel centres in detector order
  cv::Vec4d z; // Corresponding optical depths in metres
  cv::Rect bounds; // Clipped pattern and stroke, excluding the label
};

} // namespace

cv::Rect HallwayLabelBounds(
    cv::Size frame, int id, cv::Rect pattern, std::span<const cv::Rect> occupied, bool television)
{
  const auto label = APRILTAG::LabelBounds(frame, id, pattern);
  if (label.empty())
    return {};
  // Match the five-pixel gap in LabelBounds, preferring the free end of
  // the hanging sheet so the TV cannot cut through the numeral.
  const int top = pattern.y - label.height - 5;
  const int bottom = pattern.br().y + 5;
  for (int step = 0; step <= frame.height; step += label.height + 2)
  {
    std::array<int, 2> rows{top - step, bottom + step};
    if (television)
      std::swap(rows[0], rows[1]);
    for (int y : rows)
    {
      const cv::Rect candidate(label.x, y, label.width, label.height);
      if (y >= 0 && candidate.br().y <= frame.height &&
          std::none_of(occupied.begin(), occupied.end(),
                       [&](cv::Rect r) { return !(candidate & r).empty(); }))
        return candidate;
    }
  }
  return label;
}

bool AttachWallPrint(TagCorners& tag,
                     const cv::Mat& depthMm,
                     const cv::Affine3d& fromT0,
                     const Lens& lens)
{
  // A relocated or tilted mount must not snap back to its old wall.
  // The micrometre slack covers roundoff in the map pose conversion.
  if (!(cv::norm(tag.physical[1] - tag.physical[0]) > 0) || !tag.info.valid ||
      tag.info.television || tag.info.surface != "W0" || tag.attached || depthMm.type() != CV_16U ||
      depthMm.empty() ||
      !std::all_of(tag.physical.begin(), tag.physical.end(),
                   [](const auto& p) { return std::abs(p[1]) < 1e-6; }))
    return false;

  // One native pixel spans about three HD pixels. Leave two samples clear
  // of paper, then measure the next four on all sides of the ink.
  constexpr int gap = 6, radius = 18;
  std::array<cv::Point, 4> polygon;
  cv::Point2d center;
  for (int i = 0; i < 4; ++i)
  {
    const auto p = fromT0 * tag[i];
    if (!(p[2] >= .6 && p[2] <= 4.5))
      return false;
    const auto pixel = lens.Project(p);
    if (!(pixel.x > radius && pixel.x < depthMm.cols - radius - 1 && pixel.y > radius &&
          pixel.y < depthMm.rows - radius - 1))
      return false;
    polygon[i] = pixel;
    center += pixel * .25;
  }
  if (!cv::isContourConvex(polygon))
    return false;
  const auto tile =
      cv::boundingRect(polygon) + cv::Size(2 * radius, 2 * radius) - cv::Point(radius, radius);
  cv::Mat mask = cv::Mat::zeros(tile.size(), CV_8U);
  for (auto& p : polygon)
    p -= tile.tl();
  cv::fillConvexPoly(mask, polygon, 1);
  cv::Mat outer, inner;
  cv::dilate(mask, outer, cv::Mat::ones(2 * radius + 1, 2 * radius + 1, CV_8U));
  cv::dilate(mask, inner, cv::Mat::ones(2 * gap + 1, 2 * gap + 1, CV_8U));

  // For each registered RGB ray, Y = eyeY + optical_Z * rayY.
  // Balance the four quadrants so a torn edge cannot pull the estimate.
  const auto toT0 = fromT0.inv();
  const auto eye = toT0.translation();
  const auto rays = toT0.rotation() * lens.k.inv();
  std::array<std::vector<double>, 4> sides;
  std::array<size_t, 4> area{};
  for (int y = 0; y < tile.height; ++y)
    for (int x = 0; x < tile.width; ++x)
    {
      if (!outer.at<uchar>(y, x) || inner.at<uchar>(y, x))
        continue;
      const int u = x + tile.x, v = y + tile.y;
      const int quadrant = (u >= center.x) + 2 * (v >= center.y);
      ++area[quadrant];
      const int mm = depthMm.at<uint16_t>(v, u);
      if (mm >= 600 && mm <= 4500)
        sides[quadrant].push_back(eye[1] +
                                  .001 * mm * (rays(1, 0) * u + rays(1, 1) * v + rays(1, 2)));
    }
  auto median = [](auto& samples)
  {
    auto mid = samples.begin() + samples.size() / 2;
    std::nth_element(samples.begin(), mid, samples.end());
    return *mid;
  };
  std::array<double, 4> offsets;
  for (size_t i = 0; i < sides.size(); ++i)
  {
    auto& samples = sides[i];
    // Require majority coverage and at least four native footprints.
    // Reject mixed surfaces above 16 mm median absolute deviation.
    if (samples.size() < 36 || samples.size() * 2 <= area[i])
      return false;
    offsets[i] = median(samples);
    for (auto& y : samples)
      y = std::abs(y - offsets[i]);
    if (median(samples) > .016)
      return false;
  }
  std::sort(offsets.begin(), offsets.end());
  const double y = (offsets[1] + offsets[2]) * .5;
  // Display gates in metres. Allow the varying returns on the oblique
  // end of W0, but reject a step across the patch or a different layer.
  if (offsets.back() - offsets.front() > .055 || std::abs(y) > .075)
    return false;

  // Keep W0's normal. A local depth gradient at high incidence can be
  // multipath. Intersect each optical ray with the same parallel plane
  // so the real camera sees exactly its original calibrated quadrilateral.
  auto points = tag.points;
  for (auto& p : points)
  {
    const auto ray = p - eye;
    // Front-facing intersection, at least 0.3 m from the source in Y
    if (!(ray[1] < -.3))
      return false;
    p = eye + ray * ((y - eye[1]) / ray[1]);
  }
  tag.points = points;
  tag.attached = true;
  return true;
}

void DrawOrbitTags(cv::Mat& image,
                   std::span<const TagCorners> tags,
                   const cv::Affine3d& view,
                   const Lens& lens,
                   std::span<const uint64_t> nearest)
{
  if (tags.empty() || nearest.size() != image.total())
    return;
  std::vector<Print> prints;
  for (size_t i = 0; i < tags.size(); ++i)
  {
    Print p{};
    if (!tags[i].info.valid)
      continue;
    p.id = tags[i].info.id;
    p.television = tags[i].info.television;
    if (tags[i].attached)
    {
      // The supported wall no longer needs the full survey allowance.
      // Cap it at 25 mm normal to W0. Along a destination ray, the
      // fractional difference in Z equals that in distance to the eye
      // along Y. Preserve the existing stricter cap at grazing angles.
      const double normal = std::abs(view.inv().translation()[1] - tags[i][0][1]);
      if (normal > .025)
        p.maxFraction = .025 / normal;
    }
    p.family = tags[i].info.family;
    for (int j = 0; j < 4; ++j)
    {
      const auto xyz = view * tags[i][j];
      // Match the 5 cm near plane of the rest of the HUD
      if (xyz[2] < .05)
        break;
      p.corners[j] = lens.Project(xyz);
      p.z[j] = xyz[2];
    }
    if (p.z[3] < .05)
      continue;
    p.bounds = APRILTAG::PatternBounds(image.size(), p.corners, true);
    if (p.bounds.empty())
      continue;
    prints.push_back(p);
  }

  // Paint the nearer print last when two cross in the virtual view
  std::sort(prints.begin(), prints.end(),
            [](const Print& a, const Print& b) { return cv::sum(a.z)[0] > cv::sum(b.z)[0]; });
  std::vector<cv::Rect> occupied;
  std::vector<const Print*> visible;
  for (const auto& p : prints)
  {
    // Unpack destination depth only in the tile touched by this print
    cv::Mat depth(p.bounds.size(), CV_16U);
    for (int y = 0; y < depth.rows; ++y)
    {
      const auto* src = nearest.data() + (p.bounds.y + y) * image.cols + p.bounds.x;
      auto* dst = depth.ptr<uint16_t>(y);
      for (int x = 0; x < depth.cols; ++x)
      {
        const float inverse = std::bit_cast<float>(static_cast<uint32_t>(src[x] >> 32));
        dst[x] = inverse > 0 ? cv::saturate_cast<uint16_t>(1000.f / inverse) : 0;
      }
    }
    auto local = p.corners;
    for (auto& point : local)
      point -= cv::Point2d(p.bounds.tl());
    const auto hidden =
        PrintForeground(depth, cv::Rect({}, depth.size()), local, p.z, nullptr, p.maxFraction);
    if (p.family != "tag36h11")
    {
      if (!cv::countNonZero(hidden))
        APRILTAG::DrawTag(image, p.family, p.id, p.corners);
      continue;
    }
    if (APRILTAG::DrawPattern(image, p.id, p.corners, p.bounds, false, hidden))
    {
      occupied.push_back(p.bounds);
      visible.push_back(&p);
    }
  }
  for (const auto* p : visible)
  {
    const auto label = HallwayLabelBounds(image.size(), p->id, p->bounds, occupied, p->television);
    APRILTAG::DrawLabel(image, p->id, label);
    occupied.push_back(label);
  }
}
} // namespace OASIS::TRAIN
