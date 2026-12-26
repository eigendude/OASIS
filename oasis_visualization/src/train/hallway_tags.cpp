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
#include <vector>

namespace OASIS::TRAIN
{
namespace
{
struct Print
{
  int id;
  bool television;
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
    const auto hidden = PrintForeground(depth, cv::Rect({}, depth.size()), local, p.z);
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
