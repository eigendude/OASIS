/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "rails.hpp"

#include <cmath>

namespace OASIS::TRAIN
{
cv::Point2d Lens::Project(const cv::Vec3d& optical) const
{
  const double x = optical[0] / optical[2], y = optical[1] / optical[2];
  const double rr = x * x + y * y;
  const double scale = 1 + rr * (d[0] + rr * (d[1] + rr * d[4]));
  const double u = x * scale + 2 * d[2] * x * y + d[3] * (rr + 2 * x * x);
  const double v = y * scale + 2 * d[3] * x * y + d[2] * (rr + 2 * y * y);
  return {k(0, 0) * u + k(0, 2), k(1, 1) * v + k(1, 2)};
}

Rails::Rails(const Scene& scene)
{
  // LEGO 9V straights and R40 bends have three railroad ties at
  // quarter intervals. The one-row ends meet at each J, including J0.
  // Trace the rails at twice that resolution.
  constexpr int spans = 8;
  // Station turn 1 adds surveyed tabletop supports at J73 through J76.
  // A historical nominal height alone cannot identify a physical stack.
  constexpr auto stationTurn = "82df62189e373a4999d15475155ee4b2adfe829083510337bef37134750d01a1";
  const int firstReturn = scene.trackRevision == stationTurn ? 73 : scene.JointCount() - 2;
  // One stud either side of a tie center, in metres
  constexpr double halfWidth = .008;
  for (int i = 0; i < scene.JointCount() - 1; ++i)
  {
    const double start = scene.Distance(i);
    const double step = (scene.Distance(i + 1) - start) / spans;
    for (int j = 0; j < spans; ++j)
    {
      const double s = start + step * j;
      // Use the surveyed tangent at joints and a symmetric chord at
      // interior samples. Keep the stud rows straight on curved pieces.
      const auto before = scene.Contact(s - halfWidth);
      const auto after = scene.Contact(s + halfWidth);
      const auto direction = j == 0 ? scene.PlanDerivative(i) : after - before;
      const auto level = cv::normalize(cv::Vec3d(-direction[1], direction[0], 0));
      const auto roll = scene.Bank(s);
      const auto across =
          level * std::cos(roll) + cv::normalize(direction).cross(level) * std::sin(roll);
      const auto center = scene.Contact(s);
      // The tie top divides the registered mounting-to-contact offset in
      // the ratio of the two construction heights, also on a banked piece.
      const auto offset = [&](int n)
      { return scene.Contact(scene.Distance(n)) - scene.Joint(n).translation(); };
      const double fraction = double(j) / spans;
      const auto down =
          ((1 - fraction) * offset(i) + fraction * offset(i + 1)) * (-RAIL_HEIGHT / RUNNING_HEIGHT);
      Section section{center, across, down, {}, {}, Feature::Rail};
      if (j % 2 == 0)
      {
        // Only these supports are known relative to the tabletop.
        // The four structural girder spans are separate models.
        if (j == 0 && (i >= firstReturn || i <= 5))
          section.support = scene.Joint(i).translation()[2];
        section.feature = j == 0 ? Feature::Joint : Feature::RailroadTie;
        const cv::Vec3d along(across[1], -across[0], 0);
        section.back = -halfWidth * along;
        section.front = halfWidth * along;
        section.back[2] = before[2] - center[2];
        section.front[2] = after[2] - center[2];
      }
      m_sections.push_back(section);
    }
  }
}
} // namespace OASIS::TRAIN
