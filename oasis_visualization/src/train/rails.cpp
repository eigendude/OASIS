/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "rails.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <utility>

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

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
        if (j == 0 && (i == scene.JointCount() - 2 || i <= 5))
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

cv::Mat ForegroundMask(const cv::Mat& modelMm, const cv::Mat& depthMm)
{
  // Preserve unknown (zero) depth
  cv::Mat closer;
  cv::subtract(modelMm, depthMm, closer);
  cv::compare(closer, FOREGROUND_MARGIN_MM, closer, cv::CMP_GT);
  cv::bitwise_and(closer, depthMm != 0, closer);
  return closer;
}

double PrintMarginMm(double mm)
{
  // Live returns on the distant wall lead the survey by up to 150 mm
  // at ID 8 and 230 mm near the board. Widen the 90 mm allowance
  // between 3.2 and 4 m, retaining it for the nearer prints.
  return std::clamp(90. + .2 * (mm - 3200.), 90., 250.);
}

cv::Mat PrintForeground(const cv::Mat& depthMm,
                        const cv::Rect& bounds,
                        const std::array<cv::Point2d, 4>& corners,
                        const cv::Vec4d& z,
                        cv::Mat* printMm)
{
  // In a rectified view inverse optical depth varies linearly across
  // the plane. Fit all four corners, including the measured pixel bias.
  cv::Matx<double, 4, 3> rays;
  cv::Vec4d inverse;
  for (int i = 0; i < 4; ++i)
  {
    rays(i, 0) = corners[i].x - bounds.x;
    rays(i, 1) = corners[i].y - bounds.y;
    rays(i, 2) = 1;
    inverse[i] = 1. / z[i];
  }
  const auto plane = rays.solve(inverse, cv::DECOMP_SVD);
  cv::Mat mask = cv::Mat::zeros(bounds.size(), CV_8U);
  std::vector<int> residuals;
  if (printMm)
    *printMm = cv::Mat::zeros(bounds.size(), CV_16U);
  for (int y = 0; y < bounds.height; ++y)
  {
    const auto* depth = depthMm.ptr<uint16_t>(bounds.y + y) + bounds.x;
    auto* hidden = mask.ptr<uint8_t>(y);
    for (int x = 0; x < bounds.width; ++x)
    {
      if (!depth[x] && !printMm)
        continue;
      const double inv = plane[0] * x + plane[1] * y + plane[2];
      if (!(inv > 0))
        continue;
      const double mm = 1000. / inv;
      if (printMm)
        printMm->at<uint16_t>(y, x) = cv::saturate_cast<uint16_t>(mm);
      if (!depth[x])
        continue;
      const double margin = PrintMarginMm(mm);
      if (depth[x] + margin < mm)
        hidden[x] = 255;
      else if (printMm && depth[x] <= mm + margin)
        residuals.push_back(depth[x] - cvRound(mm));
    }
  }
  // Anchor the captured ink to the local wall. A single median shift
  // keeps each label flat across sensor gaps and leaves clipping intact.
  if (!residuals.empty())
  {
    const auto mid = residuals.begin() + residuals.size() / 2;
    std::nth_element(residuals.begin(), mid, residuals.end());
    cv::add(*printMm, cv::Scalar(*mid), *printMm, *printMm > 0);
  }
  return mask;
}

void Rails::Draw(cv::Mat& image,
                 const cv::Affine3d& fromT0,
                 const Lens& lens,
                 const cv::Mat& depthMm,
                 HudDepth* capture,
                 const cv::Mat& bridgeMm) const
{
  // Eight studs across a tie (metres)
  constexpr double halfTieLength = .032;
  struct Span
  {
    cv::Vec3d center, across;
    double leftZ, rightZ, nextLeftZ, nextRightZ;
    cv::Point left, right, nextLeft, nextRight;
    const Section* section;
  };
  std::vector<Span> visible;
  const auto rotation = fromT0.rotation();
  for (size_t i = 0; i < m_sections.size(); ++i)
  {
    const auto& x = m_sections[i];
    const auto& y = m_sections[(i + 1) % m_sections.size()];
    const auto center = fromT0 * x.center;
    const auto next = fromT0 * y.center;
    // Cull before perspective division, especially behind Station
    if (std::min(center[2], next[2]) < .075 || std::abs(center[0]) > 2 * center[2] ||
        std::abs(center[1]) > 1.6 * center[2])
      continue;
    const auto mid = lens.Project(center);
    const double margin = .06 * lens.k(0, 0) / center[2];
    if (mid.x < -margin || mid.x >= image.cols + margin || mid.y < -margin ||
        mid.y >= image.rows + margin)
      continue;
    const auto dx = rotation * x.across;
    const auto dy = rotation * y.across;
    visible.push_back({center, dx, center[2] - dx[2] * halfGauge, center[2] + dx[2] * halfGauge,
                       next[2] - dy[2] * halfGauge, next[2] + dy[2] * halfGauge,
                       lens.Project(center - dx * halfGauge), lens.Project(center + dx * halfGauge),
                       lens.Project(next - dy * halfGauge), lens.Project(next + dy * halfGauge),
                       &x});
  }
  if (visible.empty())
    return;
  std::sort(visible.begin(), visible.end(),
            [](const auto& a, const auto& b) { return a.center[2] > b.center[2]; });
  // A sparse depth buffer covers only the rail and tie strokes.
  // Compare optical Z in millimetres, never the false-color intensity.
  cv::Mat z;
  const bool registered = depthMm.type() == CV_16U && depthMm.size() == image.size();
  if (registered || !bridgeMm.empty())
    z = cv::Mat::zeros(image.size(), CV_16U);
  int firstRow = image.rows, lastRow = -1;
  auto raster = [&](cv::Point a, cv::Point b, double za, double zb, int width)
  {
    if (z.empty())
      return;
    // Include the antialiased fringe. Interpolate reciprocal depth in pixels.
    const int radius = (width + 1) / 2 + 2;
    const cv::Point2d v = b - a;
    const double denom = std::max(1., v.dot(v));
    const int x0 = std::max(0, std::min(a.x, b.x) - radius),
              x1 = std::min(z.cols - 1, std::max(a.x, b.x) + radius);
    const int y0 = std::max(0, std::min(a.y, b.y) - radius),
              y1 = std::min(z.rows - 1, std::max(a.y, b.y) + radius);
    firstRow = std::min(firstRow, y0);
    lastRow = std::max(lastRow, y1);
    for (int y = y0; y <= y1; ++y)
    {
      auto* row = z.ptr<uint16_t>(y);
      for (int x = x0; x <= x1; ++x)
      {
        const cv::Point2d p(x - a.x, y - a.y);
        const double u = std::clamp(p.dot(v) / denom, 0., 1.);
        const auto delta = p - v * u;
        if (delta.dot(delta) > radius * radius)
          continue;
        const auto mm = cv::saturate_cast<uint16_t>(1000. / ((1 - u) / za + u / zb));
        row[x] = row[x] ? std::min(row[x], mm) : mm;
      }
    }
  };
  cv::Mat layer = image.clone();
  for (const auto& span : visible)
  {
    const auto& section = *span.section;
    if (section.feature == Feature::Rail)
      continue;
    const auto top = span.center + rotation * span.section->down;
    const auto a = top - span.across * halfTieLength;
    const auto b = top + span.across * halfTieLength;
    const auto back = rotation * section.back;
    const auto front = rotation * section.front;
    // Project the rectangular footprint so oblique views foreshorten
    // the tie without rounding its ends or filling the next gap.
    const std::array<cv::Point, 4> corners{lens.Project(a + back), lens.Project(b + back),
                                           lens.Project(b + front), lens.Project(a + front)};
    if (section.support > 0)
    {
      // Represent the stack by its envelope under the tie. No brick pattern.
      const auto base = rotation * (section.down * (RUNNING_HEIGHT / RAIL_HEIGHT - 1));
      const auto drop = rotation * cv::Vec3d(0, 0, section.support);
      const std::array<cv::Vec3d, 4> rim{a + back + base, b + back + base, b + front + base,
                                         a + front + base};
      for (size_t i = 0; i < rim.size(); ++i)
      {
        const auto& u = rim[i];
        const auto& v = rim[(i + 1) % rim.size()];
        if (std::min(u[2], v[2]) <= std::max(0., drop[2]))
          continue;
        const std::array<cv::Point, 4> side{lens.Project(u), lens.Project(v),
                                            lens.Project(v - drop), lens.Project(u - drop)};
        cv::fillConvexPoly(layer, side, {61, 132, 186}, cv::LINE_AA);
        if (!z.empty())
          raster(side[0], side[1], u[2], v[2], 2 * cvCeil(cv::norm(side[0] - side[3])) + 2);
      }
    }
    cv::fillConvexPoly(layer, corners, {109, 100, 91}, cv::LINE_AA);
    cv::polylines(layer, corners, true, {28, 26, 24}, 1, cv::LINE_AA);
    if (!z.empty())
    {
      // Enclose all four corners plus the outline in the depth stroke
      const cv::Point left = lens.Project(a), right = lens.Project(b);
      const double radius = std::max({cv::norm(corners[0] - left), cv::norm(corners[1] - right),
                                      cv::norm(corners[2] - right), cv::norm(corners[3] - left)});
      raster(left, right, a[2], b[2], 2 * cvCeil(radius) + 2);
    }
    // Draw the six exposed studs per row when a 4.8 mm head spans at
    // least three pixels and the two rows resolve separately.
    const int radius = cvRound(.0024 * lens.k(0, 0) / top[2]);
    if (radius >= 2 && cv::norm(corners[3] - corners[0]) > 4 * radius)
    {
      for (const auto& edge : {back, front})
      {
        // Stud centers are half a pitch from the edges. Skip both rails.
        for (const double offset : {-.028, -.012, -.004, .004, .012, .028})
        {
          const auto stud = lens.Project(top + edge * .5 + span.across * offset);
          cv::circle(layer, stud, radius, {62, 56, 50}, -1, cv::LINE_AA);
          cv::circle(layer, stud, radius, {175, 163, 148}, 1, cv::LINE_AA);
        }
      }
    }
  }
  // Paint the seam on the joint tie, beneath both conductive rails.
  // Keep a dark keyline around the amber seam even on distant pieces.
  for (const auto& span : visible)
  {
    if (span.section->feature != Feature::Joint)
      continue;
    const auto top = span.center + rotation * span.section->down;
    const auto a = top - span.across * halfTieLength;
    const auto b = top + span.across * halfTieLength;
    const cv::Point left = lens.Project(a), right = lens.Project(b);
    // Widen from 2 to 3 px when a stud spans at least 6 px
    const int width = cv::norm(right - left) >= 48 ? 3 : 2;
    raster(left, right, a[2], b[2], width + 2);
    cv::line(layer, left, right, {21, 20, 19}, width + 2, cv::LINE_AA);
    cv::line(layer, left, right, {34, 195, 255}, width, cv::LINE_AA);
  }
  // Draw both flanges first to keep the 4 mm running surfaces continuous
  for (int pass = 0; pass < 2; ++pass)
  {
    for (const auto& span : visible)
    {
      const int width = std::max(1, cvRound(.004 * lens.k(0, 0) / span.center[2]));
      const auto color = pass ? cv::Scalar(245, 235, 214) : cv::Scalar(68, 56, 43);
      const int size = pass ? width : width + 2;
      if (!pass)
      {
        raster(span.left, span.nextLeft, span.leftZ, span.nextLeftZ, size);
        raster(span.right, span.nextRight, span.rightZ, span.nextRightZ, size);
      }
      cv::line(layer, span.left, span.nextLeft, color, size, cv::LINE_AA);
      cv::line(layer, span.right, span.nextRight, color, size, cv::LINE_AA);
    }
  }
  if (z.empty())
  {
    cv::addWeighted(layer, .76, image, .24, 0, image);
    return;
  }

  // Depth strokes include the antialiased edges. Clip and blend only
  // the affected rows, retaining the original screen coordinates.
  auto composite = [&](const cv::Range& rows)
  {
    const cv::Rect bounds(0, rows.start, image.cols, rows.size());
    auto original = image(bounds);
    auto painted = layer(bounds);
    if (registered && capture)
    {
      // For registered HUD paint, fuse the foreground and 8 mm bridge
      // tests with the change test in HudDepth::Record. Unknown depth
      // and unchanged antialiasing pixels retain the previous surface.
      for (int y = rows.start; y < rows.end; ++y)
      {
        const auto* depth = depthMm.ptr<uint16_t>(y);
        const auto* bridge = bridgeMm.empty() ? nullptr : bridgeMm.ptr<uint16_t>(y);
        const auto* mm = z.ptr<uint16_t>(y);
        const auto* before = image.ptr<cv::Vec3b>(y);
        auto* after = layer.ptr<cv::Vec3b>(y);
        auto* out = capture->mm.ptr<uint16_t>(y);
        auto* kind = capture->surface.ptr<uint8_t>(y);
        for (int x = 0; x < image.cols; ++x)
        {
          if (!mm[x])
            continue;
          if ((depth[x] && mm[x] > depth[x] + FOREGROUND_MARGIN_MM) ||
              (bridge && bridge[x] && mm[x] > bridge[x] + 8))
            after[x] = before[x];
          else if (after[x] != before[x])
          {
            out[x] = mm[x];
            kind[x] = HudDepth::Scene;
          }
        }
      }
    }
    else
    {
      if (registered)
        original.copyTo(painted, ForegroundMask(z(bounds), depthMm(bounds)));
      if (!bridgeMm.empty())
      {
        // At shallow angles the near cheek hides the ends of the ties.
        // A tie depth stroke runs through its middle, up to 8 mm from
        // either edge. Both surfaces come from the same rail survey.
        const auto bridge = bridgeMm(bounds);
        original.copyTo(painted, (bridge != 0) & (z(bounds) > bridge + 8));
      }
      if (capture)
        capture->Record(bounds, original, painted, z(bounds));
    }
    cv::addWeighted(painted, .76, original, .24, 0, original);
  };
  if (firstRow <= lastRow)
    cv::parallel_for_(cv::Range(firstRow, lastRow + 1), composite);
}

namespace
{
constexpr int rows = 7, cols = 9;
constexpr double pitch = .025;
cv::Vec3d Vertex(int x, int y)
{
  return {(x - cols * .5) * pitch, (rows * .5 - y) * pitch, 0};
}

void DrawCornerMarker(cv::Mat& image,
                      const cv::Point2f& point,
                      int radius,
                      const cv::Point2f& right,
                      const cv::Point2f& down,
                      bool darkDiagonal)
{
  const cv::Rect frame({}, image.size());
  if (radius <= 2)
  {
    // Oblique cells can vanish under antialiasing at these sizes. Snap
    // the split to the nearest screen axes and center it between pixels.
    const bool aligned = right.x * down.y + right.y * down.x >= 0;
    const bool darkTopLeft = aligned == darkDiagonal;
    const cv::Point origin(cvFloor(point.x), cvFloor(point.y));
    for (int y = 1 - radius; y <= radius; ++y)
      for (int x = 1 - radius; x <= radius; ++x)
      {
        const auto pixel = origin + cv::Point(x, y);
        const cv::Point2f offset(x - .5f, y - .5f);
        if (frame.contains(pixel) && offset.dot(offset) <= radius * radius)
        {
          const bool black = ((x > 0) == (y > 0)) == darkTopLeft;
          image.at<cv::Vec3b>(pixel) = cv::Vec3b::all(black ? 0 : 255);
        }
      }
    return;
  }

  // Sample 4x4 subpixels to smooth the circle and both rotating boundaries.
  // Outside the circle, keep the original colored stroke.
  constexpr int samples = 4;
  constexpr int total = samples * samples;
  const cv::Point center = point;
  const int side = 2 * radius + 1;
  const cv::Rect patch = cv::Rect(center.x - radius, center.y - radius, side, side) & frame;
  for (int y = patch.y; y < patch.br().y; ++y)
    for (int x = patch.x; x < patch.br().x; ++x)
    {
      int covered = 0, white = 0;
      for (int v = 0; v < samples; ++v)
        for (int u = 0; u < samples; ++u)
        {
          const cv::Point2f offset(x - center.x + (u + .5f) / samples - .5f,
                                   y - center.y + (v + .5f) / samples - .5f);
          if (offset.dot(offset) > radius * radius)
            continue;

          // The signed areas give the sides of the two local grid lines
          const bool diagonal = (right.cross(offset) < 0) == (offset.cross(down) < 0);
          ++covered;
          if (diagonal != darkDiagonal)
            ++white;
        }
      auto& pixel = image.at<cv::Vec3b>(y, x);
      for (int c = 0; c < 3; ++c)
        pixel[c] = (pixel[c] * (total - covered) + 255 * white + total / 2) / total;
    }
}

struct CornerStyle
{
  int maxCheckerRadius;
  int colorPadding;
};

// At the full 8 px stroke width, Station has a 7–11 px color ring.
// Reprojected train views keep their 8–10 px ring.
constexpr CornerStyle stationCorners{7, 3};
constexpr CornerStyle projectedCorners{8, 2};

// Draw after projection so the quarters survive downsampling
void DrawCornerDots(cv::Mat& image, const std::vector<cv::Point2f>& corners, int maxRadius)
{
  constexpr int count = cols - 1;
  const double across = cv::norm(corners[count - 1] - corners.front()) / (count - 1);
  const double down = cv::norm(corners[corners.size() - count] - corners.front()) / (rows - 2);
  const double spacing = std::min(across, down);
  if (spacing < 2.5)
    return;

  // Limit the radius to 28% of the tighter grid spacing.
  // Below 4 px between corners, only a 2x2 checker fits.
  const int radius = spacing < 4 ? 1 : std::clamp(cvRound(.28 * spacing), 2, maxRadius);
  for (size_t i = 0; i < corners.size(); ++i)
  {
    // Follow the local row and column, using one neighbour at the edges.
    // The print starts with a black cell and alternates in both directions.
    const int x = i % count, y = i / count;
    const auto right = corners[x + 1 < count ? i + 1 : i] - corners[x ? i - 1 : i];
    const auto below = corners[y + 1 < rows - 1 ? i + count : i] - corners[y ? i - count : i];
    DrawCornerMarker(image, corners[i], radius, right, below, (x + y) % 2 == 0);
  }
}

// OpenCV's full-pattern drawing joins the end of one row to the start
// of the next. Connect only neighbours within each measured row.
void DrawHallwayCorners(cv::Mat& image, const std::vector<cv::Point2f>& corners)
{
  const std::array<cv::Scalar, rows - 1> colors{cv::Scalar(0, 0, 255), {0, 128, 255}, {0, 255, 255},
                                                {0, 255, 0},           {255, 255, 0}, {255, 0, 0}};
  for (size_t i = 0; i < corners.size(); ++i)
  {
    const auto& color = colors[i / (cols - 1)];
    if (i % (cols - 1))
      cv::line(image, corners[i - 1], corners[i], color, 4, cv::LINE_AA);
    cv::circle(image, corners[i], 5, color, cv::FILLED, cv::LINE_AA);
  }
}

// The HUD receives only corner pixels. Map the measured rays directly
// onto the flat print so a rigid pose fit needing image refinement
// cannot suppress a consistent grid.
std::vector<cv::Point2f> PrintCorners(const Scene& scene, std::vector<cv::Point2f> pixels, int cell)
{
  constexpr int width = cols - 1;
  if (pixels.size() != width * (rows - 1))
    return {};
  for (const auto& p : pixels)
    if (!(p.x >= 0 && p.x < 640 && p.y >= 0 && p.y < 480))
      return {};

  // Station is upright. Normalize the two possible detector orders.
  if (pixels[width - 1].x < pixels.front().x)
    std::reverse(pixels.begin(), pixels.end());
  const auto across = pixels[width - 1] - pixels.front();
  const auto down = pixels[pixels.size() - width] - pixels.front();
  if (across.x <= 0 || down.y <= 0 || across.cross(down) <= 0)
    return {};

  std::vector<cv::Point2f> grid, rays;
  for (int y = 1; y < rows; ++y)
    for (int x = 1; x < cols; ++x)
      grid.emplace_back(x, y);
  cv::undistortPoints(pixels, rays, scene.stationK, scene.stationD);
  const auto plane = cv::findHomography(grid, rays);
  cv::Mat inverse;
  if (plane.empty() || !cv::invert(plane, inverse))
    return {};

  // Fit all 48 intersections. Check the same 2 px residual budget in
  // the original distorted image, without discarding any observation.
  constexpr double limit = 2.;
  const Lens lens{scene.stationK, cv::Vec<double, 5>(scene.stationD.ptr<double>())};
  const cv::Matx33d toRay(plane);
  std::vector<cv::Point2f> measured;
  cv::perspectiveTransform(rays, measured, inverse);
  for (size_t i = 0; i < grid.size(); ++i)
  {
    const auto ray = toRay * cv::Vec3d(grid[i].x, grid[i].y, 1.);
    if (!(ray[2] > 0 && cv::norm(lens.Project(ray) - cv::Point2d(pixels[i])) <= limit))
      return {};
    // Stay within half a square of the assigned intersection, then
    // convert actual measurements to texture pixel centres.
    if (!(cv::norm(measured[i] - grid[i]) < .5))
      return {};
    measured[i] = measured[i] * cell - cv::Point2f(.5f, .5f);
  }
  return measured;
}

// Draw opaque strokes with a dark edge over both black and white cells.
void DrawTrainCorners(cv::Mat& image, const std::vector<cv::Point2f>& corners, CornerStyle style)
{
  constexpr int count = cols - 1;
  if (corners.size() != (rows - 1) * count)
    return;
  const std::array<cv::Scalar, rows - 1> colors{cv::Scalar(32, 36, 255), {0, 142, 255},
                                                {0, 248, 255},           {42, 255, 28},
                                                {255, 246, 0},           {255, 92, 36}};
  const cv::Scalar ink(12, 10, 10);

  // A side view compresses the columns much more than the rows. Limit
  // the stroke by row separation and the colored caps by column separation.
  const auto across = corners[count - 1] - corners[0];
  const double span = cv::norm(across);
  if (span < 1)
    return;
  const double spacing =
      std::abs(across.cross(corners[corners.size() - count] - corners[0])) / (span * (rows - 2));
  const int width = std::clamp(cvRound(.43 * spacing), 2, 8);
  const bool distinct = span / (count - 1) >= 14;
  // Keep a 1 px margin where the columns are too close for distinct markers
  const int radius = distinct ? width + style.colorPadding : width / 2 + 1;
  for (const int pad : {2, 0})
  {
    for (size_t i = 0; i < corners.size(); ++i)
    {
      const cv::Scalar color = pad ? ink : colors[i / count];
      if (i % count)
        cv::line(image, corners[i - 1], corners[i], color, width + 2 * pad, cv::LINE_AA);
      cv::circle(image, corners[i], radius + pad, color, cv::FILLED, cv::LINE_AA);
    }
  }
  DrawCornerDots(image, corners, style.maxCheckerRadius);
}
} // namespace

void DrawStationBoard(cv::Mat& image,
                      const cv::Affine3d& fromBoard,
                      const Lens& lens,
                      const std::vector<cv::Point2f>& corners)
{
  // Origin at the grid center, +Y up. Project every vertex through the
  // raw lens so the board stays fixed when the boxcar hides lower rows.
  std::array<cv::Point, (rows + 1) * (cols + 1)> grid;
  for (int y = 0; y <= rows; ++y)
    for (int x = 0; x <= cols; ++x)
      grid[y * (cols + 1) + x] = lens.Project(fromBoard * Vertex(x, y));
  cv::Mat layer = image.clone();
  for (int y = 0; y < rows; ++y)
    for (int x = 0; x < cols; ++x)
    {
      const int i = (cols + 1) * y + x;
      const cv::Point cell[] = {grid[i], grid[i + 1], grid[i + cols + 2], grid[i + cols + 1]};
      cv::fillConvexPoly(layer, cell, 4, cv::Scalar::all((x + y) % 2 ? 238 : 12), cv::LINE_AA);
    }
  cv::addWeighted(layer, .64, image, .36, 0, image);
  const std::vector<cv::Point> edge = {grid.front(), grid[cols], grid.back(),
                                       grid[rows * (cols + 1)]};
  cv::polylines(image, edge, true, {208, 224, 64}, 2, cv::LINE_AA);
  DrawTrainCorners(image, corners, stationCorners);
}

void DrawProjectedBoard(cv::Mat& image,
                        const cv::Affine3d& fromBoard,
                        const Lens& lens,
                        const Scene& scene,
                        BoardStyle style,
                        const std::vector<cv::Point2f>& corners,
                        const cv::Mat& depthMm,
                        HudDepth* capture)
{
  // Only the printed face is visible. Reject points behind the near plane
  // before perspective division, including a Falcon facing away from the wall.
  if (fromBoard.inv().translation()[2] <= 0)
    return;
  std::vector<cv::Point2f> quad;
  cv::Vec4d z;
  for (const auto& vertex : {Vertex(0, 0), Vertex(cols, 0), Vertex(cols, rows), Vertex(0, rows)})
  {
    const auto optical = fromBoard * vertex;
    if (optical[2] < .05 || std::abs(optical[0]) > 4 * optical[2] ||
        std::abs(optical[1]) > 4 * optical[2])
      return;
    z[quad.size()] = optical[2];
    quad.emplace_back(lens.Project(optical));
  }
  if (cv::contourArea(quad) < 12)
    return;
  auto bounds = cv::boundingRect(quad);
  bounds += cv::Size(4, 4);
  bounds -= cv::Point(2, 2);
  bounds &= cv::Rect(0, 0, image.cols, image.rows);
  if (bounds.empty())
    return;

  cv::Mat hidden, background, printMm;
  if (style == BoardStyle::Hallway && depthMm.type() == CV_16U && depthMm.size() == image.size())
  {
    std::array<cv::Point2d, 4> pixels;
    std::copy(quad.begin(), quad.end(), pixels.begin());
    hidden = PrintForeground(depthMm, bounds, pixels, z, capture ? &printMm : nullptr);
    background = image(bounds).clone();
  }

  // Render the OpenCV marks in the plane of the print. Applying a full
  // camera-pixel radius to the tiny foreshortened squares hides the grid.
  constexpr int cell = 16;
  static const cv::Mat print = []
  {
    cv::Mat texture(rows * cell, cols * cell, CV_8UC3, cv::Scalar::all(12));
    for (int y = 0; y < rows; ++y)
      for (int x = 0; x < cols; ++x)
        if ((x + y) % 2)
          texture(cv::Rect(x * cell, y * cell, cell, cell)).setTo(cv::Scalar::all(238));
    return texture;
  }();
  cv::Mat texture = print;
  auto projected = PrintCorners(scene, corners, cell);
  if (style == BoardStyle::Hallway && !projected.empty())
  {
    texture = print.clone();
    DrawHallwayCorners(texture, projected);
  }
  // Supersample just the visible tile at small projected sizes.
  const int scale = bounds.area() < 40000 ? 3 : 1;
  std::vector<cv::Point> outline;
  for (auto& p : quad)
  {
    p -= cv::Point2f(bounds.tl());
    outline.emplace_back(p);
    p = (p + cv::Point2f(.5f, .5f)) * scale - cv::Point2f(.5f, .5f);
  }
  const float right = print.cols - .5f, bottom = print.rows - .5f;
  const std::vector<cv::Point2f> source{
      {-.5f, -.5f}, {right, -.5f}, {right, bottom}, {-.5f, bottom}};
  const auto warp = cv::getPerspectiveTransform(source, quad);
  cv::Mat tile;
  cv::warpPerspective(texture, tile, warp, bounds.size() * scale, cv::INTER_LINEAR,
                      cv::BORDER_REPLICATE);
  if (scale > 1)
    cv::resize(tile, tile, bounds.size(), 0, 0, cv::INTER_AREA);
  cv::Mat roi = image(bounds), mask = cv::Mat::zeros(bounds.size(), CV_8U);
  cv::fillConvexPoly(mask, outline, 255);
  cv::addWeighted(tile, .85, roi, .15, 0, tile);
  tile.copyTo(roi, mask);
  cv::polylines(roi, outline, true, {208, 224, 64}, 1, cv::LINE_AA);
  if (!projected.empty())
  {
    cv::perspectiveTransform(projected, projected, warp);
    for (auto& point : projected)
      point = (point + cv::Point2f(.5f, .5f)) / scale - cv::Point2f(.5f, .5f);
    if (style == BoardStyle::Hallway)
      DrawCornerDots(roi, projected, projectedCorners.maxCheckerRadius);
    else
      DrawTrainCorners(roi, projected, projectedCorners);
  }
  if (!hidden.empty())
    background.copyTo(roi, hidden);
  if (capture && !printMm.empty())
    capture->Record(bounds, background, roi, printMm, true);
}
} // namespace OASIS::TRAIN
