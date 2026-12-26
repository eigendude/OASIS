/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "tv.hpp"

#include "raster.hpp"
#include "scene.hpp"

#include <algorithm>
#include <bit>
#include <cmath>
#include <iomanip>
#include <map>
#include <numbers>
#include <stdexcept>

#include <opencv2/calib3d.hpp>
#include <opencv2/core/quaternion.hpp>
#include <opencv2/imgproc.hpp>

namespace OASIS::TRAIN
{
SavedDisplay ReadDisplay(std::istream& input, bool legacyJ1)
{
  std::string format, frame, extra;
  if (!legacyJ1 && (!(input >> format >> frame) || format != "oasis.tv/2" || frame != BASE_FRAME))
    throw std::invalid_argument("Expected oasis.tv/2 T0 state");
  int64_t stamp;
  cv::Vec3d center;
  cv::Quatd q;
  if (!(input >> stamp >> center[0] >> center[1] >> center[2] >> q.x >> q.y >> q.z >> q.w) ||
      stamp <= 0 || (input >> extra) || !cv::checkRange(center) ||
      !(std::abs(q.norm() - 1.) < 1e-6))
    throw std::invalid_argument("Invalid TV pose");
  const cv::Affine3d pose(q.toRotMat3x3(), center);
  return {stamp, legacyJ1 ? FromLegacyJ1() * pose : pose};
}

void WriteDisplay(std::ostream& output, const SavedDisplay& value)
{
  const auto p = value.panel.translation();
  const auto q = cv::Quatd::createFromRotMat(value.panel.rotation()).normalize();
  output << "oasis.tv/2 " << BASE_FRAME << ' ' << std::setprecision(17) << value.stamp << ' '
         << p[0] << ' ' << p[1] << ' ' << p[2] << ' ' << q.x << ' ' << q.y << ' ' << q.z << ' '
         << q.w << '\n';
}

namespace
{
struct Rim
{
  cv::Vec3d front; // Rightmost point, metres from the predicted left edge
  int width; // Number of continuous side pixels ending at this point
};

double Median(std::vector<double> values)
{
  const auto mid = values.begin() + values.size() / 2;
  std::nth_element(values.begin(), mid, values.end());
  return *mid;
}

// At a steep swivel the grid occupies only a few pixels per column.
// Background corners can crowd it out of the full-frame detector.
// Search one screen width either side of the last centre first, allowing
// half a width for motion and half for the panel. Always allow discovery
// outside the window and fit in the original camera coordinates.
bool FindGrid(const cv::Mat& gray,
              const cv::Matx33d& k,
              const cv::Affine3d& camera,
              const std::optional<cv::Affine3d>& previous,
              std::vector<cv::Point2f>& corners)
{
  const auto detect = [&](const cv::Mat& image)
  {
    return cv::findChessboardCornersSB(image, {9, 5}, corners,
                                       cv::CALIB_CB_ACCURACY | cv::CALIB_CB_EXHAUSTIVE);
  };
  if (previous)
  {
    const auto p = k * (camera.inv() * previous->translation());
    if (p[2] > TV_WIDTH / 2)
    {
      const double scale = TV_WIDTH / p[2];
      const cv::Point2d center(p[0] / p[2], p[1] / p[2]);
      const cv::Point2d margin(k(0, 0) * scale, k(1, 1) * scale);
      const cv::Rect frame({}, gray.size());
      const auto region = cv::Rect(center - margin, center + margin) & frame;
      // OpenCV needs a nontrivial image pyramid for the sector detector
      if (region != frame && region.width >= 64 && region.height >= 64 && detect(gray(region)))
      {
        for (auto& corner : corners)
          corner += cv::Point2f(region.tl());
        return true;
      }
    }
  }
  return detect(gray);
}

// The near side runs from the screen backwards into the case. Scan
// from Hallway's right so the separate rear casing cannot win by area.
void FindRims(const uint16_t* row,
              int cols,
              const cv::Vec3d& origin,
              const cv::Matx33d& rays,
              int y,
              double radius,
              std::vector<Rim>& rims)
{
  rims.clear();
  // Separate the case from the mount at a 20 mm depth jump
  constexpr int jump = 20;
  const auto point = [&](int x) { return origin + (rays * cv::Vec3d(x, y, 1)) * (row[x] * .001); };
  for (int end = cols - 2; end >= 3; --end)
  {
    if (!row[end] || std::abs(row[end + 1] - row[end]) < jump)
      continue;
    const auto front = point(end);
    // Test the actual discontinuity before cropping to the search area.
    if (std::abs(front[1]) > TV_HEIGHT / 2 || std::hypot(front[0], front[2]) > radius)
      continue;
    int start = end;
    while (start > 0 && row[start - 1] && std::abs(row[start] - row[start - 1]) < jump)
      --start;
    // Require at least four contiguous samples running at least 6 mm
    // behind the lip. Bound the horizontal length by the 70 mm case
    // thickness, independent of the last measured swivel angle.
    const auto extent = front - point(start);
    if (end - start >= 3 && extent[2] >= .006 && std::hypot(extent[0], extent[2]) <= .070)
      rims.push_back({front, end - start + 1});
    end = start;
  }
}

// Compare strips across scanlines before picking one per row. Reflections
// beyond the bezel can be farther right but scattered in range and column.
class RimVotes
{
public:
  void Add(int row, const cv::Vec3d& point)
  {
    if (m_candidates.empty() || m_candidates.back().row != row)
      ++m_rows;
    m_candidates.push_back({row, point});
    Visit(point,
          [&](Cell& cell)
          {
            if (cell.last != row)
            {
              cell.last = row;
              m_peak = std::max(m_peak, ++cell.rows);
            }
          });
  }

  size_t Rows() const { return m_rows; }

  std::vector<cv::Vec3d> Supported()
  {
    std::vector<cv::Vec3d> result;
    int last = -1;
    for (const auto& [row, point] : m_candidates)
    {
      if (row == last)
        continue;
      size_t support = 0;
      Visit(point, [&](const Cell& cell) { support = std::max(support, cell.rows); });
      // Keep the rightmost strip with at least two thirds of the peak
      // row support. The final metric test still counts all candidate
      // rows in its denominator, including rows excluded here.
      if (support * 3 >= m_peak * 2)
      {
        result.push_back(point);
        last = row;
      }
    }
    return result;
  }

private:
  struct Candidate
  {
    int row;
    cv::Vec3d point;
  };
  struct Cell
  {
    int last{-1};
    size_t rows{};
  };

  // Overlap three bins per axis. With the 20 mm inlier radius as
  // pitch, even a core centred on a bin boundary shares a vote.
  template<typename Visitor>
  void Visit(const cv::Vec3d& point, Visitor visit)
  {
    const int x = cvFloor(point[0] / .020);
    const int y = cvFloor(point[1] / .020);
    for (int i = x - 1; i <= x + 1; ++i)
      for (int j = y - 1; j <= y + 1; ++j)
        visit(m_cells[{i, j}]);
  }

  std::map<std::pair<int, int>, Cell> m_cells;
  std::vector<Candidate> m_candidates;
  size_t m_rows{};
  size_t m_peak{};
};
} // namespace

std::optional<cv::Vec2d> BezelShift(const cv::Affine3d& panel,
                                    const cv::Mat& depthMm,
                                    const cv::Matx33d& hallwayK,
                                    const cv::Affine3d& hallwayInT0)
{
  if (depthMm.type() != CV_16U || panel.rotation()(2, 1) < .95)
    return {};
  const auto toPanel = panel.inv() * hallwayInT0;
  const auto rays = toPanel.rotation() * hallwayK.inv();
  const auto origin = toPanel.translation() + cv::Vec3d(TV_WIDTH / 2, 0, 0);
  const auto rotation = panel.rotation();
  const cv::Vec3d up = rotation * cv::Vec3d(0, 1, 0);
  RimVotes votes;
  std::vector<Rim> rims;
  for (int y = 0; y < depthMm.rows; ++y)
  {
    // Search the chord of a quarter turn about the screen centre
    FindRims(depthMm.ptr<uint16_t>(y), depthMm.cols, origin, rays, y,
             TV_WIDTH / std::numbers::sqrt2, rims);
    for (const auto& rim : rims)
    {
      // Subtract the old leaning edge at this return's T0 height
      const auto p = rotation * rim.front;
      const auto delta = p - up * (p[2] / up[2]);
      votes.Add(y, {delta[0], delta[1], p[2]});
    }
  }
  const auto points = votes.Supported();
  if (points.size() < 96)
    return {};
  std::vector<double> xs, ys;
  for (const auto& p : points)
  {
    xs.push_back(p[0]);
    ys.push_back(p[1]);
  }
  const cv::Vec2d shift(Median(xs), Median(ys));
  double low = TV_HEIGHT, high = -TV_HEIGHT;
  // Near the wall the Kinect range can drift down the same narrow
  // silhouette. Require tight 3D support even when extra rows agree
  // only across the sightline. Never use those rows to extend the span.
  const auto eye = hallwayInT0.translation();
  const auto edge = panel * cv::Vec3d(-TV_WIDTH / 2, 0, 0);
  const auto ray = cv::normalize(shift + cv::Vec2d(edge[0] - eye[0], edge[1] - eye[1]));
  size_t inliers = 0, consistent = 0;
  for (const auto& p : points)
  {
    const cv::Vec2d error(p[0] - shift[0], p[1] - shift[1]);
    // Preserve the 20 mm core. Outside it allow up to 50 mm of range
    // error only within 10 mm of the same projected edge.
    if (cv::norm(error) > .020)
    {
      if (std::abs(error.dot(ray)) <= .050 &&
          std::abs(error[0] * ray[1] - error[1] * ray[0]) <= .010)
        ++consistent;
      continue;
    }
    ++consistent;
    ++inliers;
    low = std::min(low, p[2]);
    high = std::max(high, p[2]);
  }
  // At least two thirds of the rows spanning a quarter of the panel
  if (inliers < 96 || consistent * 3 < votes.Rows() * 2 || high - low < TV_HEIGHT / 4)
    return {};
  return shift;
}

void DisplayMotion::Calibrated(const cv::Affine3d& hallwayInT0)
{
  Interrupt();
  m_reference = hallwayInT0;
}

bool DisplayMotion::Update(std::chrono::nanoseconds stamp,
                           std::optional<cv::Vec2d> shift,
                           const cv::Affine3d& panel,
                           const cv::Affine3d& hallwayInT0)
{
  using namespace std::chrono_literals;
  if (stamp <= m_last)
    return false;
  // At 4 Hz tolerate one dropped sample
  if (stamp - m_last > 600ms)
    Interrupt();
  m_last = stamp;

  // Three times the observed median edge noise, in metres
  constexpr double minimum = .015;
  if (!shift || !(cv::norm(*shift) >= minimum))
  {
    Interrupt();
    // A restored file has no camera observation. Bind only on agreement
    // with the saved panel, so a move during downtime remains detectable.
    if (!m_reference && shift && cv::norm(*shift) < minimum)
      m_reference = hallwayInT0;
    return false;
  }

  if (m_reference)
  {
    // A different set of fixed prints can move the camera solution in
    // T0 with no change in the depth image. Express the same measured
    // edge in the original Hallway view, keeping range as well as bearing.
    const auto edge = panel * cv::Vec3d(-TV_WIDTH / 2, 0, 0);
    const auto observed = edge + cv::Vec3d((*shift)[0], (*shift)[1], 0);
    const auto local = hallwayInT0.inv() * observed;
    const auto delta = *m_reference * local - edge;
    // Compare at matching heights along the leaning edge
    const auto up = panel.rotation() * cv::Vec3d(0, 1, 0);
    if (!(cv::norm(delta - up * (delta[2] / up[2])) >= minimum))
    {
      Interrupt();
      return false;
    }
  }

  // Compare with a fixed anchor so a slow pan cannot pass as rest
  if (!m_anchor || cv::norm(*shift - *m_anchor) > .008)
  {
    m_anchor = shift;
    m_since = stamp;
  }
  if (stamp - m_since < 2s)
    return false;
  m_anchor.reset();
  return true;
}

std::optional<DisplayFix> LocateDisplay(const cv::Mat& falcon,
                                        const cv::Matx33d& falconK,
                                        const cv::Affine3d& falconInT0,
                                        const cv::Mat& depthMm,
                                        const cv::Matx33d& hallwayK,
                                        const cv::Affine3d& hallwayInT0,
                                        const std::optional<cv::Affine3d>& previousPanel)
{
  if (falcon.empty() || falcon.type() != CV_8UC3 || depthMm.type() != CV_16U)
    return {};
  // service.oasis locate mode, ten by six squares on a 1920 by 1080 canvas
  constexpr double square = TV_WIDTH * 150 / 1920;
  std::vector<cv::Point3d> model;
  for (int y = 2; y >= -2; --y)
    for (int x = -4; x <= 4; ++x)
      model.emplace_back(x * square, y * square, 0.);
  std::vector<cv::Point2f> corners;
  cv::Mat gray;
  cv::cvtColor(falcon, gray, cv::COLOR_BGR2GRAY);
  if (!FindGrid(gray, falconK, falconInT0, previousPanel, corners))
    return {};
  // The panel swivels but stays upright. Resolve the grid's half turn.
  if (corners.front().x > corners[8].x)
    std::reverse(corners.begin(), corners.end());
  cv::Vec3d rotation, translation;
  if (!cv::solvePnP(model, corners, falconK, {}, rotation, translation, false, cv::SOLVEPNP_IPPE))
    return {};
  cv::solvePnPRefineLM(model, corners, falconK, {}, rotation, translation);
  const auto pose = falconInT0 * cv::Affine3d(rotation, translation);
  // Require a forward projection and a vertical axis within 18 degrees of up
  if (!(translation[2] > TV_WIDTH / 2 && pose.rotation()(2, 1) > .95))
    return {};
  std::vector<cv::Point2d> projected;
  cv::projectPoints(model, rotation, translation, falconK, {}, projected);
  double sum = 0;
  for (size_t i = 0; i < corners.size(); ++i)
  {
    const auto residual = projected[i] - cv::Point2d(corners[i]);
    // A locally displaced strip of the display can pass the mean
    // error check. Reject a corner off by more than two pixels.
    const double squared = residual.dot(residual);
    if (squared > 4.)
      return {};
    sum += squared;
  }
  // The real screen spans about 140 pixels. Reject even a one-pixel RMS.
  const double rms = std::sqrt(sum / corners.size());
  if (!(rms < 1.))
    return {};

  // Use coordinates at the predicted left edge, with +Z towards Falcon
  const auto toEdge = pose.inv() * hallwayInT0;
  const auto rays = toEdge.rotation() * hallwayK.inv();
  const auto origin = toEdge.translation() + cv::Vec3d(TV_WIDTH / 2, 0, 0);
  std::vector<Rim> rows, rims;
  std::vector<double> xs, zs;
  for (int y = 0; y < depthMm.rows; ++y)
  {
    // Allow up to 85 mm of discrepancy between camera surveys
    FindRims(depthMm.ptr<uint16_t>(y), depthMm.cols, origin, rays, y, .085, rims);
    if (!rims.empty())
    {
      rows.push_back(rims.front());
      xs.push_back(rims.front().front[0]);
      zs.push_back(rims.front().front[2]);
    }
  }
  // Use one vote per row regardless of the visible thickness. Remove
  // endpoints more than 15 mm from the typical front corner.
  if (rows.empty())
    return {};
  const double x = Median(xs), z = Median(zs);
  std::erase_if(rows, [&](const Rim& row)
                { return std::hypot(row.front[0] - x, row.front[2] - z) > .015; });
  double low = TV_HEIGHT, high = -TV_HEIGHT;
  size_t samples = 0;
  std::vector<cv::Point2f> yz;
  // Intersect each measured sightline with the side plane at the
  // median lateral offset. This keeps range drift along the camera
  // ray from looking like lean when Hallway sees the screen face.
  // Require the camera to be outside the 85 mm correction cylinder.
  if (origin[0] >= -.085)
    return {};
  zs.clear();
  for (const auto& [p, width] : rows)
  {
    samples += width;
    low = std::min(low, p[1]);
    high = std::max(high, p[1]);
    const auto side = origin + (p - origin) * ((x - origin[0]) / (p[0] - origin[0]));
    yz.emplace_back(side[1], side[2]);
  }
  // Require at least 32 scanlines spanning a quarter of the panel
  if (rows.size() < 32 || samples < 200 || high - low < TV_HEIGHT / 4)
    return {};

  // Fit only the lean about the screen's right axis, keeping Falcon's
  // swivel and height. Downweight errors beyond 3 mm (Kinect noise).
  cv::Vec4f line;
  cv::fitLine(yz, line, cv::DIST_HUBER, .003, .0001, .0001);
  // A tilt disagreement above three degrees indicates a different edge
  if (std::abs(line[0]) < std::cos(CV_PI / 60))
    return {};
  const double slope = line[1] / line[0];
  for (const auto& point : yz)
    zs.push_back(point.y - slope * point.x);
  const cv::Vec3d shift(x, 0, Median(zs));
  const cv::Affine3d correction(cv::Vec3d(std::atan(slope), 0, 0), shift);
  std::vector<double> distances;
  const auto inverse = correction.inv();
  for (const auto& row : rows)
  {
    const auto residual = inverse * row.front;
    distances.push_back(std::hypot(residual[0], residual[2]));
  }
  return DisplayFix{pose * correction, rms, Median(distances), samples, shift, hallwayInT0};
}

std::array<cv::Vec3d, 4> TvTagCorners(const cv::Affine3d& panel)
{
  // Metres from screen centre, bottom left first. The Falcon grid and
  // Hallway silhouette at two swivel angles constrain the 151 mm print.
  // Keep the small differential curl of the four corners below the tape.
  return {panel * cv::Vec3d(.244, -.512, -.008), panel * cv::Vec3d(.395, -.509, -.016),
          panel * cv::Vec3d(.392, -.358, -.020), panel * cv::Vec3d(.242, -.361, -.019)};
}

ScreenProjection::ScreenProjection(const cv::Matx33d& k, const cv::Affine3d& panel)
{
  plane = panel.rotation();
  for (int i = 0; i < 3; ++i)
    plane(i, 2) = panel.translation()[i];
  plane = k * plane;
  // The eye's signed distance along panel +Z determines which side we
  // see. Treat sub-nanometre roundoff at the edge as coplanar.
  const double eyeZ = -panel.translation().dot(panel.rotation() * cv::Vec3d(0, 0, 1));
  frontVisible = eyeZ > 1e-9 && cv::invert(plane, inverse) != 0;
}

bool ScreenProjection::Contains(const cv::Vec3d& p)
{
  return p[2] > 0 && p[2] <= 1. / NEAR_PLANE && std::abs(p[0]) <= p[2] * TV_WIDTH / 2 &&
         std::abs(p[1]) <= p[2] * TV_HEIGHT / 2;
}

void DrawDisplay(cv::Mat& image,
                 const Display& display,
                 const cv::Matx33d& k,
                 const cv::Affine3d& fromT0,
                 const cv::Mat& depthMm,
                 std::span<uint64_t> orbit,
                 cv::Mat* paintedMm)
{
  const auto& texture = display.bgr;
  if (!display.inT0 || texture.empty() || texture.type() != CV_8UC3 ||
      (!orbit.empty() && orbit.size() != image.total()) ||
      (paintedMm && (paintedMm->type() != CV_16U || paintedMm->size() != image.size())) ||
      (!depthMm.empty() && (depthMm.type() != CV_16U || depthMm.size() != image.size())))
    return;
  const auto panel = fromT0 * *display.inT0;
  const ScreenProjection projection(k, panel);
  if (!projection.frontVisible)
    return;
  cv::Rect bounds;
  const cv::Rect frame({}, image.size());
  for (double x : {-TV_WIDTH / 2, TV_WIDTH / 2})
    for (double y : {-TV_HEIGHT / 2, TV_HEIGHT / 2})
    {
      const auto p = projection.plane * cv::Vec3d(x, y, 1);
      // Fall back to per-ray clipping if a corner crosses the near plane
      if (p[2] < NEAR_PLANE)
        bounds = frame;
      else
        bounds |= cv::Rect(cvFloor(p[0] / p[2]), cvFloor(p[1] / p[2]), 2, 2);
    }
  bounds &= frame;
  if (bounds.empty())
    return;
  const double sx = texture.cols / TV_WIDTH;
  const double sy = texture.rows / TV_HEIGHT;
  const cv::Matx33d uv(sx, 0, (texture.cols - 1) / 2., 0, -sy, (texture.rows - 1) / 2., 0, 0, 1);
  const cv::Matx33d offset(1, 0, bounds.x, 0, 1, bounds.y, 0, 0, 1);
  cv::Mat patch;
  cv::warpPerspective(texture, patch, uv * projection.inverse * offset, bounds.size(),
                      cv::INTER_LINEAR | cv::WARP_INVERSE_MAP, cv::BORDER_REPLICATE);
  for (int y = bounds.y; y < bounds.br().y; ++y)
  {
    auto* dst = image.ptr<cv::Vec3b>(y);
    const auto* src = patch.ptr<cv::Vec3b>(y - bounds.y);
    for (int x = bounds.x; x < bounds.br().x; ++x)
    {
      const auto p = projection.inverse * cv::Vec3d(x, y, 1);
      if (!ScreenProjection::Contains(p))
        continue;
      const auto color = src[x - bounds.x];
      // Allow 9 cm of depth disagreement for returns from the set itself
      constexpr double margin = .09;
      if (!orbit.empty())
      {
        auto& cell = orbit[y * image.cols + x];
        const float previous = std::bit_cast<float>(uint32_t(cell >> 32));
        if (previous > 0 && 1. / previous + margin < 1. / p[2])
          continue;
        cell = (uint64_t{std::bit_cast<uint32_t>(float(p[2]))} << 32) | (color[2] << 16) |
               (color[1] << 8) | color[0];
      }
      else
      {
        const int mm = depthMm.empty() ? 0 : depthMm.at<uint16_t>(y, x);
        const auto painted = paintedMm ? paintedMm->at<uint16_t>(y, x) : 0;
        if ((!mm || mm * .001 + margin >= 1. / p[2]) && (!painted || painted * .001 >= 1. / p[2]))
        {
          dst[x] = color;
          if (paintedMm)
            paintedMm->at<uint16_t>(y, x) = cv::saturate_cast<uint16_t>(1000. / p[2]);
        }
      }
    }
  }
}
} // namespace OASIS::TRAIN
