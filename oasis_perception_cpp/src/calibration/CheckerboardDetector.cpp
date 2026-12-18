/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "CheckerboardDetector.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

namespace
{
// Maximum cornerSubPix optimizer iterations
constexpr int SUBPIX_MAX_ITERATIONS = 30;

// Required epsilon, in pixels, for cornerSubPix optimizer convergence
constexpr double SUBPIX_EPSILON = 0.001;

// Map the local mean to 100 of 255. White cells at twice the mean
// retain headroom. Zero denominators yield zero in CV_8U.
constexpr double MEAN_LEVEL = 100.0;

// Locate a large print at half resolution. A projected Station square
// spans roughly 32 SD pixels. Smooth sensor noise, then estimate lighting
// over a square so the estimate cannot follow individual dark cells.
cv::Mat CorrectShading(const cv::Mat& image, cv::Mat& background)
{
  cv::Mat small;
  cv::pyrDown(image, small);

  // One pixel at half resolution, well inside a printed square
  cv::GaussianBlur(small, small, {5, 5}, 1.0);

  // Estimate only the slow variation on a coarser grid. Each sample
  // covers eight SD pixels. Four such samples span a nominal square.
  const cv::Size coarse{std::max(1, small.cols / 4), std::max(1, small.rows / 4)};
  cv::resize(small, background, coarse, 0, 0, cv::INTER_AREA);
  cv::GaussianBlur(background, background, {}, 4.0);
  cv::resize(background, background, small.size());

  cv::divide(small, background, small, MEAN_LEVEL);
  return small;
}

// Pixels per square in the rectified print used to check cell interiors
constexpr int CELL_PIXELS = 12;

// A projective transform preserves straight lines. Measure the center
// point's perpendicular distance to the chord in local square units.
// Unequal spacing along the line is expected under perspective.
bool BentLine(cv::Point2d before, cv::Point2d center, cv::Point2d after)
{
  const auto chord = after - before;
  const double squared = chord.dot(chord);
  // A two-square chord gives a local pitch of half its length
  return !(squared > 0 && 2 * CELL_PIXELS * std::abs(chord.cross(center - before)) <= squared);
}

// A covered corner can snap to a nearby boxcar feature while the cell
// interiors still alternate. Check every observation against the same
// projective grid. The local pitch accounts for perspective and resolution.
bool GridConsistent(const cv::Size& grid,
                    const std::vector<cv::Point2f>& corners,
                    const std::vector<cv::Point2f>& ideal,
                    const cv::Mat& homography,
                    bool strict)
{
  // Station clear-board residuals stayed below 0.09 square. Even one
  // displaced corner matters, so do not average it away or use RANSAC.
  constexpr double maxFraction = 0.10;
  std::vector<cv::Point2f> projected;
  cv::perspectiveTransform(ideal, projected, homography);
  for (int y = 0; y < grid.height; ++y)
  {
    for (int x = 0; x < grid.width; ++x)
    {
      const int i = y * grid.width + x;
      const int nextX = i + (x + 1 < grid.width ? 1 : -1);
      const int nextY = i + (y + 1 < grid.height ? grid.width : -grid.width);
      const double pitch = std::min(cv::norm(projected[nextX] - projected[i]),
                                    cv::norm(projected[nextY] - projected[i]));
      const double error = cv::norm(corners[i] - projected[i]);
      if (!std::isfinite(pitch) || pitch <= 0 || !(error <= maxFraction * pitch))
        return false;

      if (!strict)
        continue;

      // A covered outer corner has no neighbors on its far side. Its
      // fitted position can pass even when one side of the adjoining cell
      // is skewed. Compare the *vectors* with the perspective prediction,
      // allowing the same tenth of a local square as the point test.
      for (const int neighbor : {nextX, nextY})
      {
        const auto observed = corners[neighbor] - corners[i];
        const auto expected = projected[neighbor] - projected[i];
        if (cv::norm(observed - expected) > maxFraction * pitch)
          return false;
      }

      // Fitting the grid to all corners pulls it toward a displaced point.
      // Below the global limit, reject only if the same corner deviates by
      // more than one rectified pixel from both the grid and a local line.
      if (error * CELL_PIXELS > pitch)
      {
        if (x > 0 && x + 1 < grid.width && BentLine(corners[i - 1], corners[i], corners[i + 1]))
          return false;
        if (y > 0 && y + 1 < grid.height &&
            BentLine(corners[i - grid.width], corners[i], corners[i + grid.width]))
          return false;
      }
    }
  }
  return true;
}

// OpenCV can extrapolate the last inner corner over an obstruction.
// Check actual square interiors, including the outer ring. Use contrast
// relative to the print so changing the room LEDs does not set a fixed
// brightness threshold. Either polarity and either corner order are valid.
bool CellsVisible(const cv::Mat& gray,
                  const cv::Size& grid,
                  const std::vector<cv::Point2f>& corners,
                  bool strict)
{
  if (grid.width < 2 || grid.height < 2 || corners.size() != static_cast<size_t>(grid.area()))
    return false;
  constexpr int cell = CELL_PIXELS;
  constexpr double minimumFraction = 0.2;
  std::vector<cv::Point2f> ideal;
  for (int y = 1; y <= grid.height; ++y)
    for (int x = 1; x <= grid.width; ++x)
      ideal.emplace_back(x * cell, y * cell);

  const cv::Mat homography = cv::findHomography(ideal, corners);
  if (homography.empty() || !cv::checkRange(homography) ||
      !GridConsistent(grid, corners, ideal, homography, strict))
    return false;

  const cv::Size size{(grid.width + 1) * cell, (grid.height + 1) * cell};
  std::vector<cv::Point2f> bounds{{0, 0},
                                  {static_cast<float>(size.width), 0},
                                  {static_cast<float>(size.width), static_cast<float>(size.height)},
                                  {0, static_cast<float>(size.height)}};
  cv::perspectiveTransform(bounds, bounds, homography);
  for (const auto& p : bounds)
    if (!(p.x >= 0 && p.x < gray.cols && p.y >= 0 && p.y < gray.rows))
      return false;

  // Include a narrow margin of the same exposure. A dark obstruction
  // can replace a dark outside cell without moving any inner corner.
  constexpr int margin = cell / 3;
  const cv::Matx33d offset{1, 0, -margin, 0, 1, -margin, 0, 0, 1};
  cv::Mat sheet;
  cv::warpPerspective(gray, sheet, homography * offset, size + cv::Size{2 * margin, 2 * margin},
                      cv::INTER_LINEAR | cv::WARP_INVERSE_MAP);
  const cv::Mat print = sheet(cv::Rect{margin, margin, size.width, size.height});
  std::vector<double> above(grid.width + 1);
  std::vector<double> contrasts;
  for (int y = 0; y <= grid.height; ++y)
  {
    double left = 0;
    for (int x = 0; x <= grid.width; ++x)
    {
      const cv::Rect patch{x * cell + cell / 4, y * cell + cell / 4, cell / 2, cell / 2};
      const double value = cv::mean(print(patch))[0];
      const int sign = (x + y) % 2 == 0 ? 1 : -1;
      if (x > 0)
        contrasts.push_back(sign * (value - left));
      if (y > 0)
        contrasts.push_back(sign * (value - above[x]));
      above[x] = left = value;
    }
  }
  auto median = contrasts.begin() + contrasts.size() / 2;
  std::nth_element(contrasts.begin(), median, contrasts.end());
  const double typical = *median;
  if (typical == 0)
    return false;
  // A dark corner on the white sheet has two outside edges. Require
  // both at their predicted locations, independent of print orientation.
  // Use the same within-frame contrast scale as the interior tests.
  for (int y : {0, grid.height})
    for (int x : {0, grid.width})
    {
      const int sign = (x + y) % 2 == 0 ? 1 : -1;
      if (sign * typical >= 0)
        continue;
      const int u = margin + x * cell + cell / 4;
      const int v = margin + y * cell + cell / 4;
      const int column = x == 0 ? 0 : margin + size.width;
      const int row = y == 0 ? 0 : margin + size.height;
      const double inside = cv::mean(sheet(cv::Rect{u, v, cell / 2, cell / 2}))[0];
      const double side = cv::mean(sheet(cv::Rect{column, v, margin, cell / 2}))[0];
      const double end = cv::mean(sheet(cv::Rect{u, row, cell / 2, margin}))[0];
      if (std::min(side, end) - inside < minimumFraction * std::abs(typical))
        return false;
    }
  return std::all_of(contrasts.begin(), contrasts.end(),
                     [typical](double contrast) { return contrast / typical >= minimumFraction; });
}
} // namespace

namespace OASIS
{
namespace CALIBRATION
{
CheckerboardDetector::CheckerboardDetector(CheckerboardDetectorOptions options) : m_options(options)
{
  if (m_options.checkerboardWidth <= 0)
    throw std::invalid_argument("Checkerboard width must be positive");

  if (m_options.checkerboardHeight <= 0)
    throw std::invalid_argument("Checkerboard height must be positive");
}

CheckerboardDetection CheckerboardDetector::Detect(const cv::Mat& grayImage) const
{
  CheckerboardDetection detection{};
  if (grayImage.empty() || grayImage.type() != CV_8UC1 ||
      (m_options.checkCells && !cv::hasNonZero(grayImage != grayImage.at<uchar>(0, 0))))
  {
    detection.valid = false;
    return detection;
  }

  const cv::Size patternSize{m_options.checkerboardWidth, m_options.checkerboardHeight};

  cv::Mat background;
  if (m_options.useSbDetector)
  {
    int flags = 0;
    if (m_options.normalizeImage)
      flags |= cv::CALIB_CB_NORMALIZE_IMAGE;

    const cv::Mat search =
        m_options.correctShading ? CorrectShading(grayImage, background) : grayImage;
    detection.found = cv::findChessboardCornersSB(search, patternSize, detection.corners, flags);
    if (detection.found && !background.empty())
    {
      // pyrDown samples even input pixels, including for odd image sizes
      for (auto& corner : detection.corners)
        corner *= 2.0F;
    }
  }
  else
  {
    int flags = 0;
    if (m_options.adaptiveThresh)
      flags |= cv::CALIB_CB_ADAPTIVE_THRESH;
    if (m_options.normalizeImage)
      flags |= cv::CALIB_CB_NORMALIZE_IMAGE;
    if (m_options.fastCheck)
      flags |= cv::CALIB_CB_FAST_CHECK;

    detection.found = cv::findChessboardCorners(grayImage, patternSize, detection.corners, flags);
    if (detection.found && m_options.refineCorners)
    {
      // Pixel radius of the cornerSubPix search window
      const cv::Size subpixWindowSize{11, 11};

      // Disabled zone around each cornerSubPix search window center
      const cv::Size subpixZeroZone{-1, -1};

      const cv::TermCriteria criteria{cv::TermCriteria::EPS + cv::TermCriteria::COUNT,
                                      SUBPIX_MAX_ITERATIONS, SUBPIX_EPSILON};
      cv::cornerSubPix(grayImage, detection.corners, subpixWindowSize, subpixZeroZone, criteria);
    }
  }
  if (detection.found && m_options.checkCells)
  {
    // Validate all cells on the same exposure at original resolution.
    // Never infer visibility from the previous frame or from corners alone.
    cv::Mat corrected;
    if (!background.empty())
    {
      cv::resize(background, background, grayImage.size());
      cv::divide(grayImage, background, corrected, MEAN_LEVEL);
    }
    if (!CellsVisible(corrected.empty() ? grayImage : corrected, patternSize, detection.corners,
                      m_options.strictGrid))
    {
      detection.valid = false;
      detection.found = false;
      detection.corners.clear();
    }
  }
  if (!detection.found)
    detection.corners.clear();
  return detection;
}
} // namespace CALIBRATION
} // namespace OASIS
