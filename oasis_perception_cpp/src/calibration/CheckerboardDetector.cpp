/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "CheckerboardDetector.h"

#include <algorithm>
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
// OpenCV can extrapolate the last inner corner over an obstruction.
// Check actual square interiors, including the outer ring. Use contrast
// relative to the print so changing the room LEDs does not set a fixed
// brightness threshold. Either polarity and either corner order are valid.
bool CellsVisible(const cv::Mat& gray,
                  const cv::Size& grid,
                  const std::vector<cv::Point2f>& corners)
{
  if (grid.width < 2 || grid.height < 2 || corners.size() != static_cast<size_t>(grid.area()))
    return false;
  constexpr int cell = 12;
  constexpr double minimumFraction = 0.2;
  std::vector<cv::Point2f> ideal;
  for (int y = 1; y <= grid.height; ++y)
    for (int x = 1; x <= grid.width; ++x)
      ideal.emplace_back(x * cell, y * cell);

  const cv::Mat homography = cv::findHomography(ideal, corners);
  if (homography.empty() || !cv::checkRange(homography))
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

  cv::Mat print;
  cv::warpPerspective(gray, print, homography, size, cv::INTER_LINEAR | cv::WARP_INVERSE_MAP);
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
  if (grayImage.empty() || grayImage.type() != CV_8UC1)
    return detection;

  const cv::Size patternSize{m_options.checkerboardWidth, m_options.checkerboardHeight};

  if (m_options.useSbDetector)
  {
    int flags = 0;
    if (m_options.normalizeImage)
      flags |= cv::CALIB_CB_NORMALIZE_IMAGE;

    detection.found = cv::findChessboardCornersSB(grayImage, patternSize, detection.corners, flags);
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
  if (detection.found && m_options.checkCells &&
      !CellsVisible(grayImage, patternSize, detection.corners))
  {
    detection.found = false;
    detection.corners.clear();
  }
  return detection;
}
} // namespace CALIBRATION
} // namespace OASIS
