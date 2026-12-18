/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "calibration/CheckerboardDetector.h"

#include <algorithm>
#include <stdexcept>
#include <vector>

#include <gtest/gtest.h>
#include <opencv2/imgproc.hpp>

using OASIS::CALIBRATION::CheckerboardDetection;
using OASIS::CALIBRATION::CheckerboardDetector;
using OASIS::CALIBRATION::CheckerboardDetectorOptions;

namespace
{
CheckerboardDetectorOptions CreateDefaultOptions()
{
  CheckerboardDetectorOptions options{};
  options.checkerboardWidth = 8;
  options.checkerboardHeight = 6;
  options.useSbDetector = true;
  options.refineCorners = true;
  options.adaptiveThresh = true;
  options.normalizeImage = true;
  options.fastCheck = true;
  return options;
}

cv::Mat CreateCheckerboardImage(int innerCornersX, int innerCornersY)
{
  constexpr int squareSize = 72;
  constexpr int margin = 72;

  const int squaresX = innerCornersX + 1;
  const int squaresY = innerCornersY + 1;
  cv::Mat image{(squaresY * squareSize) + (2 * margin), (squaresX * squareSize) + (2 * margin),
                CV_8UC1, cv::Scalar{255}};

  for (int y = 0; y < squaresY; ++y)
  {
    for (int x = 0; x < squaresX; ++x)
    {
      if ((x + y) % 2 == 0)
      {
        const cv::Rect square{margin + (x * squareSize), margin + (y * squareSize), squareSize,
                              squareSize};
        image(square).setTo(cv::Scalar{0});
      }
    }
  }

  return image;
}
} // namespace

TEST(CheckerboardDetector, SbDetectorDetectsCheckerboard)
{
  const CheckerboardDetectorOptions options = CreateDefaultOptions();
  CheckerboardDetector detector{options};

  const cv::Mat image =
      CreateCheckerboardImage(options.checkerboardWidth, options.checkerboardHeight);
  const CheckerboardDetection detection = detector.Detect(image);

  EXPECT_TRUE(detection.found);
  EXPECT_EQ(detection.corners.size(),
            static_cast<size_t>(options.checkerboardWidth * options.checkerboardHeight));
}

TEST(CheckerboardDetector, ClassicDetectorDetectsCheckerboard)
{
  CheckerboardDetectorOptions options = CreateDefaultOptions();
  options.useSbDetector = false;
  CheckerboardDetector detector{options};

  const cv::Mat image =
      CreateCheckerboardImage(options.checkerboardWidth, options.checkerboardHeight);
  const CheckerboardDetection detection = detector.Detect(image);

  EXPECT_TRUE(detection.found);
  EXPECT_EQ(detection.corners.size(),
            static_cast<size_t>(options.checkerboardWidth * options.checkerboardHeight));
}

TEST(CheckerboardDetector, RejectsBlankImage)
{
  const CheckerboardDetectorOptions options = CreateDefaultOptions();
  CheckerboardDetector detector{options};

  const cv::Mat image{480, 640, CV_8UC1, cv::Scalar{127}};
  const CheckerboardDetection detection = detector.Detect(image);

  EXPECT_FALSE(detection.found);
  EXPECT_TRUE(detection.corners.empty());
}

TEST(CheckerboardDetector, RejectsEmptyImageWithoutThrowing)
{
  const CheckerboardDetector detector{CreateDefaultOptions()};

  CheckerboardDetection detection{};
  EXPECT_NO_THROW(detection = detector.Detect(cv::Mat{}));
  EXPECT_FALSE(detection.found);
  EXPECT_TRUE(detection.corners.empty());
}

TEST(CheckerboardDetector, TinyImageDoesNotThrow)
{
  const CheckerboardDetector detector{CreateDefaultOptions()};
  const cv::Mat image{1, 1, CV_8UC1, cv::Scalar{0}};

  CheckerboardDetection detection{};
  EXPECT_NO_THROW(detection = detector.Detect(image));
  EXPECT_FALSE(detection.found);
}

TEST(CheckerboardDetector, RejectsUnsupportedImageTypesWithoutThrowing)
{
  const CheckerboardDetector detector{CreateDefaultOptions()};
  const std::vector<cv::Mat> images{
      cv::Mat{480, 640, CV_8UC3, cv::Scalar{0, 0, 0}},
      cv::Mat{480, 640, CV_16UC1, cv::Scalar{0}},
      cv::Mat{480, 640, CV_32FC1, cv::Scalar{0.0}},
  };

  for (const cv::Mat& image : images)
  {
    CheckerboardDetection detection{};
    EXPECT_NO_THROW(detection = detector.Detect(image));
    EXPECT_FALSE(detection.found);
    EXPECT_TRUE(detection.corners.empty());
  }
}

TEST(CheckerboardDetector, InvalidFrameDoesNotPreventLaterDetection)
{
  const CheckerboardDetectorOptions options = CreateDefaultOptions();
  const CheckerboardDetector detector{options};

  const CheckerboardDetection invalidDetection = detector.Detect(cv::Mat{});
  const CheckerboardDetection validDetection = detector.Detect(
      CreateCheckerboardImage(options.checkerboardWidth, options.checkerboardHeight));

  EXPECT_FALSE(invalidDetection.found);
  EXPECT_TRUE(validDetection.found);
}

TEST(CheckerboardDetector, InvalidDimensionsThrow)
{
  CheckerboardDetectorOptions options = CreateDefaultOptions();

  options.checkerboardWidth = 0;
  EXPECT_THROW(CheckerboardDetector{options}, std::invalid_argument);

  options = CreateDefaultOptions();
  options.checkerboardHeight = 0;
  EXPECT_THROW(CheckerboardDetector{options}, std::invalid_argument);
}

TEST(CheckerboardDetector, RejectCoveredOuterSquareEvenWithAllInnerCorners)
{
  CheckerboardDetectorOptions options = CreateDefaultOptions();
  options.checkCells = true;
  const CheckerboardDetector detector{options};
  cv::Mat image = CreateCheckerboardImage(options.checkerboardWidth, options.checkerboardHeight);
  EXPECT_TRUE(detector.Detect(image).found);
  cv::Mat dim;
  image.convertTo(dim, CV_8U, 0.15, 10);
  EXPECT_TRUE(detector.Detect(dim).found);

  // Occlude only the middle of one outside square, away from its corner.
  image(cv::Rect{86, 86, 44, 44}).setTo(cv::Scalar{255});
  EXPECT_TRUE(CheckerboardDetector{CreateDefaultOptions()}.Detect(image).found);
  const CheckerboardDetection detection = detector.Detect(image);
  EXPECT_FALSE(detection.found);
  EXPECT_TRUE(detection.corners.empty());
}

TEST(CheckerboardDetector, ShadingCorrectionUsesCurrentCellsAndOriginalPixelCoordinates)
{
  CheckerboardDetectorOptions options = CreateDefaultOptions();
  options.checkCells = true;
  options.correctShading = true;
  const CheckerboardDetector detector{options};

  // Project the fixture's 72 pixel squares onto the Station grid at half
  // that pitch and vary the illumination across the board by almost 10x.
  cv::Mat image;
  cv::resize(CreateCheckerboardImage(8, 6), image, {}, 0.5, 0.5, cv::INTER_AREA);
  for (int y = 0; y < image.rows; ++y)
  {
    for (int x = 0; x < image.cols; ++x)
    {
      auto& intensity = image.at<unsigned char>(y, x);
      intensity = intensity == 0 ? 2 : static_cast<unsigned char>(12 + 100 * x / image.cols);
    }
  }
  const cv::Mat original = image.clone();
  const auto clear = detector.Detect(image);
  ASSERT_TRUE(clear.found);
  ASSERT_EQ(clear.corners.size(), 48U);
  EXPECT_EQ(cv::countNonZero(original != image), 0);

  // Either order is legal. First inner corners are two pitches from the edges.
  const auto limits = cv::boundingRect(clear.corners);
  EXPECT_NEAR(limits.x, 72, 2);
  EXPECT_NEAR(limits.y, 72, 2);
  EXPECT_NEAR(limits.width, 7 * 36, 3);
  EXPECT_NEAR(limits.height, 5 * 36, 3);

  // Hide just the center of the outside black cell, leaving inner corners
  image(cv::Rect{43, 43, 22, 22}).setTo(cv::Scalar{28});
  EXPECT_FALSE(detector.Detect(image).found);
  EXPECT_FALSE(detector.Detect(cv::Mat::zeros(image.size(), CV_8UC1)).found);
  EXPECT_TRUE(detector.Detect(original).found);
}

TEST(CheckerboardDetector, RejectWarpedGridEvenWhenAllSquaresAlternate)
{
  CheckerboardDetectorOptions options = CreateDefaultOptions();
  const cv::Mat print = CreateCheckerboardImage(8, 6);
  // Bend a lower row or right column while keeping the square interiors intact.
  // The smaller bend moves the corner just under a tenth of a 72 px square.
  for (const cv::Point2f offset : {cv::Point2f{0, 14}, cv::Point2f{0, 7}, cv::Point2f{7, 0}})
  {
    const cv::Point center = offset.x == 0 ? cv::Point{576, 504} : cv::Point{648, 432};
    cv::Mat map(print.size(), CV_32FC2);
    for (int y = 0; y < print.rows; ++y)
      for (int x = 0; x < print.cols; ++x)
      {
        const double radius = cv::norm(cv::Point(x, y) - center);
        const double weight = std::clamp((60.0 - radius) / 36.0, 0.0, 1.0);
        map.at<cv::Vec2f>(y, x) = {static_cast<float>(x + offset.x * weight),
                                   static_cast<float>(y + offset.y * weight)};
      }
    cv::Mat bent;
    cv::remap(print, bent, map, {}, cv::INTER_LINEAR);
    options.checkCells = false;
    ASSERT_TRUE(CheckerboardDetector{options}.Detect(bent).found);
    options.checkCells = true;
    options.strictGrid = true;
    const CheckerboardDetection result = CheckerboardDetector{options}.Detect(bent);
    EXPECT_FALSE(result.found);
    EXPECT_TRUE(result.corners.empty());
  }
}

TEST(CheckerboardDetector, RejectSkewBetweenAdjacentOuterCorners)
{
  // Each end moves only five pixels on a 72 px square. The connecting
  // side changes by ten. There is no complete chord at the outer corner.
  CheckerboardDetectorOptions options = CreateDefaultOptions();
  const cv::Mat print = CreateCheckerboardImage(8, 6);
  cv::Mat map(print.size(), CV_32FC2);
  for (int y = 0; y < print.rows; ++y)
    for (int x = 0; x < print.cols; ++x)
    {
      const double weight = std::clamp((60.0 - std::abs(x - 144)) / 36.0, 0.0, 1.0);
      const double bend =
          std::clamp((y - 396.0) / 36.0, 0.0, 1.0) - 2 * std::clamp((y - 450.0) / 36.0, 0.0, 1.0);
      map.at<cv::Vec2f>(y, x) = {static_cast<float>(x + 5 * weight * bend), static_cast<float>(y)};
    }
  cv::Mat bent;
  cv::remap(print, bent, map, {}, cv::INTER_LINEAR);
  options.checkCells = false;
  ASSERT_TRUE(CheckerboardDetector{options}.Detect(bent).found);
  options.checkCells = true;
  options.strictGrid = true;
  EXPECT_FALSE(CheckerboardDetector{options}.Detect(bent).found);
}

TEST(CheckerboardDetector, RejectDarkExtensionAcrossEitherOuterEdge)
{
  CheckerboardDetectorOptions options = CreateDefaultOptions();
  options.checkCells = true;
  const CheckerboardDetector detector(options);
  const cv::Mat print = CreateCheckerboardImage(8, 6);
  for (const int x : {0, 8})
    for (const int y : {0, 6})
      for (const bool horizontal : {false, true})
      {
        cv::Mat covered = print.clone();
        const int u = (x + 1) * 72;
        const int v = (y + 1) * 72;
        const cv::Rect mask = horizontal ? cv::Rect{u + (x ? 48 : -30), v + 8, 54, 56}
                                         : cv::Rect{u + 8, v + (y ? 48 : -30), 56, 54};
        covered(mask).setTo(cv::Scalar{0});
        EXPECT_FALSE(detector.Detect(covered).found);
      }
  EXPECT_TRUE(detector.Detect(print).found);
}

TEST(CheckerboardDetector, AcceptProjectiveGridAtDifferentScales)
{
  CheckerboardDetectorOptions options = CreateDefaultOptions();
  options.checkCells = true;
  const cv::Mat print = CreateCheckerboardImage(8, 6);
  const cv::Matx33d transform{0.9, 0.05, 10, -0.02, 1.0, 32, 0.00025, 0.00012, 1.0};
  cv::Mat oblique;
  cv::warpPerspective(print, oblique, transform, print.size(), cv::INTER_LINEAR,
                      cv::BORDER_CONSTANT, cv::Scalar(255));
  for (double scale : {1.0, 0.65})
  {
    cv::Mat image;
    cv::resize(oblique, image, {}, scale, scale, cv::INTER_AREA);
    EXPECT_TRUE(CheckerboardDetector{options}.Detect(image).found);
  }
}
