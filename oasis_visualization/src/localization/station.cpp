/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "station.hpp"

#include <algorithm>
#include <cmath>

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

namespace OASIS::LOCALIZATION
{
namespace
{
using Lines = TRAIN::Rails::Lines;
// Three distinct exposures reject a one-frame appearance change at
// acquisition. Never divide the shared registration covariance by three.
constexpr size_t window = 3;
// Two nominal intervals at the slowest supported Station rate (15 Hz),
// with the same timing margin as a skipped optical sample
constexpr int64_t horizon = 135'000'000;

// Check the held solution against actual corners, including after adding
// constraints at a different depth. Use the Station inlier tolerance.
bool Compatible(const Print& board, const cv::Affine3d& optical, const TRAIN::Lens& lens)
{
  size_t inside = 0;
  for (size_t i = 0; i < board.xyz.size(); ++i)
  {
    const auto p = optical * cv::Vec3d(board.xyz[i]);
    if (p[2] > 0 && cv::norm(lens.Project(p) - board.uv[i]) <= 2.)
      ++inside;
  }
  return 2 * inside > board.xyz.size();
}

// Fit in distorted pixels. A straight head measures two normal distances
// (offset and roll), never point correspondences along the direction of
// travel. Do not count the many pixels used to identify one line as
// independent position observations.
std::optional<cv::Affine3d> Joint(const std::vector<Print>& boards,
                                  const Lines& lines,
                                  const TRAIN::Lens& lens,
                                  const Estimate& seed)
{
  std::vector<cv::Point3d> xyz;
  std::vector<cv::Point2d> uv;
  for (const auto& b : boards)
  {
    xyz.insert(xyz.end(), b.xyz.begin(), b.xyz.end());
    uv.insert(uv.end(), b.uv.begin(), b.uv.end());
  }
  const size_t corners = xyz.size();
  for (const auto* line : {&lines.near, &lines.far})
    if (*line)
    {
      xyz.insert(xyz.end(), (*line)->xyz.begin(), (*line)->xyz.end());
      uv.insert(uv.end(), (*line)->uv.begin(), (*line)->uv.end());
    }

  auto optical = seed.pose.inv();
  auto r = optical.rvec(), t = optical.translation();
  // Give each long supported ridge the influence of one eight-corner
  // row, split across its two span ends. Scale rail residuals by
  // the 2 px corner gate versus the 2.5 px ridge half-width. These are
  // robust fitting weights, not calibrated standard deviations.
  const double weight = std::sqrt(4. * boards.size()) * 2. / 2.5;
  // Small correction from an existing rigid solution, bounded iteration
  // count for the camera worker, stopping below a micrometre / microradian
  for (int pass = 0; pass < 5; ++pass)
  {
    std::vector<cv::Point2d> pixels;
    cv::Mat jac;
    cv::projectPoints(xyz, r, t, lens.k, lens.d, pixels, jac);
    cv::Mat a = jac.colRange(0, 6);
    cv::Mat b(a.rows, 1, CV_64F);
    for (size_t i = 0; i < xyz.size(); ++i)
    {
      const auto d = uv[i] - pixels[i];
      const int row = 2 * static_cast<int>(i);
      if (i < corners)
      {
        b.at<double>(row) = d.x;
        b.at<double>(row + 1) = d.y;
        continue;
      }
      // Both span ends have the same observed line normal.
      const auto tangent = uv[i + 1 - (i - corners) % 2] - uv[i - (i - corners) % 2];
      const auto n = cv::Point2d(-tangent.y, tangent.x) * (weight / cv::norm(tangent));
      a.row(row + 1) = n.x * a.row(row) + n.y * a.row(row + 1);
      a.row(row).setTo(0);
      b.at<double>(row) = 0;
      b.at<double>(row + 1) = n.dot(d);
    }
    Vector step;
    if (!cv::solve(a, b, step, cv::DECOMP_SVD) || !cv::checkRange(step))
      return {};
    r += cv::Vec3d(step[0], step[1], step[2]);
    t += cv::Vec3d(step[3], step[4], step[5]);
    if (cv::norm(step) < 1e-6)
      break;
  }
  optical = cv::Affine3d(r, t);
  if (!cv::checkRange(optical.matrix))
    return {};
  for (const auto& board : boards)
    if (!Compatible(board, optical, lens))
      return {};
  return optical.inv();
}
} // namespace

bool VerifyStationProjection(const TRAIN::Scene& scene,
                             const cv::Mat& bgr,
                             const cv::Affine3d& boardInT0,
                             const cv::Affine3d& optical)
{
  if (bgr.type() != CV_8UC3 || bgr.size() != cv::Size(640, 480))
    return false;
  cv::Mat gray;
  cv::cvtColor(bgr, gray, cv::COLOR_BGR2GRAY);
  // Run the same independent partial print search as the world camera.
  // Use only its current inlier pixels to verify the recent projection.
  const auto board = scene.StationBoard(boardInT0);
  const auto fit = Station(gray, scene.stationK, scene.stationD, {board}, optical * board, true);
  const TRAIN::Lens lens{scene.stationK, cv::Vec<double, 5>(scene.stationD.ptr<double>())};
  return fit && Compatible(fit->support, optical, lens);
}

StationCalibration::StationCalibration(const TRAIN::Scene& scene)
  : m_rails(scene), m_lens{scene.stationK, cv::Vec<double, 5>(scene.stationD.ptr<double>())}
{
}

std::optional<Estimate> StationCalibration::Update(int64_t ns,
                                                   const cv::Mat& bgr,
                                                   const std::optional<StationFit>& fit)
{
  if (ns <= m_last || bgr.type() != CV_8UC3 || bgr.size() != cv::Size(640, 480))
    return {};
  m_last = ns;
  m_visible = {};
  if (m_observed && ns - m_observed > horizon)
  {
    // Expire predictions and unfinished fits. A camera stream gap says
    // nothing about the mounting angle. Keep the calibration as a
    // candidate for the next independent corner and movement checks.
    m_observed = 0;
    m_mount.Interrupt();
    m_window.clear();
    m_lines = {};
  }
  if (!fit)
  {
    m_window.clear();
    if (!m_observed)
      return {};
    // A missing print cannot renew the last independent solution. Only
    // bridge compatible visible rails. A blank view retains the seed
    // internally but cannot verify even the rail-normal displacement.
    const auto lines = m_rails.StationLines(bgr, m_aligned->pose.inv(), m_lens, {});
    m_visible = lines;
    if (!lines.Count())
      return {};
    for (const auto* line : {&lines.near, &lines.far})
      if (*line && std::abs((*line)->offset) + std::abs((*line)->slope) * bgr.cols / 2 > 2.5)
        return {};
    Estimate prediction = m_lastMeasurement;
    // Add the angular equivalent of a rail tolerance at one frame,
    // growing with age. Occlusion cannot reduce the last uncertainty.
    const double angle = (1. + double(ns - m_observed) / horizon) * 2.5 / m_lens.k(1, 1);
    for (int j = 3; j < 6; ++j)
      prediction.covariance(j, j) += angle * angle;
    return prediction;
  }

  const auto held = m_mount.Update(*fit, m_lens.k, cv::Mat(m_lens.d));
  if (!m_anchor || held.pose.matrix != m_anchor->pose.matrix ||
      !Compatible(fit->support, m_aligned->pose.inv(), m_lens))
  {
    m_refined = 0;
    m_anchor = held;
    m_aligned = held;
    m_lines = {};
    m_window.clear();
    m_quality = -1;
  }
  m_observed = ns;
  // Reproject after an upgrade. The first board may put a rail near
  // the edge of the search even when it is clearly visible.
  const auto lines = m_rails.StationLines(bgr, m_aligned->pose.inv(), m_lens, m_lines);
  auto same = [](const auto& a, const auto& b)
  { return (!a && !b) || (a && b && a->slope == b->slope && a->offset == b->offset); };
  if (!same(lines.near, m_lines.near) || !same(lines.far, m_lines.far))
    m_window.clear();
  m_lines = lines;
  m_visible = lines;
  // Settle once, then only upgrade support within this fixed interval.
  // Occlusion alone cannot undo an alignment verified by the board.
  if (lines.Count() > m_quality)
  {
    m_window.push_back(fit->support);
    if (m_window.size() == window)
    {
      if (auto refined = Joint(m_window, lines, m_lens, *m_anchor))
      {
        m_aligned = *m_anchor;
        m_aligned->pose = *refined;
        m_aligned->covariance += Displacement(*m_anchor, *m_aligned);
        m_quality = lines.Count();
        m_refined = ns;
        // Offsets belong to the old optical projection.
        m_lines = {};
      }
      m_window.clear();
    }
  }
  Estimate result = *m_aligned;
  result.covariance += Displacement(result, fit->camera);
  m_lastMeasurement = result;
  return result;
}
} // namespace OASIS::LOCALIZATION
