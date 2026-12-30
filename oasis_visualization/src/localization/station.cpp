/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "station.hpp"

#include <algorithm>
#include <array>
#include <cmath>

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

namespace OASIS::LOCALIZATION
{
namespace
{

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

// A stationary mount observes the same 48 points. Compress only the
// pixel readings, keeping the common lens and survey uncertainty intact.
// The independent fourth exposure must pass the single-frame pixel gate.
bool Verified(const Print& board, const cv::Affine3d& optical, const TRAIN::Lens& lens)
{
  std::array<double, 48> errors;
  if (board.xyz.size() != errors.size() || board.uv.size() != errors.size())
    return false;
  for (size_t i = 0; i < errors.size(); ++i)
  {
    const auto p = optical * cv::Vec3d(board.xyz[i]);
    if (!(p[2] > 0))
      return false;
    errors[i] = cv::norm(lens.Project(p) - board.uv[i]);
    if (!(errors[i] <= 2.))
      return false;
  }
  std::sort(errors.begin(), errors.end());
  return (errors[23] + errors[24]) * .5 <= .8;
}

std::optional<cv::Affine3d> Refine(const std::vector<Print>& boards,
                                   const TRAIN::Lens& lens,
                                   const Estimate& seed)
{
  const auto& xyz = boards.front().xyz;
  std::vector<cv::Point2d> mean(xyz.size());
  for (const auto& b : boards)
  {
    if (xyz != b.xyz || xyz.size() != b.uv.size())
      return {};
    for (size_t i = 0; i < xyz.size(); ++i)
      mean[i] += b.uv[i] / double(boards.size());
  }
  const auto start = seed.pose.inv();
  auto r = start.rvec(), t = start.translation();
  cv::solvePnPRefineLM(xyz, mean, lens.k, lens.d, r, t);
  const cv::Affine3d optical(r, t);
  for (const auto& board : boards)
    if (!Verified(board, optical, lens))
      return {};
  return optical;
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

std::string_view StationCalibration::RailStatus() const
{
  if (m_visible.conflict)
    return "conflict";
  if (m_visible.Count() != 2)
    return "insufficient";
  // Evaluate signed vertical residuals at the measured endpoints. An
  // offset close to zero at the principal point can hide a rotation.
  for (const auto* line : {&*m_visible.near, &*m_visible.far})
    for (const auto& p : line->uv)
      if (!(std::abs(line->offset + line->slope * (p.x - m_lens.k(0, 2))) <= 2.))
        return "displaced";
  return "normal_only";
}

bool StationCalibration::Confirmed(int64_t ns, const StationFit& fit) const
{
  return m_refined && m_observed == ns && m_last == ns && !Changing() && fit.full &&
         Verified(fit.support, m_aligned->pose.inv(), m_lens);
}

void StationCalibration::Interrupt()
{
  // Retain a geometric seed but require a new independent validation.
  m_observed = 0;
  m_refined = 0;
  m_quality = -1;
  m_mount.Interrupt();
  m_candidate.reset();
  m_window.clear();
  m_streak = 0;
  m_lines = {};
  m_visible = {};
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
    Interrupt();
  }
  if (!fit)
  {
    m_mount.Interrupt();
    m_streak = 0;
    m_candidate.reset();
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
    ++m_revision;
    m_refined = 0;
    m_streak = 0;
    m_candidate.reset();
    m_anchor = held;
    m_aligned = held;
    m_lines = {};
    m_window.clear();
    m_quality = -1;
  }
  m_observed = ns;
  if (!fit->full || m_mount.Changing())
  {
    m_candidate.reset();
    m_window.clear();
  }
  else if (!m_refined)
  {
    if (m_candidate)
    {
      if (Verified(fit->support, *m_candidate, m_lens))
      {
        m_aligned = m_anchor;
        m_aligned->pose = m_candidate->inv();
        m_aligned->covariance += Displacement(*m_anchor, *m_aligned);
        m_refined = ns;
        m_lines = {};
        m_streak = 0;
      }
      m_candidate.reset();
    }
    else
    {
      m_window.push_back(fit->support);
      if (m_window.size() == window)
      {
        m_candidate = Refine(m_window, m_lens, *m_anchor);
        m_window.clear();
      }
    }
  }
  // Compare the railway independently on every exposure. An offset may
  // reflect track displacement or survey error. Never move W0 to fit it.
  const auto lines = m_rails.StationLines(bgr, m_aligned->pose.inv(), m_lens, {});
  m_streak =
      !lines.conflict && lines.Count() == m_lines.Count() && bool(lines.near) == bool(m_lines.near)
          ? std::min(m_streak + 1, int(window))
          : 1;
  if (m_streak == int(window) && !lines.conflict)
    m_quality = std::max(m_quality, lines.Count());
  m_lines = lines;
  m_visible = lines;
  Estimate result = *m_aligned;
  result.covariance += Displacement(result, fit->camera);
  m_lastMeasurement = result;
  return result;
}
} // namespace OASIS::LOCALIZATION
