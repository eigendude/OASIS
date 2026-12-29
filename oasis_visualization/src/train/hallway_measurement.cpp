/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "hallway_measurement.hpp"

namespace OASIS::TRAIN
{
void HallwayBackground::Observe(const HallwayFix& fix)
{
  if (fix.state == int(LOCALIZATION::Registration::Moving) ||
      (m_last && (fix.callback <= m_callback || fix.ns <= m_last || fix.previous == 0)))
    Invalidate();
  if (!m_first)
    m_first = fix.ns;
  m_last = fix.ns;
  m_callback = fix.callback;
}

void HallwayBackground::Invalidate()
{
  m_invalid = true;
}

bool HallwayBackground::Admit(int64_t pose)
{
  if (m_invalid || m_first <= 0 || pose < m_first || pose > m_last)
    return false;
  if (!m_bound)
    m_bound = pose;
  return true;
}

HallwayJoin JoinHallway(int64_t ns, bool depth, const HallwayFix& prior, const HallwayFix* next)
{
  using J = HallwayJoin;
  // Match OpticalInput's one lost 15 Hz frame and CameraMount's fixed lease
  if (prior.ns <= 0 || prior.ns > ns || (!depth && prior.ns != ns))
    return J::Wait;
  if (prior.support <= 0 || prior.support > prior.ns || ns - prior.support > 250000000 ||
      ns - prior.ns > 135000000)
    return J::Reject;
  if (prior.predicted)
    return !depth && (prior.outcome == "empty" || prior.outcome == "no_geometry") ? J::Preview
                                                                                  : J::Reject;
  if (prior.outcome != "published" || prior.state < 1 || prior.state > 4)
    return J::Reject;
  if (!depth || prior.ns == ns)
    return J::Final;
  if (prior.state == int(LOCALIZATION::Registration::Moving))
    return J::Reject;
  if (!next)
    return J::Preview;
  if (next->ns <= ns || next->previous != prior.ns || next->callback != prior.callback + 1)
    return J::Reject;
  // A displacement somewhere within the interval invalidates the held pose
  if (next->state == int(LOCALIZATION::Registration::Moving) ||
      (next->outcome != "published" && !next->predicted))
    return J::Reject;
  return J::Final;
}

HallwayDetector::HallwayDetector(const Scene& scene, std::unique_ptr<MetricSurvey> survey)
  : m_vision(scene, {}), m_survey(std::move(survey))
{
}

HallwaySample HallwayDetector::Measure(
    int64_t ns, const Lens& lens, const cv::Mat& pixels, bool depth, bool epochValid)
{
  if (ns <= 0 || lens.fisheye || !cv::checkRange(lens.k) || !cv::checkRange(lens.d) ||
      lens.k(0, 0) < 100 || lens.k(1, 1) < 100 || !cv::checkRange(lens.optical.matrix) ||
      !ValidCovariance(lens.covariance) ||
      (depth ? pixels.size() != cv::Size(960, 540) || pixels.type() != CV_16UC1 ||
                   cv::norm(lens.d) != 0
             : pixels.size() != cv::Size(1920, 1080) || pixels.type() != CV_8UC3))
    throw std::invalid_argument("Invalid Hallway raster or lens");
  HallwaySample result;
  auto& event = result.event;
  event.ns = ns;
  event.source = depth ? 8 : 2;
  // The corridor uses the current camera, independently of the frozen field.
  // Volume peaks remain alternatives and cannot become changed-shell fixes.
  m_vision.Measure(event, lens, pixels);
  if (!depth)
  {
    for (int i = 0; i < event.count; ++i)
      result.stripes[i] = m_vision.Stripe(event.peaks[i].s, lens, pixels);
    result.reason = event.count ? "stripe" : "no-supported-stripe";
  }
  else
  {
    result.volume = event.peaks;
    result.count = event.count;
    event.count = 0;
    event.peaks = {};
    if (!epochValid)
      result.reason = "background-epoch-ended";
    else if (!m_survey || !m_survey->Compatible(lens))
      result.reason = m_survey ? "incompatible-background" : "missing-background";
    else
    {
      result.changed = true;
      result.hybrid = m_survey->Measure(pixels).hybrid;
      for (const auto& p : {result.hybrid.first.peak, result.hybrid.rival.peak})
        if (p.score > 0)
          event.peaks[event.count++] = p;
      result.reason = event.count ? "hybrid" : "insufficient-change";
    }
  }
  return result;
}
} // namespace OASIS::TRAIN
