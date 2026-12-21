/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "overlay.hpp"

#include "apriltag/tag_overlay.hpp"
#include "boxcar_rim.hpp"
#include "raster.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

#include <opencv2/imgproc.hpp>
#include <rclcpp/time.hpp>

namespace OASIS::TRAIN
{
namespace
{
double Distance(const Quad& a, const Quad& b)
{
  double distance = 0;
  for (size_t j = 0; j < 4; ++j)
    distance = std::max(distance, cv::norm(a[j] - b[j]));
  return distance;
}

// A detected print can precede the first multi-tag camera fix. Recover
// its optical depth from the 151.26 mm square without updating WORLD.
cv::Vec4d MeasuredDepth(const Quad& corners, const cv::Matx33d& k)
{
  const std::array<cv::Point2f, 4> square{{{0, 0}, {1, 0}, {1, 1}, {0, 1}}};
  std::array<cv::Point2f, 4> uv;
  std::copy(corners.begin(), corners.end(), uv.begin());
  const cv::Matx33d h =
      k.inv() * cv::Matx33d(cv::getPerspectiveTransform(square.data(), uv.data()));
  const double scale = .15126 * 2 / (cv::norm(h.col(0)) + cv::norm(h.col(1)));
  cv::Vec4d z;
  for (int j = 0; j < 4; ++j)
    z[j] = scale * (h(2, 0) * square[j].x + h(2, 1) * square[j].y + h(2, 2));
  return z;
}
} // namespace

Overlay::Overlay(View view) : m_scene(SurveyPath()), m_rails(m_scene), m_view(view)
{
  if (view != View::Station)
    m_desk.emplace(DeskPath());
}

void Overlay::Draw(cv::Mat& image,
                   const Query::Response* reply,
                   const apriltag_msgs::msg::AprilTagDetectionArray* tags,
                   double time,
                   const std::vector<cv::Point2f>& board,
                   const cv::Mat& sourceDepth,
                   std::span<const cv::Affine3d> desks,
                   const cv::Mat& color,
                   std::optional<double> orbitSeconds,
                   std::span<const POSE::Person> people,
                   const Display& display)
{
  if (m_view == View::Station)
  {
    if (image.cols != 640 || image.rows != 480)
      return;
    const Lens lens{m_scene.stationK, cv::Vec<double, 5>(m_scene.stationD.ptr<double>())};
    const auto camera = m_scene.station.inv();
    DrawStationBoard(image, m_scene.stationFromBoard, lens, board);
    m_rails.Draw(image, camera * m_scene.world, lens);
    if (reply && reply->boxcar_valid)
      Mesh(image, camera * Transform(reply->boxcar), lens);
    return;
  }
  const bool hallway = m_view == View::Hallway;
  if (image.cols != 1920 || image.rows != 1080)
    return;
  if (time < m_time || time - m_time > 3)
  {
    m_landmarks = {};
    m_falcon.reset();
    m_verifiedAt.reset();
  }
  m_time = time;
  const bool turn =
      hallway && orbitSeconds && *orbitSeconds >= 0 && *orbitSeconds < HallwayOrbit::DURATION;
  if (!turn || *orbitSeconds == 0.)
    m_orbit.reset();
  const auto& k = hallway ? m_scene.hallwayK : m_scene.falconK;
  Corners measured;
  if (tags)
  {
    for (const auto& d : tags->detections)
    {
      if ((d.family != "tag36h11" && d.family != "36h11") || d.hamming < 0 || d.hamming > 2 ||
          static_cast<size_t>(d.id) >= measured.size())
        continue;
      Quad quad;
      for (int j = 0; j < 4; ++j)
        quad[j] = {d.corners[j].x - .5, d.corners[j].y - .5};
      measured[d.id] = quad;
    }
  }

  bool aligned = reply && (hallway ? reply->hallway_valid : reply->falcon_valid);
  cv::Affine3d camera;
  if (aligned)
    camera = Transform(hallway ? reply->hallway : reply->falcon).inv();
  if (!hallway && aligned)
  {
    // A new registration needs its own evidence
    if (!m_falcon || m_falcon->matrix != camera.matrix)
      m_verifiedAt.reset();
    m_falcon = camera;
  }
  if (!hallway && reply && tags)
  {
    using Ns = std::chrono::nanoseconds;
    const Ns exposure{rclcpp::Time(reply->header.stamp).nanoseconds()};
    const Ns detected{rclcpp::Time(tags->header.stamp).nanoseconds()};
    if (m_falcon && detected <= exposure && exposure - detected <= FALCON_TAG_AGE)
    {
      const auto [support, outlier] = CheckFalcon(m_scene, measured, *m_falcon);
      if (support == ProjectionSupport::Conflict)
        m_verifiedAt.reset();
      else if (support == ProjectionSupport::Verified)
      {
        m_verifiedAt = detected;
        for (size_t i = 0; i < measured.size(); ++i)
          if (measured[i] && i != outlier)
            m_landmarks[i].visible = true;
      }
      // A missing print cannot renew the last pair's exposure deadline
      if (m_verifiedAt && exposure - *m_verifiedAt <= FALCON_TAG_AGE)
      {
        aligned = true;
        camera = *m_falcon;
      }
    }
    // A delayed observation can verify a transform, never supply pixels
    if (detected != exposure)
      measured = {};
  }
  const auto& corners = hallway ? m_scene.hallwayTags : m_scene.tags;

  // Only the camera path persists. Compose the normal live HUD with
  // this exposure's returns, scene, labels and pose strokes every time.
  if (turn && !m_orbit && aligned && desks.size() == 3)
    m_orbit.emplace(camera * m_scene.world, desks.first<3>(), Lens{k});
  cv::Mat depthMm = sourceDepth;
  std::optional<HudDepth> paint;
  if (m_orbit)
  {
    // If an exposure misses its registration, keep the path and use
    // the launch transform for the new image. Never reuse old pixels.
    if (!aligned)
    {
      camera = m_orbit->Home() * m_scene.world.inv();
      aligned = true;
    }
    if (desks.size() != 3)
      desks = m_orbit->Desks();
    if (depthMm.type() != CV_16U || depthMm.size() != image.size())
      depthMm = DepthFromViridis(image);
    if (*orbitSeconds > 0)
      paint.emplace(image.size());
  }
  auto* capture = paint ? &*paint : nullptr;

  if (aligned)
  {
    // Falcon keeps 67% of the live color. Composite once, below the rails.
    if (m_desk && !desks.empty())
    {
      const auto fromJ1 = camera * m_scene.world;
      cv::Mat objects, objectMm;
      if (hallway && color.type() == CV_8UC3 && color.size() == image.size())
        objects =
            TabletopMask(image, depthMm, fromJ1, Lens{k}, desks, capture ? &objectMm : nullptr);
      m_desk->Draw(image, fromJ1, Lens{k}, desks, hallway ? depthMm : cv::Mat{}, hallway ? 1. : .33,
                   capture);
      if (!objects.empty())
      {
        color.copyTo(image, objects);
        if (capture)
          objectMm.copyTo(capture->mm, objects);
      }
    }
    DrawProjectedBoard(image, camera * (hallway ? m_scene.hallwayBoard : m_scene.board), Lens{k},
                       m_scene, hallway ? BoardStyle::Hallway : BoardStyle::Train, board, depthMm,
                       capture);
    m_rails.Draw(image, camera * m_scene.world, Lens{k}, depthMm, capture);
  }

  for (size_t i = 0; i < measured.size(); ++i)
  {
    auto& landmark = m_landmarks[i];
    if (!landmark.visible && !measured[i])
      continue;
    // Reproject a missing print with the optical pose at this exposure
    Quad projected{};
    cv::Vec4d zMeters;
    bool projectable = aligned;
    if (projectable)
    {
      for (int j = 0; j < 4; ++j)
      {
        const auto xyz = camera * cv::Vec3d(corners.ptr<double>(4 * i + j));
        if (xyz[2] < .05)
        {
          projectable = false;
          break;
        }
        zMeters[j] = xyz[2];
        projected[j] = Lens{k}.Project(xyz);
      }
    }
    if (measured[i])
    {
      const auto& z = *measured[i];
      // Reset the pixel filter on large real motion, otherwise apply a
      // scalar Kalman update to the per-corner survey residuals.
      const bool reset = !landmark.visible || Distance(z, landmark.last) > 3;
      const double prior = landmark.variance + (hallway ? .002 : .08);
      const double gain = reset ? 1. : prior / (prior + .36);
      landmark.variance = reset ? .36 : (1 - gain) * prior;
      for (int j = 0; j < 4; ++j)
      {
        landmark.last[j] += gain * (z[j] - landmark.last[j]);
        if (projectable)
          landmark.bias[j] += gain * (z[j] - projected[j] - landmark.bias[j]);
      }
      landmark.visible = true;
    }
    // Use the exposure's actual ink boundary for Falcon. Filtered corners
    // can cross the printed border even during a small camera movement.
    Quad draw = !hallway && measured[i] ? *measured[i] : landmark.last;
    if (!measured[i])
    {
      if (!projectable)
        continue;
      for (int j = 0; j < 4; ++j)
        draw[j] = projected[j] + landmark.bias[j];
    }
    const int id = static_cast<int>(i);
    cv::Mat background, hidden, printMm;
    cv::Rect bounds;
    if (hallway && depthMm.type() == CV_16U && depthMm.size() == image.size())
    {
      bounds = APRILTAG::CellBounds(image.size(), id, draw);
      if (bounds.empty())
        continue;
      hidden =
          PrintForeground(depthMm, bounds, draw, projectable ? zMeters : MeasuredDepth(draw, k),
                          capture ? &printMm : nullptr);
      background = image(bounds).clone();
    }
    APRILTAG::DrawCells(image, id, draw, !hallway && !measured[i]);
    if (!hidden.empty())
      background.copyTo(image(bounds), hidden);
    if (capture && !printMm.empty())
      capture->Record(bounds, background, image(bounds), printMm, true);
  }
  if (aligned && reply && reply->boxcar_valid)
  {
    cv::Matx33d adjusted = k;
    if (!hallway && (reply->track.cameras & Estimate::FALCON))
    {
      // A per-frame registration residual is not part of the world pose.
      // Fade it out over a short visual outage as the camera may move.
      const double age = time - rclcpp::Time(reply->boxcar_observation.stamp).seconds();
      const double gain = std::clamp(1. - std::max(0., age - .15) / .30, 0., 1.);
      adjusted(0, 2) += gain * reply->track.offset_u_px;
      adjusted(1, 2) += gain * reply->track.offset_v_px;
    }
    Mesh(image, camera * Transform(reply->boxcar), Lens{adjusted}, hallway ? depthMm : cv::Mat{},
         capture);
  }
  if (capture)
    m_orbit->Render(image, depthMm, *capture, camera * m_scene.world, *orbitSeconds,
                    m_scene.world.inv() * m_scene.hallwayBoard, people, display);
  else
  {
    if (hallway && aligned)
      DrawDisplay(image, display, k, camera * m_scene.world, depthMm);
    for (const auto& person : people)
      POSE::DrawPose(image, person);
  }
}

void Overlay::Mesh(cv::Mat& image,
                   const cv::Affine3d& optical,
                   const Lens& lens,
                   const cv::Mat& depthMm,
                   HudDepth* capture)
{
  const auto origin = optical.translation();
  if (origin[2] < .15)
    return;
  std::vector<cv::Vec3d> xyz;
  std::vector<cv::Point2f> uv;
  xyz.reserve(m_scene.vertices.rows);
  uv.reserve(m_scene.vertices.rows);
  for (int i = 0; i < m_scene.vertices.rows; ++i)
  {
    const auto p = optical * cv::Vec3d(m_scene.vertices.ptr<double>(i));
    if (p[2] < .05 || std::abs(p[0]) > 3 * p[2] || std::abs(p[1]) > 3 * p[2])
      return;
    xyz.push_back(p);
    uv.emplace_back(lens.Project(p));
  }
  const auto bounds = RimBounds(cv::boundingRect(uv), image.size());
  if (bounds.empty())
    return;
  cv::Mat roi = image(bounds);
  cv::Mat samples;
  cv::resize(roi, samples, {}, 2, 2, cv::INTER_NEAREST);
  cv::Mat depth = cv::Mat::zeros(samples.size(), CV_32F);
  std::vector<cv::Vec3f> projected;
  projected.reserve(uv.size());
  for (size_t i = 0; i < uv.size(); ++i)
  {
    // Sample centres straddle each integer camera pixel by a quarter pixel
    projected.emplace_back(2 * (uv[i].x - bounds.x) + .5f, 2 * (uv[i].y - bounds.y) + .5f,
                           static_cast<float>(1. / xyz[i][2]));
  }
  const cv::Vec3d light(-.27, -.15, -.20);
  int start = 0;
  for (int i = 0; i < m_scene.faces.rows; ++i)
  {
    const auto* f = m_scene.faces.ptr<int>(i);
    const auto& a = xyz[start];
    const auto n = cv::normalize((xyz[start + 1] - a).cross(xyz[start + 2] - a));
    if (n.dot(a) < 0)
    {
      const double shade = std::clamp(.91 + .8 * n.dot(light), .68, 1.22);
      const cv::Vec3b color = cv::Vec3d(f[1], f[2], f[3]) * shade;
      RasterFace(depth, projected.data() + start, f[0], &samples, color);
    }
    start += f[0];
  }
  cv::Mat layer, coverage;
  cv::resize(samples, layer, roi.size(), 0, 0, cv::INTER_AREA);
  const bool registered =
      !depthMm.empty() && depthMm.type() == CV_16U && depthMm.size() == image.size();
  if (registered)
  {
    // Take the nearest of each pixel's four inverse-Z samples. Averaging
    // uncovered samples into a boundary pixel would push it into the wall.
    static const cv::Mat cell = cv::Mat::ones(2, 2, CV_8U);
    cv::dilate(depth, depth, cell, {0, 0});
    cv::resize(depth, coverage, roi.size(), 0, 0, cv::INTER_NEAREST);
  }
  else
    cv::resize(depth, coverage, roi.size(), 0, 0, cv::INTER_AREA);

  cv::Mat rim;
  if (registered)
  {
    if (!capture)
    {
      // Form the live rim before clipping to avoid outlining foreground.
      // Extend the nearest depth into it without changing the body.
      cv::Mat expanded;
      cv::dilate(coverage, expanded, RimBrush());
      rim = (expanded > 0) & (coverage == 0);
      expanded.copyTo(coverage, rim);
    }
    cv::Mat modelMm;
    cv::divide(1000., coverage, modelMm, CV_16U);
    const cv::Mat hidden = ForegroundMask(modelMm, depthMm(bounds));
    roi.copyTo(layer, hidden);
    if (capture)
    {
      const cv::Mat visible = (coverage > 0) & ~hidden;
      modelMm.copyTo(capture->mm(bounds), visible);
      // Only the body has a place in the 3D scene. Outline the pixels
      // that win the orbit depth test in the destination image.
      capture->surface(bounds).setTo(HudDepth::Boxcar, visible);
    }
    else
      rim.setTo(0, hidden);
  }
  else
  {
    const cv::Mat silhouette = coverage > 0;
    cv::dilate(silhouette, rim, RimBrush());
    cv::subtract(rim, silhouette, rim);
  }
  cv::addWeighted(layer, .92, roi, .08, 0, roi);
  if (!rim.empty())
    roi.setTo(RIM_COLOR, rim);
}
} // namespace OASIS::TRAIN
