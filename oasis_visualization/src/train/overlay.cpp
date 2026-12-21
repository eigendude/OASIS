/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "overlay.hpp"

#include "apriltag/tag_overlay.hpp"

#include <algorithm>
#include <cmath>
#include <utility>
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

// Scan a convex face at twice the display resolution. Interpolating reciprocal
// depth across the projected edges keeps a shallow fixture in front of its
// wall even when the centre of the wall is closer than the fixture.
void RasterFace(cv::Mat& layer, cv::Mat& depth, const cv::Vec3f* points, int count, cv::Vec3b color)
{
  float low = points[0][1], high = low;
  for (int i = 1; i < count; ++i)
  {
    low = std::min(low, points[i][1]);
    high = std::max(high, points[i][1]);
  }
  const int bottom = std::min(layer.rows, cvCeil(high));
  for (int y = std::max(0, cvCeil(low)); y < bottom; ++y)
  {
    cv::Vec3f left{}, right{};
    bool first = true;
    for (int i = 0, j = count - 1; i < count; j = i++)
    {
      const auto& a = points[j];
      const auto& b = points[i];
      // Half-open intervals count a shared vertex exactly once
      if ((a[1] > y) == (b[1] > y))
        continue;
      const auto hit = a + (b - a) * ((y - a[1]) / (b[1] - a[1]));
      if (first || hit[0] < left[0])
        left = hit;
      if (first || hit[0] > right[0])
        right = hit;
      first = false;
    }
    const int x0 = std::max(0, cvCeil(left[0]));
    const int x1 = std::min(layer.cols, cvCeil(right[0]));
    if (x0 >= x1)
      continue;
    const float slope = (right[2] - left[2]) / (right[0] - left[0]);
    auto* row = layer.ptr<cv::Vec3b>(y);
    auto* nearest = depth.ptr<float>(y);
    for (int x = x0; x < x1; ++x)
    {
      const float inverse = left[2] + slope * (x - left[0]);
      if (inverse > nearest[x])
      {
        nearest[x] = inverse;
        row[x] = color;
      }
    }
  }
}
} // namespace

cv::Mat DepthFromViridis(const cv::Mat& bgr)
{
  // Kinect maps 0..4500 mm to reversed Viridis bins, with bin zero black.
  // Index by green to limit the exact BGR comparison to at most four bins.
  static const auto byGreen = []
  {
    std::array<std::vector<std::pair<cv::Vec3b, uint16_t>>, 256> table;
    cv::Mat ramp(1, 256, CV_8U), colors;
    for (int i = 0; i < 256; ++i)
      ramp.at<uint8_t>(0, i) = i;
    cv::applyColorMap(ramp, colors, cv::COLORMAP_VIRIDIS);
    // Exclude missing and saturated depths. For repeated colors use the
    // far edge of the farthest matching bin to avoid false occlusion.
    for (int i = 254; i > 0; --i)
    {
      const auto color = colors.at<cv::Vec3b>(0, 255 - i);
      table[color[1]].emplace_back(color, cvCeil((i + .5) * 4500. / 255.));
    }
    return table;
  }();

  cv::Mat depth = cv::Mat::zeros(bgr.size(), CV_16U);
  for (int y = 0; y < bgr.rows; ++y)
  {
    const auto* row = bgr.ptr<cv::Vec3b>(y);
    auto* mm = depth.ptr<uint16_t>(y);
    for (int x = 0; x < bgr.cols; ++x)
    {
      for (const auto& [color, z] : byGreen[row[x][1]])
      {
        if (row[x] == color)
        {
          mm[x] = z;
          break;
        }
      }
    }
  }
  return depth;
}

void Overlay::Draw(cv::Mat& image,
                   const Query::Response* reply,
                   const apriltag_msgs::msg::AprilTagDetectionArray* tags,
                   double time,
                   const std::vector<cv::Point2f>& board,
                   const cv::Mat& depthMm)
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
  const cv::Matx33d& k = hallway ? m_scene.hallwayK : m_scene.falconK;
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

  if (aligned)
  {
    DrawProjectedBoard(image, camera * (hallway ? m_scene.hallwayBoard : m_scene.board), Lens{k},
                       m_scene, hallway ? BoardStyle::Hallway : BoardStyle::Train, board, depthMm);
    m_rails.Draw(image, camera * m_scene.world, Lens{k}, depthMm);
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
    cv::Mat background, hidden;
    cv::Rect bounds;
    if (hallway && depthMm.type() == CV_16U && depthMm.size() == image.size())
    {
      bounds = APRILTAG::CellBounds(image.size(), id, draw);
      if (bounds.empty())
        continue;
      hidden =
          PrintForeground(depthMm, bounds, draw, projectable ? zMeters : MeasuredDepth(draw, k));
      background = image(bounds).clone();
    }
    APRILTAG::DrawCells(image, id, draw, !hallway && !measured[i]);
    if (!hidden.empty())
      background.copyTo(image(bounds), hidden);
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
    Mesh(image, camera * Transform(reply->boxcar), Lens{adjusted}, hallway ? depthMm : cv::Mat{});
  }
}

void Overlay::Mesh(cv::Mat& image,
                   const cv::Affine3d& optical,
                   const Lens& lens,
                   const cv::Mat& depthMm)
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
  // Pad the tile so the entire four-pixel rim fits at 1080p
  constexpr int radius = 4;
  auto bounds = cv::boundingRect(uv);
  bounds.x -= radius;
  bounds.y -= radius;
  bounds.width += 2 * radius;
  bounds.height += 2 * radius;
  bounds &= cv::Rect(0, 0, image.cols, image.rows);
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
      RasterFace(samples, depth, projected.data() + start, f[0], color);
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

  // Form the rim before clipping so foreground objects do not get outlined
  static const cv::Mat brush =
      cv::getStructuringElement(cv::MORPH_ELLIPSE, {2 * radius + 1, 2 * radius + 1});
  cv::Mat rim;
  if (registered)
  {
    // Extend the nearest surface into the four-pixel rim only. Keep the
    // mesh's own depth for the body, including the gaps between wheels.
    cv::Mat expanded;
    cv::dilate(coverage, expanded, brush);
    rim = (expanded > 0) & (coverage == 0);
    expanded.copyTo(coverage, rim);
    cv::Mat modelMm;
    cv::divide(1000., coverage, modelMm, CV_16U);
    const cv::Mat hidden = ForegroundMask(modelMm, depthMm(bounds));
    roi.copyTo(layer, hidden);
    rim.setTo(0, hidden);
  }
  else
  {
    const cv::Mat silhouette = coverage > 0;
    cv::dilate(silhouette, rim, brush);
    cv::subtract(rim, silhouette, rim);
  }
  cv::addWeighted(layer, .92, roi, .08, 0, roi);
  roi.setTo(cv::Scalar(208, 224, 64), rim);
}
} // namespace OASIS::TRAIN
