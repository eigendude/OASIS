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
} // namespace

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
    m_landmarks = {};
  m_time = time;
  const cv::Matx33d& k = hallway ? m_scene.hallwayK : m_scene.falconK;
  const bool aligned = reply && (hallway ? reply->hallway_valid : reply->falcon_valid);
  cv::Affine3d camera;
  if (aligned)
    camera = Transform(hallway ? reply->hallway : reply->falcon).inv();
  const auto& corners = hallway ? m_scene.hallwayTags : m_scene.tags;

  if (aligned)
  {
    DrawProjectedBoard(image, camera * (hallway ? m_scene.hallwayBoard : m_scene.board), Lens{k},
                       m_scene, hallway ? BoardStyle::Hallway : BoardStyle::Train, board);
    m_rails.Draw(image, camera * m_scene.world, Lens{k}, depthMm);
  }

  Corners measured;
  if (tags)
  {
    for (const auto& d : tags->detections)
    {
      if ((d.family != "tag36h11" && d.family != "36h11") || d.hamming > 2 ||
          static_cast<size_t>(d.id) >= measured.size())
        continue;
      Quad quad;
      for (int j = 0; j < 4; ++j)
        quad[j] = {d.corners[j].x - .5, d.corners[j].y - .5};
      measured[d.id] = quad;
    }
  }
  for (size_t i = 0; i < measured.size(); ++i)
  {
    auto& landmark = m_landmarks[i];
    if (!landmark.visible && !measured[i])
      continue;
    // Reproject a missing print with the optical pose at this exposure
    Quad projected{};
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
    Quad draw = landmark.last;
    if (!measured[i])
    {
      if (!projectable)
        continue;
      for (int j = 0; j < 4; ++j)
        draw[j] = projected[j] + landmark.bias[j];
    }
    APRILTAG::DrawCells(image, static_cast<int>(i), draw);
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
    Mesh(image, camera * Transform(reply->boxcar), Lens{adjusted});
  }
}

void Overlay::Mesh(cv::Mat& image, const cv::Affine3d& optical, const Lens& lens)
{
  const auto origin = optical.translation();
  if (origin[2] < .15)
    return;
  std::vector<cv::Vec3d> xyz;
  std::vector<cv::Point> uv;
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
  for (auto& p : uv)
    p -= bounds.tl();
  struct Face
  {
    int start, count;
    double depth;
    cv::Scalar color;
  };
  std::vector<Face> faces;
  const cv::Vec3d light(-.27, -.15, -.20);
  int start = 0;
  for (int i = 0; i < m_scene.faces.rows; ++i)
  {
    const auto* f = m_scene.faces.ptr<int>(i);
    const auto& a = xyz[start];
    const auto n = cv::normalize((xyz[start + 1] - a).cross(xyz[start + 2] - a));
    if (n.dot(a) < 0)
    {
      double z = 0;
      for (int j = 0; j < f[0]; ++j)
        z += xyz[start + j][2];
      // Lift the ambient floor while retaining side and roof shading
      const double shade = std::clamp(1.02 + .65 * n.dot(light), .85, 1.26);
      faces.push_back(
          {start, f[0], z / f[0], cv::Scalar(f[1] * shade, f[2] * shade, f[3] * shade)});
    }
    start += f[0];
  }
  std::sort(faces.begin(), faces.end(),
            [](const auto& a, const auto& b) { return a.depth > b.depth; });
  cv::Mat roi = image(bounds);
  cv::Mat layer = roi.clone();
  cv::Mat silhouette = cv::Mat::zeros(bounds.size(), CV_8U);
  for (const auto& f : faces)
  {
    const auto* points = uv.data() + f.start;
    cv::fillConvexPoly(layer, points, f.count, f.color, cv::LINE_AA);
    cv::fillConvexPoly(silhouette, points, f.count, 255);
  }
  // Dilate the exact mesh coverage, including recesses between wheels.
  // Composite the brighter body over the video with a fully opaque rim.
  static const cv::Mat brush =
      cv::getStructuringElement(cv::MORPH_ELLIPSE, {2 * radius + 1, 2 * radius + 1});
  cv::Mat rim;
  cv::dilate(silhouette, rim, brush);
  cv::subtract(rim, silhouette, rim);
  cv::addWeighted(layer, .92, roi, .08, 0, roi);
  roi.setTo(cv::Scalar(208, 224, 64), rim);
}
} // namespace OASIS::TRAIN
