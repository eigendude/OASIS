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
#include "cones/render.hpp"
#include "desk_camera.hpp"
#include "raster.hpp"
#include "train/references.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

#include <opencv2/imgproc.hpp>
#include <rclcpp/time.hpp>

namespace OASIS::TRAIN
{
namespace
{
// Clip a convex face in optical space. Distortion well beyond the sensor
// otherwise changes the slope of a straight raster edge inside the image.
void ClipSide(std::span<const cv::Vec3d> face, const cv::Vec3d& normal, std::vector<cv::Vec3d>& out)
{
  out.clear();
  if (face.empty())
    return;
  auto a = face.back();
  double u = a.dot(normal);
  for (const auto& b : face)
  {
    const double v = b.dot(normal);
    if ((u < 0) != (v < 0))
      out.push_back((u * b - v * a) / (u - v));
    if (v >= 0)
      out.push_back(b);
    a = b;
    u = v;
  }
}

double Distance(const Quad& a, const Quad& b)
{
  double distance = 0;
  for (size_t j = 0; j < 4; ++j)
    distance = std::max(distance, cv::norm(a[j] - b[j]));
  return distance;
}

// A detected print can precede the first multi-tag camera fix. Recover
// its optical depth from the measured square without updating T0.
cv::Vec4d MeasuredDepth(const Quad& corners, const cv::Matx33d& k, double size)
{
  const std::array<cv::Point2f, 4> square{{{0, 0}, {1, 0}, {1, 1}, {0, 1}}};
  std::array<cv::Point2f, 4> uv;
  std::copy(corners.begin(), corners.end(), uv.begin());
  const cv::Matx33d h =
      k.inv() * cv::Matx33d(cv::getPerspectiveTransform(square.data(), uv.data()));
  const double scale = size * 2 / (cv::norm(h.col(0)) + cv::norm(h.col(1)));
  cv::Vec4d z;
  for (int j = 0; j < 4; ++j)
    z[j] = scale * (h(2, 0) * square[j].x + h(2, 1) * square[j].y + h(2, 2));
  return z;
}
} // namespace

std::optional<cv::Affine3d> DeskProjection::At(const Scene& scene,
                                               int64_t ns,
                                               const Lens& lens,
                                               const Corners* tags,
                                               const std::optional<cv::Affine3d>& optical,
                                               const cv::Mat& image)
{
  // At most two Desk periods since the last independent pose.
  if (ns <= m_last || ns - m_fix > 135000000 || lens.k != m_lens.k || lens.d != m_lens.d)
    m_reference.reset();
  m_last = ns;
  // A dropped detector packet is distinct from a negative detection.
  // Only the former may use exact-location matches to the original
  // print pixels, before any overlay. Never chain matches or refresh m_fix.
  const bool bgr = image.type() == CV_8UC3 && image.size() == cv::Size(1920, 1080);
  if (!tags && (!m_reference || !bgr))
  {
    m_reference.reset();
    return optical;
  }

  if (tags && tags->size() != scene.prints.size())
  {
    m_reference.reset();
    return optical;
  }
  const auto& pixels = tags ? *tags : m_pixels;
  size_t count = m_count;
  if (tags)
  {
    count = 0;
    for (size_t i = 0; i < pixels.size(); ++i)
      if (scene.prints[i].reference && pixels[i])
        ++count;
  }

  // Compare both solutions with the same keyed T0 corners. A change
  // of inlier subset can move the fitted camera 80 mm at a fixed desk.
  // Compare centres to the original exposure to catch gradual travel.
  std::vector<cv::Mat> samples(pixels.size());
  auto support = [&](const cv::Affine3d& camera, bool checkMotion)
  {
    std::vector<cv::Point2d> centers;

    for (size_t i = 0; i < pixels.size(); ++i)
    {
      if (!scene.prints[i].reference || !scene.prints[i].valid || !pixels[i] ||
          (checkMotion && !m_pixels[i]))
        continue;
      const auto& corners = *pixels[i];
      cv::Point2d center{}, delta{};
      bool good = true;
      for (size_t j = 0; j < 4; ++j)
      {
        const auto p = camera * cv::Vec3d(scene.opticalTags.ptr<double>(4 * i + j));
        const auto& uv = corners[j];
        if (!(p[2] > 0 && uv.x >= 0 && uv.y >= 0 && uv.x < 1920 && uv.y < 1080 &&
              cv::norm(lens.Project(p) - uv) <= 3.))
        {
          good = false;
          break;
        }
        center += .25 * uv;
        if (checkMotion)
          delta += .25 * (uv - (*m_pixels[i])[j]);
      }
      // Subpixel centre tolerance below one output pixel of motion
      if (!good || cv::norm(delta) > .75)
        continue;
      // The smallest distant print spans about 42 px. Keep the central
      // 36 px and test a two-pixel border for a competing displacement.
      const cv::Rect patch(cvRound(center.x) - 18, cvRound(center.y) - 18, 36, 36);
      const cv::Rect search(patch.x - 2, patch.y - 2, 40, 40);
      if (!tags)
      {
        if (m_prints[i].empty())
          continue;
        cv::Mat gray, score;
        cv::cvtColor(image(search), gray, cv::COLOR_BGR2GRAY);
        cv::matchTemplate(gray, m_prints[i], score, cv::TM_CCOEFF_NORMED);
        cv::Point best;
        double peak;
        cv::minMaxLoc(score, nullptr, &peak, nullptr, &best);
        // Demand near-identical texture with the maximum at zero shift
        if (!(peak >= .95 && best == cv::Point(2, 2)))
          continue;
      }
      else if (!checkMotion && bgr && (search & cv::Rect(0, 0, 1920, 1080)) == search)
      {
        cv::Mat gray;
        cv::cvtColor(image(patch), gray, cv::COLOR_BGR2GRAY);
        cv::Scalar mean, sd;
        cv::meanStdDev(gray, mean, sd);
        // Require contrast of at least 20 gray levels on the 8-bit image
        if (sd[0] >= 20)
          samples[i] = gray;
      }

      centers.push_back(center);
    }
    // Localization already checked information. This is only a display
    // hold against a current majority of stationary, matching image patches.
    return 2 * centers.size() > (checkMotion ? std::max(count, m_count) : count) ? centers.size()
                                                                                 : size_t{};
  };
  const auto held = m_reference ? support(*m_reference, true) : 0;
  const auto fresh = optical && tags ? support(*optical, false) : 0;
  if (optical)
    m_fix = ns;
  if (held && held >= fresh)
    return m_reference;
  m_reference.reset();
  if (fresh)
  {
    m_reference = optical;
    m_pixels = pixels;
    m_prints = std::move(samples);
    m_count = count;
    m_lens = lens;
  }
  return optical;
}

Overlay::Overlay(View view, std::shared_ptr<HallwayGpu> gpu)
  : m_scene(SurveyPath()),
    m_rails(m_scene),
    m_bridges(m_scene),
    m_view(view),
    m_desk(DeskPath()),
    m_rgbGuide(
        std::make_shared<CameraGuide>(cv::Size(1920, 1080), m_scene.hallwayK, m_scene.w1Plane)),
    m_gpu(std::move(gpu)),
    m_hallwayTags(m_scene.prints.size()),
    m_landmarks(m_scene.prints.size())
{
  auto load = [&](auto& model, const std::string& path, const auto&... args)
  {
    try
    {
      model.emplace(path, args...);
    }
    catch (const std::exception& error)
    {
      m_assetWarnings += path + " " + error.what() + "\n";
    }
  };
  if (view != View::Desk)
    load(m_deskLaptop.model, MacBookPath());
  if (view != View::Falcon)
  {
    load(m_ship, FalconPath());
    load(m_falconCamera, FalconCameraPath(), "FalconCameraOptical");
  }
  if (view != View::Station)
  {
    load(m_module, StationPath(), "StationOptical");
    m_stationGuide = CameraGuide::Raw(
        {640, 480}, Lens{m_scene.stationK, PlumbBob(m_scene.stationD.ptr<double>())},
        m_scene.w1Plane);
    if (!m_stationGuide)
      m_assetWarnings += "Invalid Station camera guide calibration\n";
  }
  if (view == View::Hallway)
  {
    load(m_satelliteLaptop.model, SatellitePath());
    load(m_tvCabinet, TvCabinetPath());
    for (size_t i = 0; i < m_hallwayTags.size(); ++i)
    {
      m_hallwayTags[i].info = m_scene.prints[i];
      // The dated TV survey is a display fallback only. Never use it as
      // the current pose or as support for camera registration.
      if (m_scene.prints[i].curled)
        m_hallwayTags[i].info.valid = true;
      for (size_t j = 0; j < 4; ++j)
      {
        m_hallwayTags[i].physical[j] = cv::Vec3d(m_scene.tags.ptr<double>(4 * i + j));
        m_hallwayTags[i][j] = cv::Vec3d(m_scene.hallwayTags.ptr<double>(4 * i + j));
      }
    }
  }
}

void Overlay::SetHallwayDistortion(const PlumbBob& distortion)
{
  // A projection already in flight keeps its calibration.
  if (m_rgbGuide->Matches(distortion))
    return;
  auto next = std::make_shared<CameraGuide>(*m_rgbGuide);
  if (next->SetDistortion(distortion))
    m_rgbGuide = std::move(next);
}

void Overlay::SetFalconLens(const std::optional<FisheyeLens>& lens)
{
  if (lens == m_falconLens)
    return;
  m_falconLens = lens;
  auto guide = lens ? CameraGuide::Wide({1920, 1080}, *lens, m_scene.w1Plane) : std::nullopt;
  m_falconGuide = guide ? std::make_shared<CameraGuide>(std::move(*guide)) : nullptr;
}

void Overlay::Laptop::Update(const std::optional<cv::Affine3d>& pose,
                             const Lens& native,
                             cv::Size grid,
                             cv::Vec4d w1Plane)
{
  optical = pose;
  if (!optical || (lens.k == native.k && lens.d == native.d))
    return;
  lens = native;
  auto next = CameraGuide::Raw(grid, lens, w1Plane);
  guide = next ? std::make_shared<CameraGuide>(std::move(*next)) : nullptr;
}

void Overlay::Laptop::Append(CameraLayer& layer, cv::Vec3d tint) const
{
  if (!optical || !model)
    return;
  if (const auto fit = measured ? measured : DeskPlacement::Solve(*optical, model->anchor))
  {
    // Both bodies and the guide share one exposure, including orbit views
    auto& lid = layer.cameras.emplace_back(&model->panel, *optical, guide.get(), tint);
    lid.inT0 = fit->panel;
    lid.part = &model->base;
    lid.partInT0 = fit->base;
  }
}

std::optional<OASIS::TRAIN::Laptop> Overlay::DeskFromAngle(const DeskHistory::Sample& visual,
                                                           DeskHistory::Time lid,
                                                           double angle) const
{
  if (!m_deskLaptop.model)
    return {};
  return OASIS::TRAIN::Laptop::FromAngle(visual.source, visual.optical, lid, angle,
                                         m_deskLaptop.model->anchor);
}

cv::Mat Overlay::DeskDetail(const cv::Matx33d& attitude, double opening) const
{
  const auto& model = m_deskLaptop.model;
  if (!model || !(opening >= 0 && opening <= CV_PI) || !cv::checkRange(attitude) ||
      cv::norm(attitude.t() * attitude - cv::Matx33d::eye()) > 1e-6 ||
      cv::determinant(attitude) < 0)
    return {};
  using T = cv::Affine3d;
  using V = cv::Vec3d;
  using R = cv::Matx33d;
  const T body(attitude);
  const T panel = body * T(V(CV_PI / 2 - opening, 0, 0));
  CameraLayer layer;
  auto& lid = layer.cameras.emplace_back(&model->panel,
                                         panel * T(R(-1, 0, 0, 0, -1, 0, 0, 0, 1), model->anchor),
                                         nullptr, V(178, 255, 78));
  lid.inT0 = panel;
  lid.part = &model->base;
  lid.partInT0 = body;
  const V eye(.41, -.68, .38);
  const V forward = cv::normalize(V(0, -.07, .08) - eye);
  const V right = cv::normalize(forward.cross(V(0, 0, 1)));
  const V down = forward.cross(right);
  const T view = T(R(right[0], down[0], forward[0], right[1], down[1], forward[1], right[2],
                     down[2], forward[2]),
                   eye)
                     .inv();
  const cv::Size size(264, 194);
  const Lens lens{R(360, 0, 132, 0, 360, 98, 0, 0, 1)};
  cv::Mat tile(size, CV_8UC3, cv::Scalar(31, 23, 17));
  layer.DrawLive(tile, {}, HudDepth(size), view, lens);
  const cv::Scalar accent(178, 255, 78);
  cv::line(tile, {0, 0}, {0, size.height - 1}, accent, 4);
  cv::putText(tile, "MACBOOK", {14, 22}, cv::FONT_HERSHEY_SIMPLEX, .50, {239, 239, 239}, 1,
              cv::LINE_AA);
  cv::putText(tile, cv::format("%.2f deg", opening * 180 / CV_PI), {162, 22},
              cv::FONT_HERSHEY_SIMPLEX, .49, accent, 1, cv::LINE_AA);
  cv::putText(tile, "RELATIVE   /   NO ROOM FIX", {14, 181}, cv::FONT_HERSHEY_SIMPLEX, .44,
              {207, 195, 179}, 1, cv::LINE_AA);
  return tile;
}

void Overlay::SetDeskCamera(const std::optional<cv::Affine3d>& optical,
                            const Lens& lens,
                            const std::optional<OASIS::TRAIN::Laptop>& state)
{
  m_deskLaptop.measured.reset();
  if (state && state->Valid())
  {
    m_deskLaptop.measured = DeskPlacement{state->base, state->Panel()};
    m_deskLaptop.Update(state->optical, lens, {1920, 1080}, m_scene.w1Plane);
    return;
  }
  m_deskLaptop.Update(optical, lens, {1920, 1080}, m_scene.w1Plane);
}

void Overlay::SetSatelliteCamera(const std::optional<cv::Affine3d>& optical,
                                 const Lens& lens,
                                 const std::optional<BaseReference>& independentBase)
{
  m_satelliteLaptop.measured.reset();
  if (optical && independentBase && m_satelliteLaptop.model)
    if (auto inferred =
            OASIS::TRAIN::Laptop::Infer(independentBase->exposure, *optical, independentBase->pose,
                                        m_satelliteLaptop.model->anchor))
      m_satelliteLaptop.measured = DeskPlacement{inferred->base, inferred->Panel()};
  m_satelliteLaptop.Update(optical, lens, {1280, 720}, m_scene.w1Plane);
}

CameraLayer Overlay::Cameras(const Query::Response* reply,
                             double time,
                             std::span<const cv::Affine3d> desks) const
{
  CameraLayer layer;
  // The deferred orbit pass can outlive the map snapshot from this frame
  if (!desks.empty())
    layer.desks = {&m_desk, {desks.begin(), desks.end()}};
  m_deskLaptop.Append(layer, {178, 255, 78});
  m_satelliteLaptop.Append(layer, {201, 171, 10});
  if (reply &&
      (reply->header.frame_id != BASE_FRAME || rclcpp::Time(reply->header.stamp).seconds() != time))
    return layer;
  // A zero distribution denotes an unavailable Station mount
  if (m_view != View::Station && reply &&
      ValidCovariance(LOCALIZATION::Cov(reply->station.covariance.data())))
    if (const auto pose = LOCALIZATION::ReadPose(reply->station.pose))
      layer.cameras.emplace_back(m_module ? &*m_module : nullptr, *pose,
                                 m_stationGuide ? &*m_stationGuide : nullptr,
                                 cv::Vec3d(255, 105, 190));
  if (!reply)
    return layer;
  const rclcpp::Time exposure(reply->header.stamp);

  // MP checks the coverage interval. An older visual origin is expected
  // when the localizer has continuous inertial support.
  auto causal = [&](const auto& header)
  {
    return header.frame_id == BASE_FRAME && header.stamp.sec >= 0 &&
           header.stamp.nanosec < 1'000'000'000 && rclcpp::Time(header.stamp).nanoseconds() > 0 &&
           rclcpp::Time(header.stamp) <= exposure;
  };
  if (m_view != View::Falcon && reply->falcon_valid && causal(reply->falcon_observation))
    if (const auto pose = LOCALIZATION::ReadPose(reply->falcon.pose))
    {
      auto& ship = layer.cameras.emplace_back(m_ship ? &*m_ship : nullptr, *pose,
                                              m_falconGuide.get(), cv::Vec3d(48, 179, 255));
      if (m_falconCamera)
      {
        // Both bodies register independently to this exposure's lens.
        // Only the hull transform contains the turntable offset.
        ship.part = &*m_falconCamera;
        ship.partInT0 = *pose * m_falconCamera->ToOptical();
      }
    }
  if (m_view != View::Hallway && reply->hallway_valid && causal(reply->hallway_observation))
    if (const auto pose = LOCALIZATION::ReadPose(reply->hallway.pose))
      layer.kinect.emplace(pose->inv(), *m_rgbGuide);
  return layer;
}

void Overlay::SetHallwayTags(const LOCALIZATION::TagPoses& poses)
{
  // Carry each print's calibrated Hallway corner residuals with the print,
  // just as WorldCamera does. Always start from the original survey.
  const auto nominal = StaticScene(m_scene);
  for (size_t i = 0; i < m_scene.prints.size(); ++i)
  {
    const auto& tag = m_scene.prints[i];
    if (tag.television)
      continue;
    auto found = poses.find({tag.family, tag.id});
    m_hallwayTags[i].info.valid = found != poses.end() && tag.valid;
    if (!m_hallwayTags[i].info.valid)
      continue;
    const auto fromSurvey = found->second * Transform(nominal.tags[i].pose).inv();
    for (size_t j = 0; j < 4; ++j)
    {
      m_hallwayTags[i].physical[j] = fromSurvey * cv::Vec3d(m_scene.tags.ptr<double>(4 * i + j));
      m_hallwayTags[i][j] = fromSurvey * cv::Vec3d(m_scene.hallwayTags.ptr<double>(4 * i + j));
    }
  }
  m_landmarks.assign(m_scene.prints.size(), {});
}

void Overlay::DrawStation(cv::Mat& image,
                          const cv::Affine3d& fromT0,
                          const cv::Affine3d& boardInT0,
                          const Query::Response* reply,
                          const std::vector<cv::Point2f>& corners,
                          std::span<const cv::Affine3d> desks,
                          cv::Mat* stationMask)
{
  if (image.cols != 640 || image.rows != 480)
    return;
  const Lens lens{m_scene.stationK, cv::Vec<double, 5>(m_scene.stationD.ptr<double>())};
  DrawStationBoard(image, fromT0 * boardInT0, lens, corners);
  DrawTrack(image, fromT0, lens, reply, desks, stationMask);
  CONES::Plan(image, m_scene, m_cones);
}

void Overlay::DrawTrack(cv::Mat& image,
                        const cv::Affine3d& fromT0,
                        const Lens& lens,
                        const Query::Response* reply,
                        std::span<const cv::Affine3d> desks,
                        cv::Mat* stationMask)
{
  const auto cameras =
      Cameras(reply, reply ? rclcpp::Time(reply->header.stamp).seconds() : 0., desks);
  std::optional<HudDepth> paint;
  if (!cameras.Empty())
    paint.emplace(image.size());
  auto* capture = paint ? &*paint : nullptr;
  m_rails.Draw(image, fromT0, lens, {}, capture);
  if (reply && reply->boxcar_valid)
    Mesh(image, fromT0 * Transform(reply->boxcar), lens, {}, capture, false, stationMask);
  if (paint)
    m_raw.Draw(cameras, image, *paint, fromT0, lens);
  CONES::Draw(image, fromT0, lens, m_cones);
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
                   const Display& display,
                   std::optional<double> downward,
                   const std::optional<OrbitFocus>& focus,
                   Finish* deferred)
{
  if (deferred)
    *deferred = {};
  m_projection.reset();
  const bool hallway = m_view == View::Hallway;
  if (image.cols != 1920 || image.rows != 1080)
    return;
  if (time < m_time || time - m_time > 3)
  {
    m_landmarks.assign(m_scene.prints.size(), {});
  }
  m_time = time;
  const bool turn =
      hallway && orbitSeconds && *orbitSeconds >= 0 && *orbitSeconds < HallwayOrbit::DURATION;
  if (!turn || *orbitSeconds == 0.)
    m_orbit.reset();
  const auto& k = hallway ? m_scene.hallwayK : m_scene.falconK;
  Corners measured(m_scene.prints.size());
  if (tags)
  {
    const References refs(m_scene, tags->detections);
    for (const auto& d : tags->detections)
    {
      const auto slot = m_scene.Find(d.family, d.id);
      if (!slot || d.hamming < 0 || d.hamming > 2 || refs.Duplicate(*slot) || refs.Screen(d))
        continue;
      Quad quad;
      for (int j = 0; j < 4; ++j)
        quad[j] = {d.corners[j].x - .5, d.corners[j].y - .5};
      measured[*slot] = quad;
    }
  }

  bool aligned = reply && (hallway ? reply->hallway_valid : reply->falcon_valid);
  cv::Affine3d camera;
  if (aligned)
    camera = Transform(hallway ? reply->hallway : reply->falcon).inv();
  if (!hallway && tags)
  {
    // Never paint pixels from a delayed exposure or infer a camera from ink
    if (reply && tags->header.stamp != reply->header.stamp)
      measured.assign(m_scene.prints.size(), {});
    else if (aligned)
      for (size_t i = 0; i < measured.size(); ++i)
        if (m_scene.prints[i].reference && measured[i])
          m_landmarks[i].visible = true;
  }

  // Only the camera path persists. Compose this exposure's live surfaces
  // first, then project the mapped prints into the destination view.
  if (turn && !m_orbit && aligned && desks.size() == 3)
    m_orbit = std::make_shared<HallwayOrbit>(camera, desks.first<3>(), Lens{k}, m_gpu);
  cv::Mat depthMm = sourceDepth;
  std::optional<HudDepth> paint;
  if (m_orbit)
  {
    // If an exposure misses its registration, keep the path and use
    // the launch transform for the new image. Never reuse old pixels.
    if (!aligned)
    {
      camera = m_orbit->Home();
      aligned = true;
    }
    if (desks.size() != 3)
      desks = m_orbit->Desks();
  }

  auto cameras = aligned ? Cameras(reply, time, desks) : CameraLayer{};
  const bool orbit = m_orbit && orbitSeconds.value_or(0.) > 0;
  // Palette recovery is for appearance and ordinary occlusion only. Keep
  // the original metric argument separate for print reconstruction.
  if (hallway && (depthMm.type() != CV_16U || depthMm.size() != image.size()))
    depthMm = DepthFromViridis(image);
  if (orbit || !cameras.Empty())
    paint.emplace(image.size());
  auto* capture = paint ? &*paint : nullptr;

  if (aligned)
  {
    cv::Mat deskInverse;
    // Falcon keeps 67% of the live color. Composite once, below the rails.
    if (!desks.empty())
    {
      cv::Mat objects, objectMm;
      if (hallway && color.type() == CV_8UC3 && color.size() == image.size())
        objects = TabletopMask(image, depthMm, camera, Lens{k}, desks,
                               capture ? &objectMm : nullptr, m_gpu.get());
      deskInverse = m_desk.Draw(image, camera, Lens{k}, desks, hallway ? depthMm : cv::Mat{},
                                hallway ? 1. : .33, capture);
      if (!objects.empty())
      {
        color.copyTo(image, objects);
        if (capture)
          objectMm.copyTo(capture->mm, objects);
      }
    }
    DrawProjectedBoard(image, camera * (hallway ? m_scene.hallwayBoard : m_scene.opticalBoard),
                       Lens{k}, m_scene, hallway ? BoardStyle::Hallway : BoardStyle::Train, board,
                       depthMm, capture);
    cv::Mat bridgeMm;
    if (!orbit)
    {
      bridgeMm = m_bridges.Draw(image, camera, Lens{k}, depthMm, deskInverse);
      if (capture && !bridgeMm.empty())
        bridgeMm.copyTo(capture->mm, bridgeMm != 0);
    }
    m_rails.Draw(image, camera, Lens{k}, depthMm, capture, bridgeMm);
  }

  // Resolve the hanging print from this frame's TV pose for both views.
  // Keep the retained survey unmodified across swivels and map updates.
  auto prints = m_hallwayTags;
  if (hallway && display.inT0)
    for (auto& print : prints)
      if (print.info.television)
      {
        const auto& sheet = print.info;
        if (sheet.curled)
          print.points = TvTagCorners(*display.inT0);
        else
        {
          const auto mount =
              *display.inT0 * cv::Affine3d(cv::Vec3d(0, 0, sheet.angle),
                                           cv::Vec3d(sheet.u, sheet.v, sheet.standoff));
          const double h = sheet.size / 2;
          print.points = {mount * cv::Vec3d(-h, -h, 0), mount * cv::Vec3d(h, -h, 0),
                          mount * cv::Vec3d(h, h, 0), mount * cv::Vec3d(-h, h, 0)};
        }
        print.info.valid = true;
      }
  for (size_t i = 0; i < measured.size(); ++i)
  {
    const auto& info = m_scene.prints[i];
    if (!(hallway ? prints[i].info.valid : info.valid) && !measured[i])
      continue;
    // Falcon may draw the ink it sees, but never extrapolate moving paper
    if (info.television && !hallway && !measured[i])
      continue;
    auto& landmark = m_landmarks[i];
    if (!measured[i] && (orbit || (!hallway && !landmark.visible)))
      continue;
    // Reproject a missing print with the optical pose at this exposure
    Quad projected{};
    cv::Vec4d zMeters;
    bool projectable = aligned && (hallway ? prints[i].info.valid : info.valid);
    if (projectable)
    {
      for (int j = 0; j < 4; ++j)
      {
        const auto xyz = hallway ? camera * prints[i][j]
                                 : camera * cv::Vec3d(m_scene.opticalTags.ptr<double>(4 * i + j));
        if (xyz[2] < .05)
        {
          projectable = false;
          break;
        }
        zMeters[j] = xyz[2];
        projected[j] = Lens{k}.Project(xyz);
      }
    }
    // Old residuals belong to a different swivel angle
    if (info.television && hallway && display.inT0)
      landmark = {};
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
    // Keep the live filter warm without baking camera-facing ink into the wall
    if (orbit)
      continue;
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
    const int id = info.id;
    if (info.family != "tag36h11")
    {
      APRILTAG::DrawTag(image, info.family, id, draw);
      continue;
    }
    if (!hallway)
    {
      APRILTAG::DrawCells(image, id, draw, !measured[i]);
      continue;
    }
    const auto pattern = APRILTAG::PatternBounds(image.size(), draw, true);
    if (pattern.empty())
      continue;
    cv::Mat hidden, printMm, before;
    if (depthMm.type() == CV_16U && depthMm.size() == image.size())
    {
      if (!projectable)
        zMeters = MeasuredDepth(draw, k, info.size);
      hidden = PrintForeground(depthMm, pattern, draw, zMeters, capture ? &printMm : nullptr);
      if (capture)
        before = image(pattern).clone();
    }
    if (!APRILTAG::DrawPattern(image, id, draw, pattern, false, hidden))
      continue;
    if (capture)
      capture->Record(pattern, before, image(pattern), printMm);
    const auto label = HallwayLabelBounds(image.size(), id, pattern, {}, info.television);
    if (label.empty())
      continue;
    // Keep the entire upright label at the near edge of the print. Both
    // the centre and the extrapolated plane can fall behind wall returns.
    const auto background = image(label).clone();
    APRILTAG::DrawLabel(image, id, label);
    if (!hidden.empty())
    {
      const double mm = 1000. * std::min({zMeters[0], zMeters[1], zMeters[2], zMeters[3]});
      const auto depth = depthMm(label);
      background.copyTo(image(label), (depth != 0) & (depth < mm - PrintMarginMm(mm)));
      if (capture)
        capture->Record(label, background, image(label),
                        cv::Mat(label.size(), CV_16U, cv::Scalar(mm)));
    }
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
         capture, orbit);
  }
  // Use the actual source transform, never just the orbit launch fallback.
  // Resolve on a per-exposure copy before handing off the deferred draw.
  const bool metric = sourceDepth.type() == CV_16U && sourceDepth.size() == image.size();
  if (orbit && reply && reply->hallway_valid && metric)
    for (auto& print : prints)
      AttachWallPrint(print, sourceDepth, camera, Lens{k}, capture);

  if (orbit)
    cameras.kinect.emplace(camera, *m_rgbGuide, downward);

  // The producer owns the exposure history. Only the destination pass
  // writes the path's scratch buffer, even as a new turn starts.
  auto finish =
      [this, image, depthMm, camera, k, orbit, path = m_orbit, orbitSeconds, people, display,
       prints = std::move(prints), focus, cameras = std::move(cameras), paint = std::move(paint),
       guides = std::array{m_rgbGuide, m_falconGuide, m_deskLaptop.guide, m_satelliteLaptop.guide},
       hallway, cones = m_cones, aligned, metric]() mutable -> std::optional<HudView>
  {
    (void)guides; // CameraView and Kinect borrow their physical guides
    auto* ink = paint ? &*paint : nullptr;
    if (orbit)
    {
      auto view = path->Render(image, depthMm, *ink, camera, *orbitSeconds, m_scene.hallwayBoard,
                               people, display, prints, &m_bridges, focus, &cameras,
                               m_tvCabinet ? &*m_tvCabinet : nullptr);
      view.orbit.emplace(camera, *orbitSeconds, metric, std::move(prints));
      CONES::Draw(image, view.fromT0, view.lens, cones);
      return view;
    }
    if (hallway && aligned)
    {
      DrawDisplay(image, display, k, camera, depthMm, {}, ink ? &ink->mm : nullptr);
      if (m_tvCabinet)
        m_tvCabinet->Draw(image, display, k, camera, depthMm, {}, ink ? &ink->mm : nullptr);
    }
    if (!cameras.Empty())
      cameras.DrawLive(image, depthMm, *ink, camera, Lens{k});
    for (const auto& person : people)
      POSE::DrawPose(image, person);
    if (aligned)
      CONES::Draw(image, camera, Lens{k}, cones);
    if (hallway && aligned)
      return HudView{camera, Lens{k}};
    return {};
  };
  if (deferred)
    *deferred = std::move(finish);
  else
    m_projection = finish();
}

void Overlay::Mesh(cv::Mat& image,
                   const cv::Affine3d& optical,
                   const Lens& lens,
                   const cv::Mat& depthMm,
                   HudDepth* capture,
                   bool orbit,
                   cv::Mat* stationMask)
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
  // The Station lens bends the left and right boundaries outward. Clip
  // at the pinhole limits with a rim of padding for tangential distortion.
  const double fx = lens.k(0, 0), cx = lens.k(0, 2);
  const cv::Vec3d left(fx, 0, cx + RIM_RADIUS);
  const cv::Vec3d right(-fx, 0, image.cols + RIM_RADIUS - cx);
  const bool clip = m_view == View::Station && (bounds.x == 0 || bounds.br().x == image.cols);
  std::vector<cv::Vec3d> first, second;
  std::vector<cv::Vec3f> projected;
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
      std::span<const cv::Vec3d> face(xyz.data() + start, f[0]);
      if (clip)
      {
        ClipSide(face, left, first);
        ClipSide(first, right, second);
        face = second;
      }
      projected.clear();
      for (size_t j = 0; j < face.size(); ++j)
      {
        const auto& point = face[j];
        const cv::Point2f pixel = clip ? cv::Point2f(lens.Project(point)) : uv[start + j];
        // Sample centers straddle each integer camera pixel by a quarter pixel
        projected.emplace_back(2 * (pixel.x - bounds.x) + .5f, 2 * (pixel.y - bounds.y) + .5f,
                               static_cast<float>(1. / point[2]));
      }
      if (projected.size() >= 3)
        RasterFace(depth, projected.data(), projected.size(), &samples, color);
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
    if (!orbit)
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
      // In orbit the rim is added after resolving the visible body
      capture->surface(bounds).setTo(HudDepth::Boxcar, visible);
    }
    if (!orbit)
      rim.setTo(0, hidden);
  }
  else
  {
    const cv::Mat silhouette = coverage > 0;
    cv::dilate(silhouette, rim, RimBrush());
    cv::subtract(rim, silhouette, rim);
    if (capture)
    {
      cv::Mat expanded, modelMm;
      cv::dilate(coverage, expanded, RimBrush());
      expanded.copyTo(coverage, rim);
      cv::divide(1000., coverage, modelMm, CV_16U);
      modelMm.copyTo(capture->mm(bounds), coverage > 0);
      capture->surface(bounds).setTo(HudDepth::Boxcar, coverage > 0);
    }
  }
  // The annotated Station view preserves the camera pixels and colours
  // this exact projected silhouette only after comparing the image evidence.
  if (m_view == View::Station && stationMask)
  {
    *stationMask = cv::Mat::zeros(image.size(), CV_8U);
    cv::compare(coverage, 0, (*stationMask)(bounds), cv::CMP_GT);
    return;
  }
  cv::addWeighted(layer, .92, roi, .08, 0, roi);
  if (!rim.empty())
    roi.setTo(RIM_COLOR, rim);
}
} // namespace OASIS::TRAIN
