/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include "cones/cones.hpp"
#include "hallway_orbit.hpp"
#include "laptop.hpp"
#include "messages.hpp"
#include "pose/pose_overlay.hpp"
#include "rails.hpp"
#include "registration.hpp"
#include "ros/landmarks.hpp"

#include <array>
#include <chrono>
#include <functional>
#include <memory>
#include <optional>

#include <apriltag_msgs/msg/april_tag_detection_array.hpp>

namespace OASIS::TRAIN
{
// Display only. Validate the rails and car against this exposure's
// whole prints. Never retain a car or feed a held camera to the tracker.
// Supply native pixel centres in scene order and the independently
// solved optical-from-T0 transform if present. A null corners pointer
// means no packet. An empty set means the detector found no support.
class DeskProjection
{
public:
  std::optional<cv::Affine3d> At(const Scene& scene,
                                 int64_t ns,
                                 const Lens& lens,
                                 const Corners* tags,
                                 const std::optional<cv::Affine3d>& optical,
                                 const cv::Mat& image = {});

private:
  std::optional<cv::Affine3d> m_reference;
  Lens m_lens{};
  int64_t m_last{}, m_fix{};
  Corners m_pixels;
  std::vector<cv::Mat> m_prints;
  size_t m_count{};
};

// Per-view appearance residuals. The boxcar dynamics live only on MegaPegasus.
class Overlay
{
public:
  enum class View
  {
    Falcon,
    Hallway,
    Station,
    Desk
  };
  explicit Overlay(View view, std::shared_ptr<HallwayGpu> gpu = {});
  void SetCones(std::vector<CONES::Fix> cones) { m_cones = std::move(cones); }
  // Physical lens updates are independent of the viewing camera
  void SetHallwayDistortion(const PlumbBob& distortion);
  void SetFalconLens(const std::optional<FisheyeLens>& lens);
  // Replace or clear each laptop independently for the current exposure
  std::optional<OASIS::TRAIN::Laptop> DeskFromAngle(const DeskHistory::Sample& visual,
                                                    DeskHistory::Time lid,
                                                    double angle) const;
  void SetDeskCamera(const std::optional<cv::Affine3d>& optical,
                     const Lens& lens,
                     const std::optional<OASIS::TRAIN::Laptop>& state = {});
  void SetSatelliteCamera(const std::optional<cv::Affine3d>& optical,
                          const Lens& lens,
                          const std::optional<BaseReference>& independentBase = {});
  CameraLayer Cameras(const Query::Response* reply,
                      double time,
                      std::span<const cv::Affine3d> desks = {}) const;
  const std::string& AssetWarnings() const { return m_assetWarnings; }
  // Replace the surveyed Hallway print poses with one retained T0 revision
  void SetHallwayTags(const LOCALIZATION::TagPoses& poses);
  // Station uses the same exposure for the print and all T0 geometry
  void DrawStation(cv::Mat& pixels,
                   const cv::Affine3d& fromT0,
                   const cv::Affine3d& boardInT0,
                   const Query::Response* scene,
                   const std::vector<cv::Point2f>& corners,
                   std::span<const cv::Affine3d> desks = {},
                   cv::Mat* stationMask = nullptr);
  void DrawTrack(cv::Mat& pixels,
                 const cv::Affine3d& fromT0,
                 const Lens& lens,
                 const Query::Response* scene,
                 std::span<const cv::Affine3d> desks = {},
                 cv::Mat* stationMask = nullptr);
  // A Hallway producer can hand the destination pass to one ordered
  // consumer. Keep this overlay and borrowed pixel / person storage alive
  // through completion. The result describes that exposure's virtual eye.
  using Finish = std::function<std::optional<HudView>()>;
  void Draw(cv::Mat& pixels,
            const Query::Response* scene,
            const apriltag_msgs::msg::AprilTagDetectionArray* detections,
            double time,
            const std::vector<cv::Point2f>& board = {},
            const cv::Mat& depthMm = {},
            std::span<const cv::Affine3d> desks = {},
            const cv::Mat& color = {},
            std::optional<double> orbitSeconds = {},
            std::span<const POSE::Person> people = {},
            const Display& display = {},
            std::optional<double> downward = {},
            const std::optional<OrbitFocus>& focus = {},
            Finish* deferred = nullptr);
  const Scene& Survey() const { return m_scene; }
  const std::optional<HudView>& Projection() const { return m_projection; }
  // A screen-space inspection view, never a surveyed camera or a cone.
  cv::Mat DeskDetail(const cv::Matx33d& attitude, double opening) const;
  bool Orbiting() const { return bool(m_orbit); }

private:
  struct Laptop
  {
    std::optional<DeskModel> model;
    std::optional<DeskPlacement> measured;
    std::optional<cv::Affine3d> optical;
    Lens lens{};
    std::shared_ptr<const CameraGuide> guide;

    void Update(const std::optional<cv::Affine3d>& pose,
                const Lens& native,
                cv::Size grid,
                cv::Vec4d w1Plane);
    void Append(CameraLayer& layer, cv::Vec3d tint) const;
  };
  struct Landmark
  {
    bool visible{};
    Quad last{}; // Measured corners on the rectified grid
    Quad bias{}; // Survey projection residuals in pixels
    double variance{4.};
  };
  void Mesh(cv::Mat& pixels,
            const cv::Affine3d& optical,
            const Lens& lens,
            const cv::Mat& depthMm = {},
            HudDepth* capture = nullptr,
            bool orbit = false,
            cv::Mat* stationMask = nullptr);
  std::optional<HudView> m_projection;
  std::vector<CONES::Fix> m_cones;
  Scene m_scene;
  Rails m_rails;
  Bridges m_bridges;
  View m_view;
  DepthMesh m_desk;
  std::optional<FalconModel> m_ship;
  std::optional<CameraModule> m_module, m_falconCamera;
  std::optional<TvCabinet> m_tvCabinet;
  Laptop m_deskLaptop, m_satelliteLaptop;
  std::shared_ptr<const CameraGuide> m_rgbGuide, m_falconGuide;
  std::optional<CameraGuide> m_stationGuide;
  std::optional<FisheyeLens> m_falconLens;
  RawCameraLayer m_raw;
  std::string m_assetWarnings;
  std::shared_ptr<HallwayGpu> m_gpu;
  std::shared_ptr<HallwayOrbit> m_orbit;
  HallwayTags m_hallwayTags{};
  std::vector<Landmark> m_landmarks{};
  double m_time{};
};
} // namespace OASIS::TRAIN
