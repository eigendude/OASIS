/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include "scene.hpp"
#include "tracker.hpp"

#include <geometry_msgs/msg/pose_with_covariance.hpp>
#include <oasis_msgs/msg/boxcar_estimate.hpp>
#include <oasis_msgs/msg/track_survey.hpp>
#include <oasis_msgs/srv/scene_at.hpp>

namespace OASIS::TRAIN
{
using Pose = geometry_msgs::msg::PoseWithCovariance;
using Estimate = oasis_msgs::msg::BoxcarEstimate;
using Survey = oasis_msgs::msg::TrackSurvey;
using Query = oasis_msgs::srv::SceneAt;
std::string SurveyPath();
std::string DeskPath();
std::string FalconPath();
std::string FalconCameraPath();
std::string StationPath();
std::string TvCabinetPath();
std::string MacBookPath();
std::string SatellitePath();
cv::Affine3d Transform(const Pose& pose);
Pose Distribution(const cv::Affine3d& transform, const cv::Matx33d& xyz, double angleSigma);
Query::Response StaticScene(const Scene& scene);
Survey RailSurvey(const Scene& scene);
// Rear contact pose and covariance in T0 (world) or physical J1
Pose BodyPose(const Scene& scene, const State& state, bool world);
void SetCar(Query::Response& reply, const Scene& scene, const State& state);
} // namespace OASIS::TRAIN
