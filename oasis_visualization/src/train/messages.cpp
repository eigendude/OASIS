/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "messages.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include <ament_index_cpp/get_package_share_path.hpp>
#include <opencv2/core/quaternion.hpp>
#include <rclcpp/time.hpp>

namespace OASIS::TRAIN
{
std::string SurveyPath()
{
  return (ament_index_cpp::get_package_share_path("oasis_visualization") / "config/train.yml.gz")
      .string();
}

std::string DeskPath()
{
  return (ament_index_cpp::get_package_share_path("oasis_visualization") /
          "models/fredrik_desk.obj")
      .string();
}

cv::Affine3d Transform(const Pose& pose)
{
  const auto& q = pose.pose.orientation;
  const auto& p = pose.pose.position;
  return cv::Affine3d(cv::Quatd(q.w, q.x, q.y, q.z).toRotMat3x3(), cv::Vec3d(p.x, p.y, p.z));
}

Pose Distribution(const cv::Affine3d& transform, const cv::Matx33d& xyz, double angleSigma)
{
  Pose result;
  auto& p = result.pose.position;
  const auto t = transform.translation();
  p.x = t[0];
  p.y = t[1];
  p.z = t[2];
  auto& q = result.pose.orientation;
  const auto r = cv::Quatd::createFromRotMat(transform.rotation()).normalize();
  q.w = r.w;
  q.x = r.x;
  q.y = r.y;
  q.z = r.z;
  for (int i = 0; i < 3; ++i)
  {
    for (int j = 0; j < 3; ++j)
      result.covariance[6 * i + j] = xyz(i, j);
    result.covariance[(i + 3) * 7] = angleSigma * angleSigma;
  }
  return result;
}

Query::Response StaticScene(const Scene& scene)
{
  Query::Response reply;
  reply.header.frame_id = "world";
  // Survey marginal floors. Fixed angular mounting error is in radians.
  reply.j1 = Distribution(scene.world, scene.Covariance(scene.Distance(1), true), .021);
  reply.checkerboard = Distribution(scene.board, cv::Matx33d::eye() * .0001, .02);
  reply.station = Distribution(scene.station, cv::Matx33d::eye() * .0004, .03);
  for (int i = 0; i < scene.tags.rows / 4; ++i)
  {
    const auto row = [&](int n) { return cv::Vec3d(scene.tags.ptr<double>(i * 4 + n)); };
    const cv::Vec3d x = cv::normalize(row(1) - row(0));
    const cv::Vec3d z = cv::normalize(x.cross(row(3) - row(0)));
    const cv::Vec3d y = z.cross(x);
    const cv::Vec3d center = (row(0) + row(1) + row(2) + row(3)) * .25;
    const cv::Matx33d rot(x[0], y[0], z[0], x[1], y[1], z[1], x[2], y[2], z[2]);
    cv::Matx33d cov;
    for (int r = 0; r < 3; r++)
      for (int c = 0; c < 3; c++)
        cov(r, c) = scene.tagCov.at<double>(3 * i + r, 3 * i + c);
    reply.tags[i] = Distribution(cv::Affine3d(rot, center), cov, i == 0 ? 0. : .025);
  }
  return reply;
}

Survey RailSurvey(const Scene& scene)
{
  Survey survey;
  survey.header.frame_id = "world";
  survey.j1 = StaticScene(scene).j1;
  if (static_cast<size_t>(scene.JointCount()) != survey.joints.size())
    throw std::runtime_error("Survey length does not match TrackSurvey");
  for (int i = 0; i < scene.JointCount(); ++i)
  {
    auto& joint = survey.joints[i];
    joint.distance_m = scene.Distance(i);
    const auto center = scene.world * scene.Point(joint.distance_m);
    joint.center.x = center[0];
    joint.center.y = center[1];
    joint.center.z = center[2];
    const auto tangent = scene.world.rotation() * scene.Tangent(i);
    joint.planar_tangent.x = tangent[0];
    joint.planar_tangent.y = tangent[1];
    joint.planar_tangent.z = tangent[2];
    const auto cov = scene.Covariance(joint.distance_m, true);
    std::copy_n(cov.val, 9, joint.covariance.begin());
  }
  return survey;
}

namespace
{
Pose BodyPose(const Scene& scene, const State& state, bool world)
{
  const double s = state.mean[0];
  const auto pose = [&](double d)
  { return (world ? scene.world : cv::Affine3d::Identity()) * scene.Pose(d); };
  Pose result = Distribution(pose(s), scene.Covariance(s, world), world ? .021 : .006);
  // Propagate the scalar track covariance into XYZ and fixed-axis rotation
  // with a symmetric 2 mm difference. This also retains cross terms.
  const auto a = pose(s - .001);
  const auto b = pose(s + .001);
  const auto delta = b.translation() - a.translation();
  const cv::Vec3d dr = cv::Affine3d(b.rotation() * a.rotation().t()).rvec();
  const cv::Vec<double, 6> j =
      cv::Vec<double, 6>(delta[0], delta[1], delta[2], dr[0], dr[1], dr[2]) / .002;
  for (int r = 0; r < 6; ++r)
    for (int c = 0; c < 6; ++c)
      result.covariance[6 * r + c] += j[r] * j[c] * state.cov(0, 0);
  return result;
}
} // namespace

void SetCar(Query::Response& reply, const Scene& scene, const State& state)
{
  reply.boxcar_valid = true;
  reply.boxcar_observation.frame_id = "track";
  reply.boxcar_observation.stamp = rclcpp::Time(state.observedNs);
  reply.boxcar = BodyPose(scene, state, true);
  reply.boxcar_j1 = BodyPose(scene, state, false);
  auto& estimate = reply.track;
  estimate.header = reply.header;
  estimate.header.frame_id = "track";
  estimate.position_m = std::fmod(state.mean[0], scene.Length());
  if (estimate.position_m < 0)
    estimate.position_m += scene.Length();
  estimate.velocity_mps = state.mean[1];
  std::copy_n(state.cov.val, 4, estimate.covariance.begin());
  estimate.cameras = state.views;
  estimate.offset_u_px = state.offset.x;
  estimate.offset_v_px = state.offset.y;
}
} // namespace OASIS::TRAIN
