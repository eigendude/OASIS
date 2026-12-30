/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "messages.hpp"

#include "localization/camera.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iterator>
#include <stdexcept>

#include <ament_index_cpp/get_package_share_path.hpp>
#include <nlohmann/json.hpp>
#include <opencv2/core/quaternion.hpp>
#include <openssl/evp.h>
#include <rclcpp/time.hpp>

namespace OASIS::TRAIN
{
namespace
{
constexpr double SURVEY_ANGLE_SIGMA = .021;
cv::Vec3d MountOffset(const Scene& scene, int i)
{
  return scene.Joint(i).translation() - scene.Contact(scene.Distance(i));
}
} // namespace

std::string SurveyPath()
{
  return (ament_index_cpp::get_package_share_path("oasis_visualization") / "config/train.yml.gz")
      .string();
}

std::string SceneIdentity(const std::string& file)
{
  const auto digest = [](const std::string& path) -> std::string
  {
    std::ifstream input(path, std::ios::binary);
    const std::string bytes{std::istreambuf_iterator<char>(input), {}};
    unsigned char raw[EVP_MAX_MD_SIZE];
    unsigned size{};
    if (!input || bytes.empty() ||
        EVP_Digest(bytes.data(), bytes.size(), raw, &size, EVP_sha256(), nullptr) != 1 ||
        size != 32)
      throw std::runtime_error("Cannot identify scene " + path);
    constexpr auto hex = "0123456789abcdef";
    std::string key;
    for (unsigned i = 0; i < size; ++i)
    {
      key += hex[raw[i] >> 4];
      key += hex[raw[i] & 15];
    }
    return key;
  };
  auto key = digest(file);
  if (const auto path = std::getenv("OASIS_LANDMARKS"); path && *path)
    key += "/" + digest(path);
  return key;
}

std::string MapSource(const std::string& identity,
                      int64_t stamp,
                      const Scene& scene,
                      const Survey& received,
                      const std::vector<double>& desks)
{
  auto nominal = RailSurvey(scene);
  nominal.header.stamp = received.header.stamp;
  return nlohmann::json{{"schema", "oasis.map-source/1"},
                        {"installation", identity},
                        {"map_ns", stamp},
                        {"survey_ns", rclcpp::Time(received.header.stamp).nanoseconds()},
                        {"survey_matches", received == nominal},
                        {"desks", desks}}
      .dump();
}

std::string StateEvidence(const std::string& identity,
                          int64_t queryNs,
                          const State& state,
                          const Pose& boxcar)
{
  using Json = nlohmann::json;
  const auto& p = boxcar.pose.position;
  const auto& q = boxcar.pose.orientation;
  return Json{{"schema", "oasis.boxcar/1"},
              {"frame", BASE_FRAME},
              {"installation", identity},
              {"clock", "ROS"},
              {"query_ns", queryNs},
              {"observed_ns", state.observedNs},
              {"views", state.views},
              {"state", state.mean.val},
              {"covariance", state.cov.val},
              {"xyz_xyzw", {p.x, p.y, p.z, q.x, q.y, q.z, q.w}},
              {"legacy_covariance", boxcar.covariance},
              {"absolute_covariance", nullptr},
              {"bounds", nullptr},
              {"unresolved",
               {"state-survey cross covariance", "shared camera and temporal history",
                "axle geometry and as-built rail"}}}
      .dump();
}

std::string DeskPath()
{
  return (ament_index_cpp::get_package_share_path("oasis_visualization") /
          "models/fredrik_desk.obj")
      .string();
}

std::string MacBookPath()
{
  return (ament_index_cpp::get_package_share_path("oasis_visualization") /
          "models/Desk-Mac14-9.glb")
      .string();
}

std::string SatellitePath()
{
  return (ament_index_cpp::get_package_share_path("oasis_visualization") /
          "models/Satellite-MacBookPro14-1.glb")
      .string();
}

std::string TvCabinetPath()
{
  return (ament_index_cpp::get_package_share_path("oasis_visualization") /
          "models/Vizio-M501d-A2R.glb")
      .string();
}

std::string StationPath()
{
  return (ament_index_cpp::get_package_share_path("oasis_visualization") / "models/Station-CM2.glb")
      .string();
}

std::string FalconCameraPath()
{
  return (ament_index_cpp::get_package_share_path("oasis_visualization") /
          "models/Falcon-CM3-Wide.glb")
      .string();
}

std::string FalconPath()
{
  return (ament_index_cpp::get_package_share_path("oasis_visualization") /
          "models/falcon/falcon.yml.gz")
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
  reply.header.frame_id = BASE_FRAME;
  // Survey marginal floors. Fixed angular mounting error is in radians.
  reply.j1 =
      Distribution(scene.Joint(1), scene.Covariance(scene.Distance(1), true), SURVEY_ANGLE_SIGMA);
  // The survey's angular floor was specified at the registered contact.
  // Move the full distribution to the mounting center, retaining XYZ-angle
  // cross terms for subsequent transport to each landmark.
  const auto shared =
      LOCALIZATION::Transport(LOCALIZATION::Cov(reply.j1.covariance.data()), MountOffset(scene, 1));
  std::copy_n(shared.val, 36, reply.j1.covariance.begin());
  reply.checkerboard = Distribution(scene.board, cv::Matx33d::eye() * .0001, .02);
  if (cv::norm(scene.boardCov) > 0.)
    std::copy_n(scene.boardCov.ptr<double>(), 36, reply.checkerboard.covariance.begin());
  reply.station = Distribution(scene.station, cv::Matx33d::eye() * .0004, .03);
  if (!scene.tagPoseCov.empty())
    reply.tag_pose_covariance.assign(scene.tagPoseCov.ptr<double>(),
                                     scene.tagPoseCov.ptr<double>() + scene.tagPoseCov.total());
  for (int i = 0; i < scene.tags.rows / 4; ++i)
  {
    const auto& info = scene.prints[i];
    auto& entry = reply.tags.emplace_back();
    entry.family = info.family;
    entry.id = info.id;
    entry.surface = info.surface;
    entry.size_m = info.size;
    entry.reference = info.reference;
    entry.initialized = info.valid;
    entry.last_reprojection_error_px = std::numeric_limits<double>::quiet_NaN();
    if (!info.valid)
      continue;
    const auto row = [&](int n) { return cv::Vec3d(scene.tags.ptr<double>(i * 4 + n)); };
    const cv::Vec3d x = cv::normalize(row(1) - row(0));
    const cv::Vec3d z = cv::normalize(x.cross(row(3) - row(0)));
    const cv::Vec3d y = z.cross(x);
    const cv::Vec3d center = (row(0) + row(1) + row(2) + row(3)) * .25;
    const cv::Matx33d rot(x[0], y[0], z[0], x[1], y[1], z[1], x[2], y[2], z[2]);
    entry.pose = Distribution(cv::Affine3d(rot, center), cv::Matx33d::zeros(), 0.);
    scene.tagPoseCov(cv::Rect(6 * i, 6 * i, 6, 6))
        .copyTo(cv::Mat(6, 6, CV_64F, entry.pose.covariance.data()));
  }
  return reply;
}

Survey RailSurvey(const Scene& scene)
{
  Survey survey;
  survey.header.frame_id = BASE_FRAME;
  survey.j1 = StaticScene(scene).j1;
  if (static_cast<size_t>(scene.JointCount()) != survey.joints.size())
    throw std::runtime_error("Survey length does not match TrackSurvey");
  // One common angular error moves all 79 mounting points. Preserve the
  // resulting off-diagonal blocks, including the repeated seam.
  const int size = 3 * scene.JointCount();
  cv::Mat lever(size, 3, CV_64F);
  for (int i = 0; i < scene.JointCount(); ++i)
  {
    const auto p = MountOffset(scene, i);
    const cv::Matx33d shift(0, p[2], -p[1], -p[2], 0, p[0], p[1], -p[0], 0);
    cv::Mat(shift * SURVEY_ANGLE_SIGMA).copyTo(lever.rowRange(3 * i, 3 * i + 3));
  }
  survey.center_covariance.resize(size * size);
  cv::Mat centers(size, size, CV_64F, &survey.center_covariance.front());
  centers = scene.contactCovariance + lever * lever.t();
  for (int i = 0; i < scene.JointCount(); ++i)
  {
    auto& joint = survey.joints[i];
    joint.distance_m = scene.Distance(i);
    const auto center = scene.Joint(i).translation();
    const auto contact = scene.Contact(joint.distance_m);
    joint.running_center.x = contact[0];
    joint.running_center.y = contact[1];
    joint.running_center.z = contact[2];
    joint.center.x = center[0];
    joint.center.y = center[1];
    joint.center.z = center[2];
    joint.orientation = Distribution(scene.Joint(i), cv::Matx33d::zeros(), 0.).pose.orientation;
    const auto tangent = scene.PlanDerivative(i);
    joint.planar_tangent.x = tangent[0];
    joint.planar_tangent.y = tangent[1];
    joint.planar_tangent.z = tangent[2];
    const cv::Matx33d cov(centers(cv::Rect(3 * i, 3 * i, 3, 3)));
    std::copy_n(cov.val, 9, joint.covariance.begin());
  }
  return survey;
}

Pose BodyPose(const Scene& scene, const State& state, bool world)
{
  const double s = state.mean[0];
  const auto parent = world ? cv::Affine3d::Identity() : scene.Joint(1).inv();
  const auto pose = [&](double d) { return parent * scene.Pose(d); };
  const auto axes = parent.rotation();
  Pose result = Distribution(pose(s), axes * scene.Covariance(s, world) * axes.t(),
                             world ? SURVEY_ANGLE_SIGMA : .006);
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
