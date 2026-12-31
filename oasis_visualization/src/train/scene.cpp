/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "scene.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <stdexcept>

namespace OASIS::TRAIN
{
double Delta(double a, double b, double length)
{
  return std::remainder(a - b, length);
}

std::optional<size_t> Scene::Find(const std::string& family, int id) const
{
  const auto key = Family(family);
  for (size_t i = 0; i < prints.size(); ++i)
    if (prints[i].id == id && prints[i].family == key)
      return i;
  return {};
}

Scene::Scene(const std::string& file)
{
  cv::FileStorage fs(file, cv::FileStorage::READ);
  if (!fs.isOpened())
    throw std::runtime_error("Cannot open train survey " + file);
  if (fs["frame"].string() != BASE_FRAME || fs["format"].string() != "oasis.train/2" ||
      fs["datum"].string() != "wall-180mm" || fs["joint_origin"].string() != "underside")
    throw std::runtime_error("Expected a T0 train survey, format oasis.train/2");
  trackRevision = fs["track_sha256"].string();
  fs["rails"] >> m_rails;
  fs["contact_covariance"] >> contactCovariance;
  cv::Mat residual;
  fs["contact_residual"] >> residual;
  fs["local_cov"] >> m_localCov;
  fs["from_print"] >> fromPrint.matrix;
  const auto axes = fromPrint.rotation();
  if (!cv::checkRange(fromPrint.matrix) ||
      !(cv::norm(axes.t() * axes - cv::Matx33d::eye()) < 1e-6) || cv::determinant(axes) < 0)
    throw std::runtime_error("Invalid print survey axes");
  fs["station"] >> station.matrix;
  fs["station_k"] >> stationK;
  fs["station_d"] >> stationD;
  if (stationD.type() != CV_64F || stationD.size() != cv::Size(5, 1))
    throw std::runtime_error("Invalid Station distortion");
  fs["optical_board"] >> opticalBoard.matrix;
  fs["board"] >> board.matrix;
  fs["station_from_board"] >> stationFromBoard.matrix;
  if (!cv::checkRange(stationFromBoard.matrix) || stationFromBoard.translation()[2] < .2)
    throw std::runtime_error("Invalid Station wall calibration");
  fs["hallway"] >> hallway.matrix;
  fs["hallway_board"] >> hallwayBoard.matrix;
  if (!cv::checkRange(hallwayBoard.matrix) ||
      cv::norm(hallwayBoard.translation() - board.translation()) > .2)
    throw std::runtime_error("Invalid Hallway wall calibration");
  fs["falcon_k"] >> falconK;
  fs["hallway_k"] >> hallwayK;
  cv::FileStorage custom;
  if (const auto path = std::getenv("OASIS_LANDMARKS"); path && *path)
  {
    custom.open(path, cv::FileStorage::READ);
    if (!custom.isOpened() || custom["format"].string() != "oasis.landmarks/1" ||
        custom["frame"].string() != BASE_FRAME || custom["datum"].string() != fs["datum"].string())
      throw std::runtime_error("Invalid T0 landmark configuration");
  }
  const auto& room = custom.isOpened() ? custom : fs;
  if (!room["w1_plane"].empty())
  {
    cv::Mat plane;
    room["w1_plane"] >> plane;
    if (plane.type() != CV_64F || plane.size() != cv::Size(4, 1) || !cv::checkRange(plane) ||
        std::abs(cv::norm(plane.colRange(0, 3)) - 1.) > 1e-9)
      throw std::runtime_error("Invalid W1 plane");
    w1Plane = cv::Vec4d(plane.ptr<double>());
  }
  room["board"] >> board.matrix;
  room["board_cov"] >> boardCov;
  room["desks"] >> desks;
  if (!cv::checkRange(board.matrix) || boardCov.size() != cv::Size(6, 6) ||
      boardCov.type() != CV_64F || !cv::checkRange(boardCov) || desks.size() != cv::Size(6, 3) ||
      desks.type() != CV_64F || !cv::checkRange(desks))
    throw std::runtime_error("Invalid room geometry");
  if (!int(room["survey_board"]))
  {
    // A new physical mount has no inherited per-view residual.
    opticalBoard = hallwayBoard = board;
    stationFromBoard = station.inv() * board;
  }
  if (!room["prints"].isSeq())
    throw std::runtime_error("Missing print metadata");
  for (const auto& record : room["prints"])
  {
    PrintInfo tag{Family(record["family"].string()),
                  int(record["id"]),
                  record["surface"].string(),
                  double(record["size_m"]),
                  int(record["reference"]) != 0,
                  int(record["valid"]) != 0,
                  int(record["television"]) != 0,
                  int(record["curled"]) != 0,
                  double(record["u"]),
                  double(record["v"]),
                  double(record["standoff"]),
                  double(record["angle"])};
    if (tag.id < 0 || tag.family.empty() || !std::isfinite(tag.size) || tag.size <= 0 ||
        Find(tag.family, tag.id) || (tag.reference && (!tag.valid || tag.television)))
      throw std::runtime_error("Invalid or duplicate room print");
    prints.push_back(tag);
  }
  const int count = int(prints.size());
  if (count)
  {
    room["tags"] >> tags;
    room["optical_tags"] >> opticalTags;
    room["hallway_tags"] >> hallwayTags;
    room["tag_cov"] >> tagCov;
    room["pose_cov"] >> tagPoseCov;
    if (tagPoseCov.size() != cv::Size(6 * count, 6 * count) || tagPoseCov.type() != CV_64F ||
        !cv::checkRange(tagPoseCov) || cv::norm(tagPoseCov, tagPoseCov.t(), cv::NORM_INF) > 1e-10)
      throw std::runtime_error("Invalid pose covariance");
    for (const auto* matrix : {&tags, &opticalTags, &hallwayTags})
      if (matrix->type() != CV_64F || matrix->size() != cv::Size(3, 4 * count) ||
          !cv::checkRange(*matrix))
        throw std::runtime_error("Invalid room corners");
    if (tagCov.size() != cv::Size(3 * count, 3 * count) || tagCov.type() != CV_64F ||
        !cv::checkRange(tagCov) || cv::norm(tagCov, tagCov.t(), cv::NORM_INF) > 1e-10)
      throw std::runtime_error("Invalid room covariance");
  }
  fs["faces"] >> faces;
  fs["vertices"] >> vertices;
  if (m_rails.size() != cv::Size(8, 79) || m_rails.type() != CV_64F ||
      residual.size() != cv::Size(3, 79) || residual.type() != CV_64F ||
      !cv::checkRange(residual) || cv::norm(residual.row(0), residual.row(78)) > 1e-10 ||
      contactCovariance.size() != cv::Size(237, 237) || contactCovariance.type() != CV_64F ||
      !cv::checkRange(contactCovariance) || m_localCov.size() != cv::Size(9, 79) ||
      m_localCov.type() != CV_64F || !cv::checkRange(m_localCov) || faces.cols != 4 ||
      vertices.cols != 3 || cv::sum(faces.col(0))[0] != vertices.rows || !cv::checkRange(m_rails) ||
      Distance(0) != 0 ||
      cv::norm(m_rails.row(0).colRange(1, 8), m_rails.row(78).colRange(1, 8)) > 1e-10 ||
      cv::norm(contactCovariance, contactCovariance.t(), cv::NORM_INF) > 1e-10 ||
      cv::norm(contactCovariance.rowRange(0, 3), contactCovariance.rowRange(234, 237),
               cv::NORM_INF) > 1e-10)
    throw std::runtime_error("Invalid train survey");
  m_contacts = m_rails.clone();
  m_worldCov.create(JointCount(), 9, CV_64F);
  for (int i = 0; i < JointCount(); ++i)
  {
    if ((i && Distance(i) <= Distance(i - 1)) || cv::norm(PlanDerivative(i)) == 0)
      throw std::runtime_error("Invalid joint or chainage");
    const auto point = RunningSurface(i) + cv::Vec3d(residual.ptr<double>(i));
    std::copy_n(point.val, 3, m_contacts.ptr<double>(i) + 1);
    const auto block = contactCovariance(cv::Rect(3 * i, 3 * i, 3, 3));
    block.copyTo(m_worldCov.row(i).reshape(1, 3));
  }
}
double Scene::Length() const
{
  return m_rails.at<double>(m_rails.rows - 1, 0);
}
int Scene::Segment(double& s) const
{
  s = std::fmod(s, Length());
  if (s < 0)
    s += Length();
  int i = 0;
  while (i < m_rails.rows - 2 && s >= m_rails.at<double>(i + 1, 0))
    ++i;
  return i;
}
cv::Vec3d Scene::Contact(double s) const
{
  const int i = Segment(s);
  const double* a = m_contacts.ptr<double>(i);
  const double* b = m_contacts.ptr<double>(i + 1);
  const double span = b[0] - a[0];
  const double t = (s - a[0]) / span;
  cv::Vec3d p;
  // Periodic cubic Hermite in plan and linear grade between supports
  for (int j = 0; j < 3; ++j)
  {
    p[j] = a[j + 1] + t * (b[j + 1] - a[j + 1]);
    if (j < 2)
      p[j] += t * (1 - t) *
              ((1 - 2 * t) * (a[j + 1] - b[j + 1]) + span * ((1 - t) * a[j + 4] - t * b[j + 4]));
  }
  return p;
}
namespace
{
// Local X along the grade and positive roll about X
cv::Affine3d Along(cv::Vec3d point, cv::Vec3d direction, double bank)
{
  const auto x = cv::normalize(direction);
  const auto left = cv::normalize(cv::Vec3d(0, 0, 1).cross(x));
  const auto y = left * std::cos(bank) + x.cross(left) * std::sin(bank);
  const auto z = x.cross(y);
  return cv::Affine3d(cv::Matx33d(x[0], y[0], z[0], x[1], y[1], z[1], x[2], y[2], z[2]), point);
}
} // namespace

double Scene::Bank(double s) const
{
  const int i = Segment(s);
  const double t = (s - Distance(i)) / (Distance(i + 1) - Distance(i));
  return std::lerp(m_rails.at<double>(i, 6), m_rails.at<double>(i + 1, 6), t);
}

cv::Affine3d Scene::PieceEnd(int index, bool incoming) const
{
  if (index < 0 || index >= JointCount())
    throw std::out_of_range("Unknown physical joint");
  const int count = JointCount() - 1;
  const int i = (index + count - int(incoming)) % count;
  const auto center = [this](int j) { return cv::Vec3d(m_rails.ptr<double>(j) + 1); };
  const auto chord = center(i + 1) - center(i);
  if (std::hypot(chord[0], chord[1]) < 1e-10)
    throw std::runtime_error("Degenerate track piece");
  // The chord bisects the signed bend. Rotate within the rigid mounting
  // plane, independently of the cubic path's plan derivatives.
  const auto middle = Along(center(index), chord, m_rails.at<double>(i, 6));
  const double angle = m_rails.at<double>(i, 7) * (incoming ? .5 : -.5);
  const double c = std::cos(angle), s = std::sin(angle);
  return middle * cv::Affine3d(cv::Matx33d(c, -s, 0, s, c, 0, 0, 0, 1));
}

cv::Affine3d Scene::Joint(int index) const
{
  return PieceEnd(index, false);
}

cv::Affine3d Scene::Incoming(int index) const
{
  return PieceEnd(index, true);
}

cv::Vec3d Scene::RunningSurface(int index) const
{
  const auto joint = Joint(index);
  const cv::Vec3d up(0, 0, 1);
  const auto a = Incoming(index).rotation() * up;
  const auto b = joint.rotation() * up;
  const double scale = 1 + a.dot(b);
  if (scale < 1e-10)
    throw std::runtime_error("Opposed rail normals");
  return joint.translation() + (a + b) * (RUNNING_HEIGHT / scale);
}

cv::Affine3d Scene::Tabletop(int index) const
{
  if (index == 0 || index == JointCount() - 1)
    return cv::Affine3d::Identity();
  return Projection(index);
}

cv::Affine3d Scene::Projection(int index) const
{
  const auto joint = Joint(index);
  auto point = joint.translation();
  auto direction = joint.rotation() * cv::Vec3d(1, 0, 0);
  point[2] = direction[2] = 0;
  return Along(point, direction, 0);
}

cv::Affine3d Scene::Pose(double s) const
{
  const cv::Vec3d rear = Contact(s);
  // Solve for a 160 mm axle chord even when the arc is longer
  double distance = .160;
  cv::Vec3d chord;
  for (int i = 0; i < 3; i++)
  {
    chord = Contact(s + distance) - rear;
    distance *= .160 / cv::norm(chord);
  }
  return Along(rear, chord, Bank(s));
}
cv::Matx33d Scene::Covariance(double s, bool inWorld) const
{
  const int i = Segment(s);
  const cv::Mat& cov = inWorld ? m_worldCov : m_localCov;
  const double t =
      (s - m_rails.at<double>(i, 0)) / (m_rails.at<double>(i + 1, 0) - m_rails.at<double>(i, 0));
  // Conservative linear blend since adjacent joints share registration error
  return cv::Matx33d(cov.ptr<double>(i)) * (1 - t) + cv::Matx33d(cov.ptr<double>(i + 1)) * t;
}
} // namespace OASIS::TRAIN
