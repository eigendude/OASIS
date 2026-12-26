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
#include <stdexcept>

namespace OASIS::TRAIN
{
double Delta(double a, double b, double length)
{
  return std::remainder(a - b, length);
}

Scene::Scene(const std::string& file)
{
  cv::FileStorage fs(file, cv::FileStorage::READ);
  if (!fs.isOpened())
    throw std::runtime_error("Cannot open train survey " + file);
  if (fs["frame"].string() != BASE_FRAME)
    throw std::runtime_error("Expected a J1_base train survey");
  fs["survey_axes"] >> surveyAxes;
  fs["rails"] >> m_rails;
  fs["world_cov"] >> m_worldCov;
  fs["local_cov"] >> m_localCov;
  fs["world"] >> world.matrix;
  // J1 rail contact is one brick (three 3.2 mm plates) above the base
  const cv::Affine3d expected(cv::Matx33d::eye(), cv::Vec3d(0, 0, .0096));
  if (!(cv::norm(world.matrix - expected.matrix) < 1e-12) ||
      !(cv::norm(surveyAxes.t() * surveyAxes - cv::Matx33d::eye()) < 1e-6) ||
      cv::determinant(surveyAxes) < 0)
    throw std::runtime_error("Invalid J1 survey axes");
  fs["station"] >> station.matrix;
  fs["station_k"] >> stationK;
  fs["station_d"] >> stationD;
  if (stationD.type() != CV_64F || stationD.size() != cv::Size(5, 1))
    throw std::runtime_error("Invalid Station distortion");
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
  fs["tags"] >> tags;
  fs["hallway_tags"] >> hallwayTags;
  fs["tag_cov"] >> tagCov;
  fs["faces"] >> faces;
  fs["vertices"] >> vertices;
  if (m_rails.size() != cv::Size(6, 79) || m_rails.type() != CV_64F ||
      m_worldCov.size() != cv::Size(9, 79) || m_localCov.size() != m_worldCov.size() ||
      hallwayTags.type() != CV_64F || hallwayTags.size() != tags.size() ||
      tags.size() != cv::Size(3, 40) || tagCov.size() != cv::Size(30, 30) || faces.cols != 4 ||
      vertices.cols != 3 || cv::sum(faces.col(0))[0] != vertices.rows || !cv::checkRange(m_rails) ||
      Length() <= 0)
    throw std::runtime_error("Invalid train survey");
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
cv::Vec3d Scene::Point(double s) const
{
  const int i = Segment(s);
  const double* a = m_rails.ptr<double>(i);
  const double* b = m_rails.ptr<double>(i + 1);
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
cv::Affine3d Scene::Pose(double s) const
{
  const cv::Vec3d rear = Point(s);
  // Solve for a 160 mm axle chord even when the arc is longer
  double distance = .160;
  cv::Vec3d chord;
  for (int i = 0; i < 3; i++)
  {
    chord = Point(s + distance) - rear;
    distance *= .160 / cv::norm(chord);
  }
  const cv::Vec3d x = cv::normalize(chord);
  const cv::Vec3d y = cv::normalize(cv::Vec3d(0, 0, 1).cross(x));
  const cv::Vec3d z = x.cross(y);
  return cv::Affine3d(cv::Matx33d(x[0], y[0], z[0], x[1], y[1], z[1], x[2], y[2], z[2]), rear);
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
