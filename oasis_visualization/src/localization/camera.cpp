/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "camera.hpp"

#include "joint.hpp"
#include "tilt.hpp"

#include <algorithm>
#include <cmath>

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

namespace OASIS::LOCALIZATION
{
namespace
{
// Wall grid with 8 by 6 inner corners on 25 mm centres, Y up
std::vector<cv::Point3d> StationCorners()
{
  std::vector<cv::Point3d> local;
  for (int y = 0; y < 6; ++y)
    for (int x = 0; x < 8; ++x)
      local.emplace_back(.025 * (x - 3.5), .025 * (2.5 - y), 0);
  return local;
}

// Maximum corner residual in raw pixels after joint refinement
constexpr double STATION_LIMIT = 2.;

// Verify both diagonals against the known phase, sampling away
// from the edge. The dim Station view has ~20 levels of contrast.
bool StationPhase(const cv::Mat& gray, cv::Point c, size_t i)
{
  if (!cv::Rect(6, 6, 628, 468).contains(c))
    return false;
  auto at = [&](int x, int y) { return int(gray.at<uint8_t>(c.y + y, c.x + x)); };
  int a = at(-5, -5), b = at(5, -5), d = at(5, 5), e = at(-5, 5);
  if ((i % 8 + i / 8) % 2)
  {
    std::swap(a, b);
    std::swap(d, e);
  }
  return std::min(b, e) - std::max(a, d) >= 7;
}

// A detector intersection can jump between subpixel solutions.
// Start refinement at the reported pixel, never at the model prediction.
bool RefineStationCorner(const cv::Mat& gray, size_t index, std::vector<cv::Point2d>& pixels)
{
  std::vector<cv::Point2f> corner{cv::Point2f(pixels[index])};
  // Same six-pixel neighborhood and convergence as the partial grid
  cv::cornerSubPix(gray, corner, {6, 6}, {-1, -1},
                   {cv::TermCriteria::COUNT | cv::TermCriteria::EPS, 25, .01});
  // Limit the change itself to the normal residual budget as well
  if (cv::norm(cv::Point2d(corner.front()) - pixels[index]) > STATION_LIMIT ||
      !StationPhase(gray, corner.front(), index))
    return false;
  pixels[index] = corner.front();
  return true;
}

// A small fixed-axis rotation moves a displaced point by angle cross offset
Cov Shift(cv::Vec3d p)
{
  Cov a = Cov::eye();
  a(0, 4) = p[2];
  a(0, 5) = -p[1];
  a(1, 3) = -p[2];
  a(1, 5) = p[0];
  a(2, 3) = p[1];
  a(2, 4) = -p[0];
  return a;
}

// Propagate pixel noise and one correlated rigid displacement per print.
// The origin error is added once by the caller, after combining landmarks.
std::optional<Estimate> Fit(const std::vector<Print>& prints,
                            const cv::Matx33d& k,
                            const cv::Mat& d,
                            cv::Vec3d r,
                            cv::Vec3d t,
                            double limit)
{
  std::vector<cv::Point3d> xyz;
  std::vector<cv::Point2d> uv;
  for (const auto& p : prints)
  {
    xyz.insert(xyz.end(), p.xyz.begin(), p.xyz.end());
    uv.insert(uv.end(), p.uv.begin(), p.uv.end());
  }
  cv::solvePnPRefineLM(xyz, uv, k, d, r, t);
  cv::Affine3d camera(r, t);
  if (d.empty())
  {
    // At the fitted optical center each rectified ray obeys a rotation
    // homography H = K R between T0 directions and image pixels. Fit its
    // three orthogonal axes to the accepted corners. This handles prints
    // on different walls without treating them as a single flat board.
    const auto eye = camera.inv().translation();
    const auto inverseK = k.inv();
    cv::Matx33d correlation = cv::Matx33d::zeros();
    for (size_t j = 0; j < xyz.size(); ++j)
    {
      const auto world = cv::normalize(cv::Vec3d(xyz[j]) - eye);
      const auto ray = cv::normalize(inverseK * cv::Vec3d(uv[j].x, uv[j].y, 1));
      correlation += ray * world.t();
    }
    cv::Matx33d u, vt;
    cv::Vec3d s;
    cv::SVD::compute(correlation, s, u, vt);
    // A planar view may leave the sign of the third singular vector free
    if (cv::determinant(u * vt) < 0)
      for (int j = 0; j < 3; ++j)
        u(j, 2) *= -1;
    const auto rotation = u * vt;
    t = -(rotation * eye);
    camera = cv::Affine3d(rotation, t);
    r = camera.rvec();
  }
  Estimate result{camera.inv()};
  std::vector<cv::Point2d> projected;
  cv::Mat jac;
  cv::projectPoints(xyz, r, t, k, d, projected, jac);
  cv::Mat cameraJac(jac.rows, 6, CV_64F), printJac(jac.rows, 6, CV_64F);
  double squared = 0;
  size_t i = 0;
  for (const auto& p : prints)
  {
    for (const auto& x : p.xyz)
    {
      double error = cv::norm(projected[i] - uv[i]);
      if (!(error <= limit) || !((camera * cv::Vec3d(x))[2] > 0))
        return {};
      squared += error * error;
      // Columns 3..5 differentiate projection with respect to optical XYZ
      int row = 2 * static_cast<int>(i++);
      cv::Mat grad = jac(cv::Rect(3, row, 3, 2)) * cv::Mat(camera.rotation());
      cameraJac.rowRange(row, row + 2) =
          -grad * cv::Mat(Shift(cv::Vec3d(x) - result.pose.translation())).rowRange(0, 3);
      printJac.rowRange(row, row + 2) =
          grad * cv::Mat(Shift(cv::Vec3d(x) - p.landmark.pose.translation())).rowRange(0, 3);
    }
  }
  cv::Mat inverse;
  // Reject ill-conditioned geometry before converting pixels to metres
  if (!(cv::invert(cameraJac, inverse, cv::DECOMP_SVD) > 1e-7))
    return {};
  // Residual variance after fitting six DOF, with a half-pixel noise floor
  const double variance = std::max(.25, squared / (jac.rows - 6));
  cv::Mat cov = variance * inverse * inverse.t();
  int row = 0;
  for (const auto& p : prints)
  {
    int end = row + 2 * static_cast<int>(p.xyz.size());
    cv::Mat g = inverse.colRange(row, end) * printJac.rowRange(row, end);
    // A common displacement affects every corner on its surface. Sum
    // the signed sensitivities before taking the outer product. Retain
    // their signs so another camera can recover the cross-covariance.
    Cov independent = p.landmark.covariance;
    const auto& modes = p.landmark.shared;
    if (!modes.empty())
    {
      if (result.shared.empty())
        result.shared.resize(modes.size(), Vector::all(0));
      if (modes.size() != result.shared.size())
        return {};
      const Cov gain(g);
      for (size_t j = 0; j < modes.size(); ++j)
      {
        independent -= modes[j] * modes[j].t();
        result.shared[j] -= gain * modes[j];
      }
      // A caller must supply the marginal including the shared part.
      cv::Vec<double, 6> eigen;
      const double tolerance = cv::norm(p.landmark.covariance) * 1e-10;
      if (!cv::checkRange(independent) || cv::norm(independent - independent.t()) > tolerance ||
          !cv::eigen(independent, eigen) || eigen[5] < -tolerance)
        return {};
    }
    cov += g * cv::Mat(independent) * g.t();
    row = end;
  }
  for (const auto& mode : result.shared)
    cov += cv::Mat(mode * mode.t());
  if (!cv::checkRange(cov))
    return {};
  result.covariance = Cov(cov);
  return result;
}
} // namespace

std::optional<Estimate> JointCamera(const ExposureEstimate& grid,
                                    const StationFit& board,
                                    const ExposureEstimate& batch,
                                    std::span<const TagSample> tags,
                                    const cv::Matx33d& k,
                                    const cv::Mat& distortion)
{
  if (grid.id.empty() || batch.id != grid.id || grid.frame != "T0" || batch.frame != grid.frame ||
      grid.exposure <= 0 || grid.support != grid.exposure || batch.exposure != grid.exposure ||
      batch.support != grid.exposure || grid.generation <= 0 ||
      grid.generation != batch.generation || grid.revision <= 0 ||
      grid.revision != batch.revision || grid.predicted || batch.predicted || !board.full ||
      board.support.uv.size() != 48 || board.support.xyz.size() != 48)
    return {};

  std::vector<Print> raw, rectified;
  for (const auto& tag : tags)
  {
    if (!tag.trusted || std::count_if(tags.begin(), tags.end(),
                                      [&](const TagSample& s) { return s.slot == tag.slot; }) != 1)
      continue;
    const auto& p = tag.print;
    if (p.xyz.size() != 4 || p.uv.size() != 4 || !cv::checkRange(p.uv) || !cv::checkRange(p.xyz))
      return {};
    raw.push_back(p);
    rectified.push_back(p);
    if (!distortion.empty())
      cv::undistortPoints(p.uv, rectified.back().uv, k, distortion, cv::noArray(), k);
  }
  if (raw.size() < 2)
    return {};
  const auto independent = Tags(rectified, k, STATION_LIMIT);
  if (!independent)
    return {};
  // Test each solution against the other raw observations before
  // optimizing. A compromise cannot conceal two incompatible surveys.
  auto predicts = [&](const Estimate& e, const Print& p)
  {
    const auto view = e.pose.inv();
    std::vector<cv::Point2d> seen;
    cv::projectPoints(p.xyz, view.rvec(), view.translation(), k, distortion, seen);
    std::vector<double> errors;
    for (size_t i = 0; i < seen.size(); ++i)
    {
      const double error = cv::norm(seen[i] - p.uv[i]);
      if (!((view * cv::Vec3d(p.xyz[i]))[2] > 0 && error <= STATION_LIMIT))
        return false;
      errors.push_back(error);
    }
    if (errors.size() == 48)
    {
      std::sort(errors.begin(), errors.end());
      return (errors[23] + errors[24]) * .5 <= .8;
    }
    return true;
  };
  if (!predicts(*independent, board.support))
    return {};
  for (const auto& p : raw)
    if (!predicts(board.camera, p))
      return {};
  raw.push_back(board.support);
  const auto view = board.camera.pose.inv();
  auto joint = Fit(raw, k, distortion, view.rvec(), view.translation(), STATION_LIMIT);
  if (!joint || !predicts(*joint, board.support))
    return {};
  return joint;
}

// Preserve uncertainty about an alternative transform in the same T0
// tangent axes. The two fits share pixels and survey errors.
Cov Displacement(const Estimate& from, const Estimate& to)
{
  const auto dp = to.pose.translation() - from.pose.translation();
  const auto dr = cv::Affine3d(to.pose.rotation() * from.pose.rotation().t()).rvec();
  const Vector delta(dp[0], dp[1], dp[2], dr[0], dr[1], dr[2]);
  return delta * delta.t();
}

Cov Transport(const Cov& covariance, cv::Vec3d offset)
{
  const auto a = Shift(offset);
  return a * covariance * a.t();
}

std::optional<StationFit> StationGrid(std::span<const cv::Point2f> corners,
                                      const cv::Matx33d& k,
                                      const cv::Mat& distortion,
                                      const Estimate& board,
                                      const cv::Mat& bgr)
{
  if (corners.size() != 8 * 6)
    return {};
  const auto local = StationCorners();
  Print grid{board, {}, {}};
  for (size_t i = 0; i < local.size(); ++i)
  {
    const auto& pixel = corners[i];
    if (!(pixel.x >= 0 && pixel.x < 640 && pixel.y >= 0 && pixel.y < 480))
      return {};
    grid.xyz.emplace_back(board.pose * cv::Vec3d(local[i]));
    grid.uv.emplace_back(pixel);
  }
  // The symmetric print can start at either end. The Station camera
  // stays upright. Resolve the half turn before fitting the physical grid.
  if (grid.uv[7].x < grid.uv[0].x)
    std::reverse(grid.uv.begin(), grid.uv.end());
  if (grid.uv[40].y <= grid.uv[0].y)
    return {};

  cv::Vec3d r, t;
  if (!cv::solvePnP(local, grid.uv, k, distortion, r, t))
    return {};
  const auto camera = cv::Affine3d(r, t) * board.pose.inv();
  auto result = Fit({grid}, k, distortion, camera.rvec(), camera.translation(), STATION_LIMIT);
  const bool full = result.has_value();
  if (!result && bgr.type() == CV_8UC3 && bgr.size() == cv::Size(640, 480))
  {
    cv::Mat gray;
    cv::cvtColor(bgr, gray, cv::COLOR_BGR2GRAY);
    // Recheck the worst corner first. Its correction can reveal a second
    // outlier just inside the original gate. Keep at least 46 unmodified
    // detections and never move the same observation twice.
    size_t previous = grid.uv.size();
    for (int attempt = 0; attempt < 2 && !result; ++attempt)
    {
      std::vector<cv::Point2d> predicted;
      cv::projectPoints(local, r, t, k, distortion, predicted);
      size_t index = grid.uv.size();
      double worst = STATION_LIMIT;
      for (size_t i = 0; i < grid.uv.size(); ++i)
      {
        const double error = cv::norm(grid.uv[i] - predicted[i]);
        if (error > worst)
        {
          worst = error;
          index = i;
        }
      }
      if (index == grid.uv.size() || index == previous ||
          !RefineStationCorner(gray, index, grid.uv))
        return {};
      previous = index;
      cv::solvePnPRefineLM(local, grid.uv, k, distortion, r, t);
      const auto refined = cv::Affine3d(r, t) * board.pose.inv();
      result = Fit({grid}, k, distortion, refined.rvec(), refined.translation(), STATION_LIMIT);
    }
    // Retain disagreement with the original solution as a shared
    // allowance. The two fits use the same exposure and landmark.
    if (result)
      result->covariance += Displacement(*result, Estimate{camera.inv()});
  }
  // Only the printed face is visible
  if (!result || (board.pose.inv() * result->pose).translation()[2] <= 0)
    return {};
  return StationFit{*result, std::move(grid), full};
}

std::optional<StationFit> Station(const cv::Mat& gray,
                                  const cv::Matx33d& k,
                                  const cv::Mat& distortion,
                                  const Estimate& board,
                                  const cv::Affine3d& opticalFromBoard,
                                  bool boardConsensus)
{
  if (gray.type() != CV_8UC1 || gray.size() != cv::Size(640, 480))
    return {};
  const auto local = StationCorners();
  std::vector<cv::Point2d> predicted;
  cv::projectPoints(local, opticalFromBoard.rvec(), opticalFromBoard.translation(), k, distortion,
                    predicted);
  // Keep off-image seed points out of cornerSubPix after a displacement
  std::vector<cv::Point2f> refined(predicted.begin(), predicted.end());
  const cv::Rect2f bounds(0, 0, gray.cols, gray.rows);
  for (auto& point : refined)
    if (!bounds.contains(point))
      point = {};
  cv::cornerSubPix(gray, refined, {6, 6}, {-1, -1},
                   {cv::TermCriteria::COUNT | cv::TermCriteria::EPS, 25, .01});
  Print grid{board, {}, {}};
  std::vector<int> ids;
  for (int i = 0; i < 48; ++i)
  {
    // Stay inside half a nominal cell to preserve the absolute grid index
    if (!bounds.contains(cv::Point2f(predicted[i])))
      continue;
    if (cv::norm(cv::Point2d(refined[i]) - predicted[i]) > 8 || !StationPhase(gray, refined[i], i))
      continue;
    ids.push_back(i);
    grid.xyz.emplace_back(board.pose * cv::Vec3d(local[i]));
    grid.uv.emplace_back(refined[i]);
  }
  // Keep a half-pixel margin for the final joint refinement. Corners
  // along the boxcar roof can pass a looser initial gate and spoil it.
  constexpr double inlier = 1.5;
  cv::Vec3d r, t;
  std::vector<int> inliers;
  if (ids.size() < 12)
    return {};
  if (boardConsensus)
  {
    // Estimate consensus in the print plane. The same pixels must select
    // the same intersections after a change of world origin or axes.
    std::vector<cv::Point2d> plane, pixels;
    for (int i : ids)
      plane.emplace_back(local[i].x, local[i].y);
    cv::undistortPoints(grid.uv, pixels, k, distortion, cv::noArray(), k);
    cv::Mat mask;
    if (cv::findHomography(plane, pixels, cv::RANSAC, inlier, mask).empty())
      return {};
    for (int i = 0; i < mask.rows; ++i)
      if (mask.at<uint8_t>(i))
        inliers.push_back(i);
    // Refine only verified corners in the original distorted pixel grid.
    const auto optical = opticalFromBoard * board.pose.inv();
    r = optical.rvec();
    t = optical.translation();
  }
  else if (!cv::solvePnPRansac(grid.xyz, grid.uv, k, distortion, r, t, false, 100, inlier, .99,
                               inliers))
    return {};
  Print good{board, {}, {}};
  std::vector<cv::Point> cells;
  for (int i : inliers)
  {
    good.xyz.push_back(grid.xyz[i]);
    good.uv.push_back(grid.uv[i]);
    cells.emplace_back(ids[i] % 8, ids[i] / 8);
  }
  // Require support across at least five columns and three rows,
  // including after excluding a suspect intersection
  const auto supported = [&]
  {
    const auto box = cv::boundingRect(cells);
    return cells.size() >= 12 && box.width >= 5 && box.height >= 3;
  };
  if (!supported())
    return {};
  auto result = Fit({good}, k, distortion, r, t, STATION_LIMIT);
  if (!result && boardConsensus)
  {
    // From a held rail alignment the rotation-vector fit can stall even
    // on a rigid print. Try a compositional update on the same corners
    // before diagnosing an outlier. Keep the original seed for trimming.
    auto rotation = r, translation = t;
    cv::solvePnPRefineVVS(good.xyz, good.uv, k, distortion, rotation, translation);
    if (cv::checkRange(rotation) && cv::checkRange(translation))
      result = Fit({good}, k, distortion, rotation, translation, STATION_LIMIT);
  }
  if (!result && boardConsensus)
  {
    // A homography can absorb a displaced corner on the boxcar roof
    // that the rigid pose cannot. Isolate a single residual violation
    // in the original distorted pixels, never peel away a cluster.
    cv::solvePnPRefineLM(good.xyz, good.uv, k, distortion, r, t);
    std::vector<cv::Point2d> projected;
    cv::projectPoints(good.xyz, r, t, k, distortion, projected);
    std::optional<size_t> rejected;
    for (size_t i = 0; i < projected.size(); ++i)
    {
      const double error = cv::norm(projected[i] - good.uv[i]);
      if (!std::isfinite(error))
        return {};
      if (error > STATION_LIMIT)
      {
        if (rejected)
          return {};
        rejected = i;
      }
    }
    if (!rejected)
      return {};
    cells.erase(cells.begin() + *rejected);
    if (!supported())
      return {};
    good.xyz.erase(good.xyz.begin() + *rejected);
    good.uv.erase(good.uv.begin() + *rejected);
    result = Fit({good}, k, distortion, r, t, STATION_LIMIT);
    if (result)
      result->covariance += Displacement(*result, Estimate{cv::Affine3d(r, t).inv()});
  }
  if (!result)
    return {};
  // Reject an alternative planar solution over 5 cm or about 9 degrees
  // from the seed when we cannot see the entire print
  auto delta = (result->pose.inv() * board.pose) * opticalFromBoard.inv();
  if (cv::norm(delta.translation()) > .05 || cv::norm(delta.rvec()) > .16)
    return {};
  return StationFit{*result, std::move(good), false};
}

std::optional<StationFit> StationFeatures(std::span<const StationCorner> corners,
                                          const cv::Matx33d& k,
                                          const cv::Mat& distortion,
                                          const Estimate& board,
                                          const cv::Affine3d& opticalFromBoard,
                                          std::span<const double> reliefM)
{
  if (corners.size() != 24 || !cv::checkRange(opticalFromBoard.matrix) ||
      opticalFromBoard.translation()[2] <= 0)
    return {};
  auto xyz = StationCorners();
  // Sealed signed normal displacements, one per canonical inner corner.
  // An empty profile selects the original flat scene model.
  if (!reliefM.empty())
  {
    if (reliefM.size() != xyz.size())
      return {};
    for (size_t i = 0; i < xyz.size(); ++i)
    {
      if (!std::isfinite(reliefM[i]))
        return {};
      xyz[i].z = reliefM[i];
    }
  }
  std::vector<cv::Point2d> expected;
  cv::projectPoints(xyz, opticalFromBoard.rvec(), opticalFromBoard.translation(), k, distortion,
                    expected);

  Print fit{board, {}, {}}, check{board, {}, {}};
  // Use the entire top three rows. Reserve the second and penultimate
  // columns on every row as independent checks against an index slip.
  for (size_t i = 0; i < corners.size(); ++i)
  {
    const auto& c = corners[i];
    const auto uv = cv::Point2d(c.pixel);
    // Same 20-level phase threshold as the producer. Use the partial
    // search's eight-pixel cap and also stay inside half a local cell.
    const auto adjacent = i % 8 == 7 ? i - 1 : i + 1;
    const double radius = std::min(8., .5 * cv::norm(expected[i] - expected[adjacent]));
    if (!c.visible || c.contrast < 20 || c.contrast > 255 ||
        !cv::Rect2d(0, 0, 640, 180).contains(uv) || !(cv::norm(uv - expected[i]) < radius) ||
        (i % 8 && uv.x <= corners[i - 1].pixel.x) || (i >= 8 && uv.y <= corners[i - 8].pixel.y))
      return {};
    auto& target = i % 8 == 1 || i % 8 == 6 ? check : fit;
    target.xyz.emplace_back(board.pose * cv::Vec3d(xyz[i]));
    target.uv.push_back(uv);
  }

  // Same minimum minor-axis spread in pixels as the mount change test
  const cv::Mat points = cv::Mat(fit.uv).reshape(1);
  const cv::PCA axes(points, {}, cv::PCA::DATA_AS_ROW);
  if (!(axes.eigenvalues.at<double>(1) >= 10. * 10.))
    return {};
  const auto seed = opticalFromBoard * board.pose.inv();
  auto result = Fit({fit}, k, distortion, seed.rvec(), seed.translation(), STATION_LIMIT);
  if (!result)
    return {};
  const auto optical = result->pose.inv();
  const auto delta = optical * seed.inv();
  // Same partial-view solution limits as Station, metres and radians
  if (cv::norm(delta.translation()) > .05 || cv::norm(delta.rvec()) > .16)
    return {};
  cv::projectPoints(check.xyz, optical.rvec(), optical.translation(), k, distortion, expected);
  for (size_t i = 0; i < expected.size(); ++i)
    if (!(cv::norm(expected[i] - check.uv[i]) <= STATION_LIMIT))
      return {};
  return StationFit{*result, std::move(fit), false};
}

std::optional<StationFit> StationInnerGrid(const cv::Mat& gray,
                                           const cv::Matx33d& k,
                                           const cv::Mat& distortion,
                                           const Estimate& board)
{
  if (gray.type() != CV_8UC1 || gray.size() != cv::Size(640, 480))
    return {};
  std::vector<cv::Point2f> corners;
  if (!cv::findChessboardCornersSB(gray, {8, 6}, corners, cv::CALIB_CB_NORMALIZE_IMAGE) ||
      corners.size() != 48)
    return {};
  if (corners[7].x < corners[0].x)
    std::reverse(corners.begin(), corners.end());
  if (corners[40].y <= corners[0].y)
    return {};
  cv::Vec3d r, t;
  if (!cv::solvePnP(StationCorners(), corners, k, distortion, r, t) || t[2] <= 0)
    return {};
  // A missing outer cell says nothing about the visibility of interior
  // intersections. The seed supplies indices only. Refine from this image
  // and retain the ordinary phase, spread and pose consistency gates.
  auto fit = Station(gray, k, distortion, board, cv::Affine3d(r, t), true);
  if (!fit || (board.pose.inv() * fit->camera.pose).translation()[2] <= 0)
    return {};
  return fit;
}

namespace
{
std::optional<StationFit> UpperRows(const cv::Mat& gray,
                                    const cv::Matx33d& k,
                                    const cv::Mat& distortion,
                                    const Estimate& board,
                                    int rows,
                                    bool boardConsensus)
{
  // A full-width detection fixes the column indices, even when the
  // mount moved by more than a cell since the last complete detection.
  std::vector<cv::Point2f> corners;
  if (!cv::findChessboardCornersSB(gray, {8, rows}, corners, cv::CALIB_CB_NORMALIZE_IMAGE))
    return {};
  if (corners[7].x < corners[0].x)
    std::reverse(corners.begin(), corners.end());
  if (corners[corners.size() - 8].y <= corners[0].y)
    return {};
  auto local = StationCorners();
  local.resize(corners.size());
  cv::Vec3d r, t;
  if (!cv::solvePnP(local, corners, k, distortion, r, t))
    return {};

  // Skipping two rows preserves checker phase. Require white paper
  // above all nine squares, including where another row would be dark.
  // Compare with the black cell in the same column of the top two rows.
  std::vector<cv::Point3d> samples;
  for (int x = 0; x < 9; ++x)
  {
    samples.emplace_back(.025 * (x - 4), .025 * 3.75, 0);
    samples.emplace_back(.025 * (x - 4), .025 * (3 - x % 2), 0);
  }
  std::vector<cv::Point2d> pixels;
  cv::projectPoints(samples, r, t, k, distortion, pixels);
  const cv::Rect bounds(0, 0, gray.cols, gray.rows);
  for (size_t i = 0; i < pixels.size(); i += 2)
  {
    const cv::Point paper(pixels[i]), dark(pixels[i + 1]);
    if (!bounds.contains(paper) || !bounds.contains(dark) ||
        gray.at<uint8_t>(paper) < gray.at<uint8_t>(dark) + 7)
      return {};
  }
  // The upper grid only supplies a search seed. Apply the usual phase,
  // inlier and reprojection checks to this exposure before publishing.
  return Station(gray, k, distortion, board, cv::Affine3d(r, t), boardConsensus);
}
} // namespace

std::optional<StationFit> StationUpperGrid(const cv::Mat& gray,
                                           const cv::Matx33d& k,
                                           const cv::Mat& distortion,
                                           const Estimate& board,
                                           bool boardConsensus)
{
  if (gray.type() != CV_8UC1 || gray.size() != cv::Size(640, 480))
    return {};
  // The detector can miss a four-row subpattern when a fifth row
  // is visible but the sixth is behind the car
  if (boardConsensus)
    if (auto fit = UpperRows(gray, k, distortion, board, 5, true))
      return fit;
  return UpperRows(gray, k, distortion, board, 4, boardConsensus);
}

namespace
{
// Compare the complete displacement field. Opposite shifts under roll,
// zoom or perspective can sum to zero. This small-motion test works in
// raw pixels and never supplies extrinsics. Large changes use PnP.
cv::Mat Movement(const Print& fixed, const Print& current, const cv::Mat& previous, int& steps)
{
  std::vector<cv::Point2d> a, b;
  for (size_t i = 0; i < current.xyz.size(); ++i)
  {
    const auto it = std::find(fixed.xyz.begin(), fixed.xyz.end(), current.xyz[i]);
    if (it != fixed.xyz.end())
    {
      a.push_back(fixed.uv[it - fixed.xyz.begin()]);
      b.push_back(current.uv[i]);
    }
  }
  // Minimum partial support and the detector's half-pixel noise floor.
  // Skip the robust solve entirely during a stationary interval.
  constexpr double noise = STATION_LIMIT / 4;
  if (a.size() < 12 || cv::norm(a, b) < noise * std::sqrt(a.size()))
    return {};
  cv::Mat mask;
  const auto h = cv::findHomography(a, b, cv::RANSAC, noise, mask, 64);
  if (h.empty() || cv::countNonZero(mask) < 12 || 2 * cv::countNonZero(mask) <= int(a.size()))
    return {};
  std::vector<cv::Point2d> inliers, observed, predicted, last;
  for (size_t j = 0; j < a.size(); ++j)
    if (mask.at<unsigned char>(int(j)))
    {
      inliers.push_back(a[j]);
      observed.push_back(b[j]);
    }
  // Require area comparable to the smallest 4 by 3 partial grid.
  // Its minor-axis RMS is 0.82 pitches, over 10 px even at half scale.
  cv::Mat covariance, mean;
  cv::calcCovarMatrix(cv::Mat(inliers).reshape(1), covariance, mean,
                      cv::COVAR_NORMAL | cv::COVAR_ROWS | cv::COVAR_SCALE);
  cv::Mat eigen;
  if (!cv::eigen(covariance, eigen) || eigen.at<double>(1) < 100.)
    return {};
  cv::perspectiveTransform(inliers, predicted, h);
  // Resolve a change above both the fixed floor and twice the observed
  // residual scatter. Compare successive fields on the same support.
  const double floor = noise * std::sqrt(inliers.size());
  if (cv::norm(inliers, predicted) < std::max(floor, 2 * cv::norm(observed, predicted)))
    return {};
  if (!previous.empty())
    cv::perspectiveTransform(inliers, last, previous);
  steps = !last.empty() && cv::norm(last, predicted) <= floor ? steps + 1 : 1;
  return h;
}
} // namespace

Estimate StationMount::Update(const StationFit& fit,
                              const cv::Matx33d& k,
                              const cv::Mat& distortion)
{
  // A few visible rows can constrain the print well yet swing the nearby
  // rails by many pixels. Test the fixed reference on observed corners
  // only. A majority outside the fit tolerance indicates a displacement.
  if (m_reference && (m_full || !fit.full))
  {
    const auto optical = m_reference->pose.inv();
    std::vector<cv::Point2d> predicted;
    cv::projectPoints(fit.support.xyz, optical.rvec(), optical.translation(), k, distortion,
                      predicted);
    size_t outside = 0;
    for (size_t i = 0; i < predicted.size(); ++i)
      if (cv::norm(predicted[i] - fit.support.uv[i]) > STATION_LIMIT)
        ++outside;
    m_change = Movement(m_pixels, fit.support, m_change, m_steps);
    if (m_change.empty())
      m_steps = 0;
    if (2 * outside <= predicted.size() && m_steps < 3)
    {
      // Keep the shared reference uncertainty. Include the current fit's
      // displacement about the held pose in T0, without accumulating it.
      auto held = *m_reference;
      held.covariance += Displacement(held, fit.camera);
      return held;
    }
  }
  // Prefer the first complete board to a partial acquisition, even when
  // the two projections agree on the visible rows
  m_pixels = fit.support;
  m_steps = 0;
  m_reference = fit.camera;
  m_full = fit.full;
  return fit.camera;
}

std::optional<Motion> Velocity::Update(int64_t stamp, const Estimate& sample)
{
  if (!m_history.empty() && stamp <= m_history.back().first)
    return {};
  // Never differentiate across a quarter-second loss of registration
  if (!m_history.empty() && stamp - m_history.back().first > 250000000)
    m_history.clear();
  m_history.emplace_back(stamp, sample);
  // Fit over 0.4 s of exposure time, requiring at least 3 observations
  while (stamp - m_history.front().first > 400000000 || m_history.size() > 32)
    m_history.pop_front();
  if (m_history.size() < 3 || stamp - m_history.front().first < 100000000)
    return {};
  double mean = 0;
  for (const auto& [time, pose] : m_history)
    mean += double(time - stamp) * 1e-9;
  mean /= m_history.size();
  Motion motion;
  // A stationary estimate reuses corners. Propagate matching survey and
  // lens columns jointly. Bound the remaining unknown time correlation by
  // (sum x)^2 <= N sum x^2 instead of assuming independent exposures.
  size_t columns = 0;
  for (const auto& entry : m_history)
    columns = std::max(columns, entry.second.shared.size());
  std::vector<Vector> shared(columns);
  double sum = 0;
  for (const auto& [time, pose] : m_history)
  {
    const double dt = double(time - stamp) * 1e-9 - mean;
    sum += dt * dt;
    cv::Vec3d p = pose.pose.translation() - sample.pose.translation();
    cv::Vec3d a = cv::Affine3d(pose.pose.rotation() * sample.pose.rotation().t()).rvec();
    motion.rate += Vector(p[0], p[1], p[2], a[0], a[1], a[2]) * dt;
    Cov residual = pose.covariance;
    for (size_t i = 0; i < pose.shared.size(); ++i)
    {
      shared[i] += pose.shared[i] * dt;
      residual -= pose.shared[i] * pose.shared[i].t();
    }
    motion.covariance += residual * (dt * dt);
  }
  if (columns)
    motion.covariance *= double(m_history.size());
  for (const auto& mode : shared)
    motion.covariance += mode * mode.t();
  motion.rate *= 1. / sum;
  motion.covariance *= 1. / (sum * sum);
  return motion;
}
} // namespace OASIS::LOCALIZATION
