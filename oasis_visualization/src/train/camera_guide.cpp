/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "camera_guide.hpp"

#include "guide_shadows.hpp"
#include "raster_bands.hpp"

#include <opencv2/calib3d.hpp>

namespace OASIS::TRAIN
{
namespace
{
using V = cv::Vec3d;

// Clockwise pixel centres. The following edge owns each final corner.
std::vector<cv::Point2d> Perimeter(cv::Size grid, int steps)
{
  const double right = grid.width - 1, bottom = grid.height - 1;
  const cv::Point2d corners[]{{0, 0}, {right, 0}, {right, bottom}, {0, bottom}};
  std::vector<cv::Point2d> pixels;
  pixels.reserve(4 * steps);
  for (int edge = 0; edge < 4; ++edge)
    for (int i = 0; i < steps; ++i)
      pixels.push_back(corners[edge] +
                       (corners[(edge + 1) % 4] - corners[edge]) * (double(i) / steps));
  return pixels;
}

// Keep the T0 distances to W0 and W1 alongside the homogeneous
// destination pixel. Both interpolate linearly before perspective division.
struct Vertex
{
  V pixel;
  cv::Vec2d distance;

  bool Inside() const { return distance[0] >= 0 && distance[1] >= 0; }
};

// Use the same endpoint order on both sides of a shared triangle edge
Vertex AtWall(const Vertex& a, const Vertex& b, int wall)
{
  const auto& inside = a.distance[wall] >= 0 ? a : b;
  const auto& outside = a.distance[wall] >= 0 ? b : a;
  const double d = inside.distance[wall];
  const double t = d / (d - outside.distance[wall]);
  Vertex hit{inside.pixel + (outside.pixel - inside.pixel) * t,
             inside.distance + (outside.distance - inside.distance) * t};
  hit.distance[wall] = 0.;
  return hit;
}

// An original triangle gains at most one vertex per room plane
using Polygon = std::array<Vertex, 5>;
using Segment = std::array<Vertex, 2>;

int ClipWall(std::span<const Vertex> face, int wall, Polygon& result)
{
  int n = 0;
  const Vertex* last = &face.back();
  for (const auto& v : face)
  {
    if ((last->distance[wall] < 0) != (v.distance[wall] < 0))
      result[n++] = AtWall(*last, v, wall);
    if (v.distance[wall] >= 0)
      result[n++] = v;
    last = &v;
  }
  return n;
}

// The transparent viewing volume changes the tint only. Leave existing
// occluder depths and the boxcar surface bit available to later passes.
void Tint(uint64_t& pixel, double alpha, const V& color)
{
  if (pixel & KEEP_INK)
    return;
  pixel = (pixel & ~uint64_t{0xffffff}) | Pack(Color(pixel) * (1 - alpha) + color * alpha);
}

} // namespace

CameraGuide::CameraGuide(cv::Size grid, const cv::Matx33d& rectified, cv::Vec4d w1Plane)
  : m_grid(grid), m_rectified(rectified), m_w1(w1Plane)
{
  for (int row = 0; row < ROWS - 1; ++row)
    for (int col = 0; col < COLS - 1; ++col)
    {
      const int i = row * COLS + col;
      m_faces.emplace_back(i, i + 1, i + COLS);
      m_faces.emplace_back(i + 1, i + COLS + 1, i + COLS);
    }
  m_corners = {0, COLS - 1, ROWS * COLS - 1, (ROWS - 1) * COLS};
  const int stride[]{1, COLS, -1, -COLS};
  for (int edge = 0; edge < 4; ++edge)
    for (int i = m_corners[edge]; i != m_corners[(edge + 1) % 4]; i += stride[edge])
      m_rim.push_back(i);
  // Rectified pinhole until the first native CameraInfo arrives
  SetDistortion(PlumbBob{});
}

std::optional<CameraGuide> CameraGuide::Raw(cv::Size grid, const Lens& native, cv::Vec4d w1Plane)
{
  const auto& k = native.k;
  if (grid.width < 2 || grid.height < 2 || !cv::checkRange(k) || !cv::checkRange(native.d) ||
      k(0, 0) <= 0 || k(1, 1) <= 0 || k(0, 2) <= 0 || k(0, 2) >= grid.width - 1 || k(1, 2) <= 0 ||
      k(1, 2) >= grid.height - 1)
    return {};
  // At most 20 pixels per interval on the raw Station grid
  constexpr int steps = 32;
  constexpr int count = 4 * steps;
  const auto pixels = Perimeter(grid, steps);

  // Invert the raw plumb-bob mapping to the 0.05 px reprojection budget.
  // Stop once normalized iteration reaches double precision or 40 steps.
  std::vector<cv::Point2d> rays;
  cv::undistortPoints(pixels, rays, k, native.d, cv::noArray(), cv::noArray(),
                      {cv::TermCriteria::COUNT | cv::TermCriteria::EPS, 40, 1e-13});
  CameraGuide guide;
  guide.m_w1 = w1Plane;
  guide.m_points.emplace_back(0., 0., RANGE);
  const Lens normalized{cv::Matx33d::eye(), native.d};
  // Subdivide the principal-ray fan to resolve interior curvature. Keep
  // both the optical centre sample and the entire raw rim at 0.50 m Z.
  constexpr int rings = 4;
  for (int ring = 1; ring <= rings; ++ring)
  {
    const double t = double(ring) / rings;
    const int start = int(guide.m_points.size());
    for (int i = 0; i < count; ++i)
    {
      const auto& p = rays[i];
      const V ray(p.x, p.y, 1.);
      if (!(cv::norm(native.Project(ray) - pixels[i]) < .05))
        return {};
      // Remove the linear trend from the axis to the calibrated perimeter.
      // Only nonlinear radial magnification bends the intermediate rings.
      auto scale = [&](const cv::Point2d& q)
      { return q.dot(normalized.Project({q.x, q.y, 1.})) / q.dot(q); };
      const double z = ring == rings ? RANGE : RANGE * scale(t * p) / std::lerp(1., scale(p), t);
      if (!(z > 0.) || !std::isfinite(z))
        return {};
      guide.m_points.emplace_back(t * p.x * z, t * p.y * z, z);
      const int a = start + i, b = start + (i + 1) % count;
      if (ring == 1)
        guide.m_faces.emplace_back(0, a, b);
      else
      {
        guide.m_faces.emplace_back(a - count, a, b);
        guide.m_faces.emplace_back(a - count, b, b - count);
      }
      if (ring == rings)
      {
        guide.m_rim.push_back(a);
        if (i % steps == 0)
          guide.m_corners[i / steps] = a;
      }
    }
  }
  guide.UpdateBounds();
  return guide;
}

std::optional<CameraGuide> CameraGuide::Wide(cv::Size grid,
                                             const FisheyeLens& native,
                                             cv::Vec4d w1Plane)
{
  const auto& [k, d, r] = native;
  if (!cv::checkRange(k) || !cv::checkRange(d) || !cv::checkRange(r) || k(0, 0) <= 0 ||
      k(1, 1) <= 0 || k(0, 2) <= 0 || k(0, 2) >= grid.width - 1 || k(1, 2) <= 0 ||
      k(1, 2) >= grid.height - 1 || k(2, 2) != 1 || k(0, 1) != 0 || k(1, 0) != 0 || k(2, 0) != 0 ||
      k(2, 1) != 0 || cv::norm(r.t() * r - cv::Matx33d::eye()) > 1e-6 || cv::determinant(r) < 0)
    return {};

  // 64 samples per raw HD edge. The Full canvas includes padding.
  constexpr int steps = 64;
  constexpr int count = 4 * steps;
  const auto pixels = Perimeter(grid, steps);
  std::vector<cv::Point2d> rays, check;
  // Use the same convergence limits as the Full rectifier
  cv::fisheye::undistortPoints(pixels, rays, k, d, cv::noArray(), cv::noArray(),
                               {cv::TermCriteria::COUNT | cv::TermCriteria::EPS, 50, 1e-10});
  cv::fisheye::distortPoints(rays, check, k, d);

  CameraGuide guide;
  guide.m_w1 = w1Plane;
  guide.m_points.emplace_back(0., 0., RANGE);
  for (int i = 0; i < count; ++i)
  {
    // A failed inverse may be finite. Require a round trip within one
    // interpolation table step on the original raw sensor grid.
    if (!(cv::norm(check[i] - pixels[i]) < 1. / 32.))
      return {};
    const V v = r * V(rays[i].x, rays[i].y, 1.);
    if (!(v[2] > 0))
      return {};
    const V p(v[0] * RANGE / v[2], v[1] * RANGE / v[2], RANGE);
    if (!cv::checkRange(p))
      return {};
    guide.m_points.push_back(p);
    guide.m_rim.push_back(i + 1);
    if (i % steps == 0)
      guide.m_corners[i / steps] = i + 1;
  }
  for (int i = 0; i < count; ++i)
  {
    const int next = (i + 1) % count;
    // Reject folded fans and rectifications that exclude the optical axis
    if (!(guide.Rim(i).cross(guide.Rim(next))[2] > 0))
      return {};
    guide.m_faces.emplace_back(0, i + 1, next + 1);
  }
  guide.UpdateBounds();
  return guide;
}

void CameraGuide::UpdateBounds()
{
  // An undistorted border can extend past every corner. Enclose every
  // normalized sample at the maximum depth before clipping the cone.
  V low{}, high{};
  for (const auto& p : m_points)
  {
    high[2] = std::max(high[2], p[2]);
    for (int i : {0, 1})
    {
      low[i] = std::min(low[i], p[i] / p[2]);
      high[i] = std::max(high[i], p[i] / p[2]);
    }
  }
  int i = 0;
  for (double x : {low[0], high[0]})
    for (double y : {low[1], high[1]})
      m_bounds[i++] = V(x, y, 1.) * high[2];
}

bool CameraGuide::SetDistortion(const PlumbBob& distortion)
{
  if (m_grid.empty())
    return false;
  if (m_distortion == distortion)
    return true;

  // Interpolate pixel centres on either side of the principal point.
  // Keep every sample on its rectified ray, including the four corners.
  auto offset = [](int i, int count, double centre, int pixels)
  {
    const int mid = count / 2;
    return (i - mid) * (i < mid ? centre : pixels - 1 - centre) / mid;
  };
  std::vector<cv::Point2d> rays;
  rays.reserve(ROWS * COLS);
  for (int row = 0; row < ROWS; ++row)
    for (int col = 0; col < COLS; ++col)
      rays.emplace_back(offset(col, COLS, m_rectified(0, 2), m_grid.width) / m_rectified(0, 0),
                        offset(row, ROWS, m_rectified(1, 2), m_grid.height) / m_rectified(1, 1));

  const Lens native{cv::Matx33d::eye(), distortion};
  // A lens map specifies angle, not distance. Choose the Z whose transverse
  // coordinates best fit the native projection while preserving direction.
  // This is radial magnification, with a unit limit at the optical axis.
  std::vector<V> points(rays.size());
  for (size_t i = 0; i < rays.size(); ++i)
  {
    const auto& p = rays[i];
    const double rr = p.dot(p);
    const double scale = rr > 0 ? p.dot(native.Project({p.x, p.y, 1.})) / rr : 1.;
    const double z = RANGE * scale;
    if (!(z > 0.) || !std::isfinite(z))
      return false;
    points[i] = V(p.x, p.y, 1.) * z;
  }
  m_points = std::move(points);
  m_distortion = distortion;
  UpdateBounds();
  return true;
}

double CameraGuide::NearestZ(const cv::Affine3d& camera) const
{
  double z = camera.translation()[2];
  for (const auto& p : m_points)
    z = std::min(z, (camera * p)[2]);
  return z;
}

cv::Rect CameraGuide::Bounds(cv::Size size, const cv::Affine3d& camera, const Lens& lens) const
{
  std::array<cv::Vec3f, 5> box;
  for (size_t i = 0; i < box.size(); ++i)
    box[i] = lens.k * (camera * m_bounds[i]);
  return ProjectedBounds(size, box);
}

void CameraGuide::Draw(cv::Size size,
                       const cv::Affine3d& view,
                       const cv::Affine3d& optical,
                       const Lens& lens,
                       std::span<uint64_t> pixels,
                       const V& bgr,
                       double visibility,
                       const GuideOccluders& desks) const
{
  if (visibility <= 0.)
    return;
  const auto camera = view * optical;
  const auto bounds = Bounds(size, camera, lens);
  if (bounds.empty())
    return;
  auto k = lens.k;
  k(0, 2) -= bounds.x;
  k(1, 2) -= bounds.y;
  const auto rotation = k * camera.rotation();
  const auto center = optical.translation();
  const V normal(m_w1[0], m_w1[1], m_w1[2]);
  const Vertex apex{k * camera.translation(), {center[1], normal.dot(center) + m_w1[3]}};
  const auto axes = optical.rotation().t();
  const V w0 = axes * V(0, 1, 0), w1 = axes * normal;
  // The four far corners bound the angular range. The apex lies on
  // every shadow plane through the origin and cannot reject a face.
  const GuideShadows shadows(desks, optical, std::span(m_bounds).first<4>());
  auto project = [&](const V& q)
  { return Vertex{rotation * q + apex.pixel, apex.distance + cv::Vec2d(w0.dot(q), w1.dot(q))}; };
  std::vector<Vertex> p(m_points.size());
  std::transform(m_points.begin(), m_points.end(), p.begin(), project);

  // Accumulate all faces into one depth tile for a single tint per pixel.
  // Near clipping can add a sixth vertex to a twice-clipped triangle.
  RasterBands<6> bands(bounds.size(), m_faces.size() + m_rim.size());
  auto fill = [&](std::span<const Vertex> polygon)
  {
    if (polygon.size() < 3)
      return;
    cv::Vec3f face[5], projected[6];
    for (size_t i = 0; i < polygon.size(); ++i)
      face[i] = polygon[i].pixel;
    const int count = ClipNear({face, polygon.size()}, projected);
    if (count >= 3)
      bands.Add(projected, count);
  };
  std::vector<Segment> contour;
  auto triangle =
      [&](const Vertex& a, const Vertex& b, const Vertex& c, bool cap, bool outline = true)
  {
    const Vertex face[]{a, b, c};
    if (a.Inside() && b.Inside() && c.Inside() && (!cap || apex.Inside()))
    {
      fill(face);
      return;
    }
    Polygon first, second;
    const int n = ClipWall(face, 0, first);
    if (n >= 3)
    {
      const int m = ClipWall(std::span(first).first(n), 1, second);
      fill(std::span(second).first(m));
    }

    // A cap triangle and the apex form a tetrahedron. Its section on
    // each wall is a triangle or quad. Clip that section to the other
    // half-space too, so neither closure extends past the room corner.
    for (int wall : {0, 1})
    {
      if (a.distance[wall] >= 0 && b.distance[wall] >= 0 && c.distance[wall] >= 0 &&
          (!cap || apex.distance[wall] >= 0))
        continue;
      Segment cut;
      int nc = 0, nw = 0;
      const Vertex* last = &c;
      for (const auto& v : face)
      {
        if ((last->distance[wall] < 0) != (v.distance[wall] < 0))
        {
          cut[nc++] = AtWall(*last, v, wall);
          if (cap)
            first[nw++] = cut[nc - 1];
        }
        if (cap && ((v.distance[wall] < 0) != (apex.distance[wall] < 0)))
          first[nw++] = AtWall(apex, v, wall);
        last = &v;
      }
      if (outline && nc == 2)
        contour.push_back(cut);
      if (nw >= 3)
      {
        const int m = ClipWall(std::span(first).first(nw), 1 - wall, second);
        fill(std::span(second).first(m));
      }
    }
  };
  for (const auto& f : m_faces)
  {
    const V face[]{m_points[f[0]], m_points[f[1]], m_points[f[2]]};
    const auto patches = shadows.Cut(face);
    if (patches.empty())
      triangle(p[f[0]], p[f[1]], p[f[2]], true);
    for (const auto& patch : patches)
    {
      // Only a depth jump at a silhouette needs a side. At such an edge
      // the farther patch shares a ray with a nearer endpoint. Close it
      // back to the apex without outlining any internal seams.
      const auto first = project(patch.front());
      auto last = project(patch.back());
      bool cut = patches.size() > 1 && shadows.Endpoint(patch.back()) != patch.back();
      for (size_t i = 0; i < patch.size(); ++i)
      {
        const auto v = project(patch[i]);
        if (i >= 2)
          triangle(first, last, v, true);
        const bool next = patches.size() > 1 && shadows.Endpoint(patch[i]) != patch[i];
        if (cut || next)
          triangle(last, v, apex, false, false);
        cut = next;
        last = v;
      }
    }
  }

  std::vector<Segment> rim;
  int lastIndex = m_rim.back();
  for (int i : m_rim)
  {
    const V segment[]{m_points[lastIndex], m_points[i]};
    const auto pieces = shadows.Cut(segment);
    if (pieces.empty())
      rim.push_back({p[lastIndex], p[i]});
    for (const auto& piece : pieces)
      rim.push_back({project(piece.front()), project(piece.back())});
    lastIndex = i;
  }
  for (const auto& segment : rim)
    triangle(segment[0], segment[1], apex, false);

  // Reproject the full mesh from the destination eye. Source paint can
  // miss the backs of desks in an orbit or be absent on a raw HUD.
  cv::Mat inverse;
  if (desks.mesh)
  {
    inverse = cv::Mat::zeros(bounds.size(), CV_32F);
    desks.mesh->Rasterize(inverse, view, Lens{k}, desks.poses);
  }
  auto visible = [&](int x, int y, float z, uint64_t dst)
  { return z > Depth(dst) && (inverse.empty() || z > inverse.at<float>(y, x)); };
  auto pixel = [&](int x, int y) -> uint64_t&
  { return pixels[(bounds.y + y) * size.width + bounds.x + x]; };
  cv::Mat faces(bounds.size(), CV_32F);
  // The fill has a single opacity. Generate channel tables with the
  // same double arithmetic, saturation and rounding as edge tinting.
  std::array<std::array<uint32_t, 256>, 3> tint;
  for (int i = 0; i < 256; ++i)
  {
    uint64_t sample = i * 0x010101;
    Tint(sample, .068 * visibility, bgr);
    for (int k = 0; k < 3; ++k)
      tint[k][i] = sample & (255u << (8 * k));
  }
  // Low fill opacity keeps room detail legible through the volume
  auto blend = [&](const cv::Range& rows)
  {
    for (int y = rows.start; y < rows.end; ++y)
      for (int x = 0; x < bounds.width; ++x)
        if (visible(x, y, faces.at<float>(y, x), pixel(x, y)))
        {
          auto& dst = pixel(x, y);
          if (!(dst & KEEP_INK))
            dst = (dst & ~uint64_t{0xffffff}) | tint[0][dst & 255] | tint[1][(dst >> 8) & 255] |
                  tint[2][(dst >> 16) & 255];
        }
  };
  bands.Draw(faces, nullptr, blend);

  // A one-pixel antialiased stroke. Interpolate inverse optical Z along
  // the major screen axis to depth-test each sample against the room.
  auto edge = [&](cv::Vec3f a, cv::Vec3f b, double opacity)
  {
    // Clip only real edges. The cut through a face is not a guide ray.
    if (a[2] < NEAR_PLANE && b[2] < NEAR_PLANE)
      return;
    if (a[2] < NEAR_PLANE)
      a = AtNearPlane(a, b);
    if (b[2] < NEAR_PLANE)
      b = AtNearPlane(b, a);
    a = ProjectPixel(a);
    b = ProjectPixel(b);
    const bool steep = std::abs(b[1] - a[1]) > std::abs(b[0] - a[0]);
    if (steep)
    {
      std::swap(a[0], a[1]);
      std::swap(b[0], b[1]);
    }
    if (b[0] < a[0])
      std::swap(a, b);
    if (b[0] - a[0] < .5f)
      return;
    const auto step = (b - a) / (b[0] - a[0]);
    const int last = std::min(steep ? bounds.height : bounds.width, cvRound(b[0]) + 1);
    for (int u = std::max(0, cvRound(a[0])); u < last; ++u)
    {
      const auto q = a + step * (u - a[0]);
      for (int v = cvFloor(q[1]); v <= cvFloor(q[1]) + 1; ++v)
      {
        if (v < 0 || v >= (steep ? bounds.width : bounds.height))
          continue;
        auto& dst = steep ? pixel(v, u) : pixel(u, v);
        if (visible(steep ? v : u, steep ? u : v, q[2], dst))
          Tint(dst, visibility * opacity * (1. - std::abs(q[1] - v)), bgr);
      }
    }
  };
  auto stroke = [&](Vertex a, Vertex b, double opacity)
  {
    for (int wall : {0, 1})
    {
      if (a.distance[wall] < 0 && b.distance[wall] < 0)
        return;
      if (a.distance[wall] < 0)
        a = AtWall(a, b, wall);
      else if (b.distance[wall] < 0)
        b = AtWall(a, b, wall);
    }
    edge(a.pixel, b.pixel, opacity);
  };
  for (int i : m_corners)
    stroke(project(shadows.Endpoint(m_points[i])), apex, .64);
  for (const auto& segment : rim)
    stroke(segment[0], segment[1], .92);
  for (const auto& segment : contour)
    stroke(segment[0], segment[1], .92);
}

} // namespace OASIS::TRAIN
