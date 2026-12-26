/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "neural.hpp"

#include "search.hpp"

#include <algorithm>
#include <cmath>

namespace OASIS::CONES
{
template<size_t In, size_t Out>
bool NeuralModel::Dense<In, Out>::Load(std::istream& stream)
{
  // PyTorch serializes each row of the output-major weight matrix
  const auto next = [&](float& v)
  { return (stream >> v) && std::isfinite(v) && std::abs(v) <= 64; };
  for (size_t j = 0; j < Out; ++j)
    for (auto& row : weights)
      if (!next(row[j]))
        return false;
  return std::all_of(bias.begin(), bias.end(), next);
}

template<size_t In, size_t Out>
std::array<float, Out> NeuralModel::Dense<In, Out>::operator()(const std::array<float, In>& x) const
{
  auto y = bias;
  for (size_t i = 0; i < In; ++i)
    for (size_t j = 0; j < Out; ++j)
      y[j] += x[i] * weights[i][j];
  // Every hidden layer uses ReLU. The single logit is signed.
  if constexpr (Out != 1)
    for (auto& a : y)
      a = std::max(0.f, a);
  return y;
}

std::optional<NeuralModel> NeuralModel::Load(std::istream& stream)
{
  NeuralModel net;
  std::string format;
  if (!(stream >> format >> net.m_id) || format != "OASIS-CONE-1" ||
      !net.m_id.starts_with("minicone-v1-") || net.m_id.size() != 28 ||
      net.m_id.find_first_not_of("0123456789abcdef", 12) != std::string::npos ||
      !net.m_input.Load(stream) || !net.m_embedding.Load(stream) || !net.m_fusion.Load(stream) ||
      !net.m_output.Load(stream) || !(stream >> std::ws).eof())
    return {};
  return net;
}

std::array<float, 8> NeuralModel::Encode(const Patch& patch) const
{
  // Divide each centred channel by its RMS with an eight-count noise
  // floor. This limits gain on nearly black pixels during a colour cycle.
  std::array<float, 231> x;
  for (size_t c = 0; c < 3; ++c)
  {
    int sum = 0, squares = 0;
    for (size_t i = c; i < x.size(); i += 3)
    {
      sum += patch[i];
      squares += patch[i] * patch[i];
    }
    const float mean = sum / 77.f;
    const float scale = 1.f / std::sqrt(squares / 77.f - mean * mean + 64.f);
    for (size_t i = c; i < x.size(); i += 3)
      x[i] = (patch[i] - mean) * scale;
  }
  return m_embedding(m_input(x));
}

std::optional<float> NeuralModel::Score(std::span<const Observation> views) const
{
  if (views.empty() || views.size() > 3)
    return {};
  // The set head sees the mean and maximum across distinct cameras
  std::array<float, 16> pooled{};
  for (size_t j = 0; j < views.size(); ++j)
  {
    for (size_t k = 0; k < j; ++k)
      if (views[k].source.camera == views[j].source.camera)
        return {};
    for (size_t i = 0; i < 8; ++i)
    {
      const auto x = views[j].features[i];
      if (!(x >= 0 && std::isfinite(x)))
        return {};
      pooled[i] += x;
      pooled[i + 8] = std::max(pooled[i + 8], x);
    }
  }
  for (size_t i = 0; i < 8; ++i)
    pooled[i] /= views.size();
  const auto logit = m_output(m_fusion(pooled))[0];
  if (!std::isfinite(logit))
    return {};
  return logit;
}

std::vector<Observation> NeuralModel::Propose(const cv::Mat& image,
                                              const Exposure& s,
                                              std::span<const cv::Affine3d> desks) const
{
  if (image.empty() || image.type() != CV_8UC3 || !Valid(s) || s.pose.translation()[2] <= HEIGHT)
    return {};
  std::vector<Observation> peaks;
  Observation v;
  v.source = s;
  // Conditional footprint model with extra latitude for foot truncation.
  // Axis scales 1.5 and 2.5 px are assumptions pending a surveyed holdout.
  v.noise = {2.25, 0, 0, 6.25};
  Scan(image, s, desks,
       [&](int x, int y, double h, double lean)
       {
         Patch patch;
         if (!Sample(image, x, y, h, lean, patch))
           return;
         v.features = Encode(patch);
         const auto score = Score({&v, 1});
         // Retain weak proposals down to the binary decision boundary.
         // The higher final threshold applies only after world association.
         if (!score || *score < 0)
           return;
         v.base = {double(x), double(y)};
         v.height = h;
         v.score = *score;
         peaks.push_back(v);
       });
  std::sort(peaks.begin(), peaks.end(),
            [](const auto& a, const auto& b) { return a.score > b.score; });
  std::vector<Observation> result;
  for (const auto& p : peaks)
  {
    // Use the same base diameter and foreshortening as the tracker
    if (std::none_of(result.begin(), result.end(),
                     [&](const auto& q)
                     {
                       const auto d = p.base - q.base;
                       return std::hypot(d.x, .65 * d.y) < .54 * p.height;
                     }))
      result.push_back(p);
    // Bound association cost and transport during false-positive bursts
    if (result.size() >= 48)
      break;
  }
  return result;
}
} // namespace OASIS::CONES
