/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include "cones.hpp"
#include "patch.hpp"

#include <istream>

namespace OASIS::CONES
{
// One shared encoder for every eye. Fusion runs on the unique supporting
// views of a T0 hypothesis, including singletons on the support plane.
class NeuralModel
{
public:
  static std::optional<NeuralModel> Load(std::istream& input);
  const std::string& Id() const { return m_id; }
  std::array<float, 8> Encode(const Patch& patch) const;
  std::optional<float> Score(std::span<const Observation> views) const;
  std::vector<Observation> Propose(const cv::Mat& image,
                                   const Exposure& source,
                                   std::span<const cv::Affine3d> desks) const;

private:
  NeuralModel() = default;

  template<size_t In, size_t Out>
  struct Dense
  {
    // Input-major layout for contiguous accumulation over output channels
    std::array<std::array<float, Out>, In> weights;
    std::array<float, Out> bias;
    bool Load(std::istream& stream);
    std::array<float, Out> operator()(const std::array<float, In>& input) const;
  };

  std::string m_id;
  Dense<231, 24> m_input;
  Dense<24, 8> m_embedding;
  Dense<16, 8> m_fusion;
  Dense<8, 1> m_output;
};
} // namespace OASIS::CONES
