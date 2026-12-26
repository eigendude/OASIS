/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include <cstddef>
#include <span>
#include <vector>

namespace OASIS::WORLD
{
// A hypothesis consumes each of its distinct resources once. Resources
// can be observation indices or prior landmark indices in a disjoint range.
struct Offer
{
  std::vector<size_t> resources; // Nonempty, distinct, zero-based
  double utility{}; // Finite improvement over leaving resources unassigned
};

struct Choice
{
  size_t index{}; // Selected offer in the input array
  double margin{}; // Guaranteed lower bound on loss if this offer is forbidden
  double upper{}; // Upper bound on the same loss
  std::vector<size_t> alternative; // Best known replacement in this component
};

struct Packing
{
  std::vector<Choice> choices; // Mutually exclusive selected offers
  size_t components{}, visits{}; // Connected sets and branch nodes evaluated
  double utility{}, gap{}; // Feasible sum and remaining optimality gap bound
};

// Bound both optimization and counterfactuals by node visits. A zero
// budget returns a greedy feasible solution with an admissible bound.
Packing Pack(std::span<const Offer> offers, size_t budget);
} // namespace OASIS::WORLD
