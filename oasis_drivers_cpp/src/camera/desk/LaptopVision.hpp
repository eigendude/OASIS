/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include "localization/LaptopWindow.hpp"

#include <memory>

#include <rclcpp/rclcpp.hpp>

namespace OASIS::Laptop
{
// Latest-only native luma worker. The driver consumes each visual
// observation exactly once, separately from the room camera owner.
class Vision
{
public:
  Vision(rclcpp::Node& node, const std::string& survey);
  ~Vision();
  struct Result
  {
    Stamp stamp{}; // Exposure in Unix ns, including explicit loss
    std::optional<Observation> fix; // Empty withdraws visual support
    int count{}; // Decoded markers, before survey matching
    Stamp arrival{}, detected{}, complete{}; // Local stage finish times, Unix ns
  };
  std::optional<Result> Take();

private:
  struct Worker;
  std::unique_ptr<Worker> m_worker;
};
} // namespace OASIS::Laptop
