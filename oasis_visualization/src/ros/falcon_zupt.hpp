/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include <geometry_msgs/msg/twist_with_covariance_stamped.hpp>

namespace OASIS::TRAIN
{
// ZuptDetectorNode publishes a zero twist even in motion. Only the
// stamped measurement carries both the decision and its sample time.
inline bool FalconStationary(const geometry_msgs::msg::TwistWithCovarianceStamped& msg)
{
  const auto& v = msg.twist.twist;
  if (msg.header.frame_id != "imu_link" || v.linear.x != 0 || v.linear.y != 0 || v.linear.z != 0 ||
      v.angular.x != 0 || v.angular.y != 0 || v.angular.z != 0)
    return false;

  // Falcon's configured stationary sigmas are 0.06 m/s and 0.06 rad/s.
  // Moving variances are 1e6 on all six axes. Reject unknown covariance.
  constexpr double variance = .06 * .06;
  for (size_t i = 0; i < msg.twist.covariance.size(); ++i)
  {
    const double value = msg.twist.covariance[i];
    if (i % 7 == 0 ? !(value > 0 && value <= variance) : value != 0)
      return false;
  }
  return true;
}
} // namespace OASIS::TRAIN
