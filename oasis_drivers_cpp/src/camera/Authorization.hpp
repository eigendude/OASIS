/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include <atomic>
#include <functional>
#include <memory>
#include <stdexcept>

namespace OASIS::Camera
{
// Capture permission as reported by the platform
enum class Permission
{
  // No user decision yet
  Undetermined,
  // Capture may start
  Authorized,
  // User disabled camera access
  Denied,
  // Camera use is restricted by policy
  Restricted
};

// The system may invoke completion after the node has shut down
class Authorization
{
public:
  using Completion = std::function<void()>;
  bool Ready(const std::function<Permission()>& query,
             const std::function<void(Completion)>& request)
  {
    if (m_pending && !m_pending->load())
      return false;
    switch (query())
    {
      case Permission::Authorized:
        return true;
      case Permission::Denied:
        throw std::invalid_argument(
            "Camera permission denied. Enable the responsible application in System Settings > "
            "Privacy & Security > Camera and relaunch.");
      case Permission::Restricted:
        throw std::invalid_argument("Camera access restricted by macOS policy");
      case Permission::Undetermined:
        if (!m_pending)
        {
          m_pending = std::make_shared<std::atomic<bool>>(false);
          request([done = m_pending] { done->store(true); });
        }
        return false;
    }
    throw std::logic_error("Unknown authorization state");
  }

private:
  std::shared_ptr<std::atomic<bool>> m_pending;
};
} // namespace OASIS::Camera
