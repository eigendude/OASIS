/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include <memory>
#include <string>

namespace OASIS::SPU
{
// An independent, unprivileged helper holds the driver's original
// interval. Either endpoint can restore on loss of the other.
class Lease
{
public:
  explicit Lease(std::string product);
  ~Lease();
  void Check(bool receiving);
  void Release();
  static int Watch(const char* product, const char* identity);

private:
  struct Session;
  std::unique_ptr<Session> m_session;
  std::string m_product;
  bool m_silent{};
};
} // namespace OASIS::SPU
