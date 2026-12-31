// Copyright (C) 2026 Garrett Brown
// SPDX-License-Identifier: Apache-2.0
// Freestanding ELF only. Keep compiler-generated bounded QR initialization
// private to this DSO. The normal build uses its platform's standard library.
extern "C" __attribute__((visibility("hidden"))) void* memset(void* p, int value, __SIZE_TYPE__ n)
{
  auto* bytes = static_cast<unsigned char*>(p);
  for (__SIZE_TYPE__ i = 0; i < n; ++i)
    bytes[i] = static_cast<unsigned char>(value);
  return p;
}
