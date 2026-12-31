// Copyright (C) 2026 Garrett Brown
// SPDX-License-Identifier: Apache-2.0
#pragma once

// Flat C ABI shared by a linked reader and the standalone archive harness.
// Single producer, single consumer. Only the consumer releases active work.
using Tick = __INT64_TYPE__;
using Byte = unsigned char;

extern "C"
{
  // Allocate once at startup, at least 8-byte aligned. Storage is caller-owned.
  Tick station_mail_size();
  void station_mail_init(void* storage);
  // Stage while the caller still owns the packed plane. Return payload bytes
  // copied or zero on overload, invalid mode or retirement. No allocation.
  // Mode 1 copies the travel ROI, 2 the frozen monitor bands, 3 both.
  // first_row is the top edge of the calibrated 96-row travel patch.
  int station_stage(void* storage,
                    const void* image,
                    const void* record,
                    int mode,
                    int first_row,
                    Tick expires_mono_ns);
  // Opt-in combined mode with the 128 x 12 luma supplement at (512,448)
  // for two held sleeper tips. Use a separate binding for this layout.
  int station_stage_tips(
      void* storage, const void* image, const void* record, int first_row, Tick expires_mono_ns);
  // Publish only after releasing the ring slot. A true result needs one
  // nonblocking wake. Retire on failed wake and close the producer descriptor.
  bool station_publish(void* storage);
  // Returns a private packed image followed by the exact 512-byte record.
  // Only the selected apertures are populated. Valid until station_release.
  const Byte* station_take(void* storage);
  // Check just before delivery and at the receive boundary. Expiry is exclusive.
  bool station_current(void* storage, Tick now_mono_ns);
  void station_release(void* storage);
  // Invalidate in-flight work, separately from retiring the whole binding.
  void station_gap(void* storage);
  void station_retire(void* storage);
}
