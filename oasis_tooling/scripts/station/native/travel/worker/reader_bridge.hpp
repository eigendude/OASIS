// Copyright (C) 2026 Garrett Brown
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "../../reader.hpp"
#include "attachment.hpp"

namespace station::optional
{
// Opt-in only. The binder supplies the row for the checked optical pin,
// and maps source expiry into the same local monotonic domain as now().
// Zero expiry withdraws the frame. No implicit clock-domain conversion.
struct Binding
{
  Attachment& sink;
  int firstRow;
  ::Tick (*expiry)(const Exposure&) noexcept;
};

template<class Reader, class Slot>
void submit(Reader& reader, Slot& slot, ::Tick notice, const Ring* ring, Binding& binding)
{
  reader.process(slot.image, notice, ring,
                 [&](const Image& im, const Record& r) noexcept
                 {
                   const auto& e = im.e;
                   const bool valid = binding.expiry && !r.send_error && e.version == 1 &&
                                      e.cols == 640 && e.rows == 480 &&
                                      e.format == int(Format::Bt601Full) && e.sensor_ns > 0 &&
                                      e.header_ns > 0 && e.exposure_us > 0;
                   binding.sink.stage(&im, &r, 3, binding.firstRow, valid ? binding.expiry(e) : 0);
                 });
  slot.state = 0;
  binding.sink.released();
}
} // namespace station::optional
