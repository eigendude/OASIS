// Copyright (C) 2027 Garrett Brown
// SPDX-License-Identifier: Apache-2.0
#include "tap_proof.hpp"

#include <cerrno>
#include <cstdlib>
#include <memory>
#include <thread>
#include <vector>

using namespace station;

static void require(bool ok)
{
  if (!ok)
    std::abort();
}

int main()
{
  auto proof = std::make_unique<CopyProof>();
  auto ring = std::make_unique<Ring>();
  CopyDiagnostics classifier;
  ring->generation = 77;
  proof->identify(77, getpid(), 1, 2);
  Exposure e{};
  e.sequence = e.request = 20;
  auto copy = [&](int error)
  {
    auto r = classifier.copy(*ring, e, nullptr, [=](bool begin) { return begin ? error : EIO; });
    proof->record(e, r);
    return r;
  };
  require(copy(0).faults == 15);
  auto& first = proof->firstFailure;
  require(first.ordinal == 1 && first.input.request == 20 && first.faults == 15);
  e.format = int(Format::Bt601Full);
  e.sensor_ns = e.exposure_us = 1;
  ++e.sequence;
  ++e.request;
  // The old worker can see RequestComplete before its callback.
  require(copy(0).has(CopyFault::MissingCompletion));
  require(proof->attempts[1].faults == 2 && proof->attempts[1].input.complete_ns == 0);
  e.complete_ns = ns();
  require(copy(EBADF).has(CopyFault::DmaStart));
  require(proof->attempts[2].sync_errno == EBADF);
  require(copy(0).has(CopyFault::InvalidPlanes));
  require((proof->attempts[3].faults & (1 << unsigned(CopyFault::DmaEnd))) != 0);
  for (auto& slot : ring->slots)
    slot.state.store(3);
  require(copy(0).dropped && proof->attempts[4].dropped && !proof->attempts[4].faults);
  require(ring->dropped == 1 && ring->failed == 4);
  constexpr int64_t count = CopyProof::capacity;
  auto fill = [&](int64_t i)
  {
    for (; i <= count + 5; i += 2)
    {
      Exposure input{};
      input.sequence = i + 19;
      proof->record(input, CopyResult{77, i, input.sequence});
    }
  };
  std::thread t(fill, 6);
  fill(7);
  t.join();
  require(proof->conflicts == 0 && first.ordinal == 1 && first.faults == 15);
  for (int64_t i = 6; i <= count + 5; ++i)
  {
    const auto& row = proof->attempts[(i - 1) % count];
    require(row.ordinal == i && row.input.sequence == i + 19 && row.recorded_ns > 0);
  }
  proof->record(e, CopyResult{77, 2, e.sequence});
  proof->record(e, CopyResult{0, 3, e.sequence});
  proof->attempts[5].ordinal = -6;
  proof->record(e, CopyResult{77, count + 6, e.sequence});
  require(proof->conflicts == 3 && proof->attempts[1].ordinal == count + 2);
}
