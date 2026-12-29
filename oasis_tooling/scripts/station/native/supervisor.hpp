// Copyright (C) 2026 Garrett Brown
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "planes.hpp"
#include "withdrawal.hpp"
namespace station
{
// Private, inherited message-preserving descriptors only. No device handles,
// motor commands, lease refreshes or ROS publishers in this process.
enum Kind : int64_t
{
  Open = 1,
  Renew,
  Withdraw,
  Stop,
  Optical,
  Electrical,
  Fault,
  Tick,
  Shutdown
};
enum Verdict : int64_t
{
  Idle,
  Tracking,
  Cancelled,
  Operator,
  Protocol,
  Identity,
  Expired,
  Late,
  Source,
  Gap,
  Stale,
  Missing,
  Disconnected,
  Backpressure
};
struct Event
{
  int64_t version, kind, id, sent, owner, reservation, generation, until;
  int64_t adc, conductor, optical, firmware, verified, sequence, position_nm, flags;
};
struct Reply
{
  int64_t version, kind, id, sent, wake, receipt, begin, decision, cpu, verdict, issued, latest;
};
static_assert(sizeof(Event) == 128 && sizeof(Reply) == 96);
constexpr int64_t ms = 1000000;
extern "C" int64_t station_request(int shutdown, int commands);
extern "C" bool station_renew(int64_t issued, int64_t sent, int64_t now);
struct Supervisor
{
  int64_t state = Idle, issued = 0, owner = 0, reservation = 0, generation = 0, until = 0,
          latest = 0, seq = -1;
  int64_t adc = 0, conductor = 0, firmware = 0, optical = 0, adcSeq = 0;
  // Reports retain the original clocks. Delayed checks may only withdraw.
  Withdrawal withdrawal;
  bool predict(const Prediction& p, int64_t now);
  int64_t deadline() const;
  void step(const Event& e, int64_t now);
  void check(int64_t now);
};
extern "C" int station_serve(int control, int stop, int optical);
} // namespace station

namespace station
{
namespace electric
{
struct Intake;
}
// Read-only inquiries on private descriptors. This entry point rejects
// Open and Renew regardless of the reported state.
int observe(int control, int stop, int optical, electric::Intake& intake);
} // namespace station
