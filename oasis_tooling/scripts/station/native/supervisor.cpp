// Copyright (C) 2026 Garrett Brown
// SPDX-License-Identifier: Apache-2.0
#include "supervisor.hpp"

#include <algorithm>
#include <cerrno>

#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

namespace station
{
extern "C" bool station_renew(int64_t issued, int64_t sent, int64_t now)
{
  return issued >= 0 && sent > issued && sent <= now && now - sent < 100 * ms &&
         (!issued || now - issued < 250 * ms);
}
int64_t Supervisor::deadline() const
{
  if (state != Tracking)
    return 0;
  return std::min({until, issued + 250 * ms, adc + 65 * ms, conductor + 215 * ms,
                   firmware + 65 * ms, optical + 200 * ms});
}
void Supervisor::check(int64_t now)
{
  if (state == Tracking && now >= deadline())
  {
    state = (now >= until || now - issued >= 250 * ms) ? Expired : Stale;
  }
}
void Supervisor::step(const Event& e, int64_t now)
{
  if (e.kind == Stop)
  {
    state = Operator;
    return;
  }
  if (state != Tracking && state != Idle)
    return;
  if (e.kind == Withdraw || e.kind == Shutdown)
  {
    state = Cancelled;
    return;
  }
  if (now <= 0 || now > INT64_MAX - 250 * ms || e.version != 1)
  {
    state = Protocol;
    return;
  }
  check(now);
  if (state != Tracking && state != Idle)
    return;
  if (e.kind == Tick)
    return;
  if (e.kind == Fault)
  {
    state = Source;
    return;
  }
  if (e.kind == Optical)
  {
    if (e.generation <= 0 || (generation && e.generation != generation))
    {
      state = Identity;
      return;
    }
    if (e.sequence < 0 || (seq >= 0 && (e.sequence <= seq || e.sequence - seq != 1)) ||
        e.optical <= latest)
    {
      state = Gap;
      return;
    }
    if (e.optical > now || now - e.optical >= 200 * ms || e.sent < e.optical || e.sent > now)
    {
      state = Stale;
      return;
    }
    if (e.verified != 1 || e.flags || e.position_nm < 112000000 || e.position_nm > 304000000)
    {
      state = Missing;
      return;
    }
    generation = e.generation;
    seq = e.sequence;
    latest = optical = e.optical;
    return;
  }
  if (e.kind != Open && e.kind != Renew && e.kind != Electrical)
  {
    state = Protocol;
    return;
  }
  if (e.kind == Open)
  {
    if (state != Idle || e.owner <= 0 || e.reservation <= 0 || e.generation <= 0 ||
        (generation && generation != e.generation) || e.until <= now)
    {
      state = Identity;
      return;
    }
    owner = e.owner;
    reservation = e.reservation;
    generation = e.generation;
    until = e.until;
  }
  else if (state != Tracking || owner != e.owner || reservation != e.reservation ||
           generation != e.generation || until != e.until)
  {
    state = Identity;
    return;
  }
  if (e.kind != Electrical && !station_renew(issued, e.sent, now))
  {
    state = Late;
    return;
  }
  // The upstream signed evidence, neutral, source and direction checks are
  // prerequisites, never inferred from voltage or image timing.
  if (e.verified != 1 || e.flags)
  {
    state = Source;
    return;
  }
  if (e.adc <= 0 || e.adc > now || e.firmware <= 0 || e.firmware > now || e.conductor <= 0 ||
      e.conductor > now || e.adc < adc || e.firmware < firmware || e.conductor < conductor)
  {
    state = Stale;
    return;
  }
  if (e.sequence < 1 || (adcSeq && (e.sequence < adcSeq || e.sequence - adcSeq > 1 ||
                                    (e.sequence == adcSeq) != (adc == e.adc))))
  {
    state = Gap;
    return;
  }
  adc = e.adc;
  adcSeq = e.sequence;
  firmware = e.firmware;
  conductor = e.conductor;
  if (e.kind != Electrical)
  {
    if (seq < 0)
    {
      if (e.optical <= 0 || e.optical > now || e.optical < optical)
      {
        state = Stale;
        return;
      }
      optical = e.optical;
    }
    issued = e.sent;
    state = Tracking;
  }
  check(now);
}

static bool receive(int fd, Event& e)
{
  std::array<char, sizeof(Event) + 1> b{};
  if (recv(fd, b.data(), b.size(), MSG_DONTWAIT) != sizeof(Event))
    return false;
  std::memcpy(&e, b.data(), sizeof e);
  return true;
}
extern "C" int station_serve(int control, int stop, int optical)
{
  Supervisor s;
  pollfd fds[] = {{stop, POLLIN, 0}, {control, POLLIN, 0}, {optical, POLLIN, 0}};
  for (;;)
  {
    auto due = s.deadline();
    int timeout = due ? int(std::max<int64_t>(0, due - ns() + ms - 1) / ms) : -1;
    int rc = poll(fds, 3, timeout);
    int64_t wake = ns();
    if (rc < 0)
    {
      if (errno == EINTR)
        continue;
      return Disconnected;
    }
    Event e{};
    e.kind = Tick;
    e.version = 1;
    bool disconnect = false;
    if (fds[0].revents)
      e.kind = Stop;
    else if (rc)
    {
      int index = fds[1].revents ? 1 : 2;
      disconnect = !receive(fds[index].fd, e);
      if (!disconnect && ((e.kind == Optical) != (index == 2)))
        e.version = 0;
    }
    bool monitoring = !disconnect && e.kind == Optical && e.version == 1 && s.state == Idle;
    auto receipt = ns(), cpu = ns(CLOCK_THREAD_CPUTIME_ID), begin = ns();
    if (disconnect)
      s.state = Disconnected;
    else
      s.step(e, begin);
    // Check completion, including a stop that raced intake and a delayed
    // computation. Enqueue time never substitutes for completion.
    if (poll(fds, 1, 0) != 0)
      s.state = Operator;
    auto decision = ns();
    s.check(decision);
    if (s.state == Tracking && (e.kind == Open || e.kind == Renew) && decision - e.sent >= 100 * ms)
      s.state = Late;
    Reply r{1,       e.kind,   e.id,
            e.sent,  wake,     receipt,
            begin,   decision, ns(CLOCK_THREAD_CPUTIME_ID) - cpu,
            s.state, s.issued, s.latest};
    if (send(control, &r, sizeof r, MSG_DONTWAIT | MSG_NOSIGNAL) != sizeof r)
      return Backpressure;
    // An optical-only shadow can retain subsequent rejection evidence.
    // Once a session has opened, all failures are terminal.
    if (monitoring && (s.state == Missing || s.state == Gap || s.state == Stale))
    {
      s.seq = -1;
      s.latest = s.optical = 0;
      s.state = Idle;
    }
    if (s.state != Tracking && s.state != Idle)
      return int(s.state);
  }
}
} // namespace station
