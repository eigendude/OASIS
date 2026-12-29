// Copyright (C) 2026 Garrett Brown
// SPDX-License-Identifier: Apache-2.0
#include "predictive_return.hpp"

#include <cassert>
#include <iomanip>
#include <iostream>

using namespace OASIS::Prediction;
int main()
{
  Digest key{7};
  const Model m{4, 30, 1.3, 3.5, 2.7, .24};
  Draw d{{1, .14, 0},
         m,
         {{{1, 1, 0, 1}, {6000000, 7000000, 2.7, 1}, {160000000, 160000000, 0, 1}}},
         3,
         .5};
  std::array<Draw, 2> paths{d, d};
  paths[1].edges[1].traction = 0;
  Fix z{70000000, 75000000, 80000000, 83000000,        84000000, 91000000, 3,
        123,      50,       key,      Source::NativeY, true,     .144,     .0002};
  std::array<Fix, 2> frames{z, z};
  Result r{};
  assert(Project(paths, frames, 0, key, 3, 1, 1, 90000000, r));
  double before = r.terminal;
  assert(!Project(paths, frames, 1, key, 3, 1, 1, 90999999, r));
  assert(Project(paths, frames, 1, key, 3, 1, 1, 91000000, r));
  assert(r.terminal > before && r.x > .14 && r.v > 0 && r.effective < 1.1);
  frames[1].source = Source::Decoded;
  assert(!Project(paths, frames, 2, key, 3, 1, 1, 91000000, r));
  assert(!Project(paths, frames, 1, key, 3, 1, 91000001, 91000000, r));
  assert(!Project(paths, frames, 1, Digest{1}, 3, 1, 1, 91000000, r));
  assert(!Project(paths, frames, 1, key, 4, 1, 1, 91000000, r));
  frames[0].direct = false;
  assert(!Project(paths, frames, 1, key, 3, 1, 1, 91000000, r));
  paths[0].count = 9;
  assert(!Project(paths, frames, 0, key, 3, 1, 1, 91000000, r));
  // Optional numeric oracle driven by 2J.16 fixtures.
  Time until;
  while (std::cin >> until)
  {
    auto& p = d.model;
    if (!(std::cin >> d.anchor.epoch >> d.anchor.x >> d.anchor.v >> p.drive >> p.power >> p.dry >>
          p.brake >> p.volts >> p.slope >> d.count) ||
        d.count == 0 || d.count > 256)
      return 2;
    // Long offline tapes use consecutive, nonoverlapping bounded calls.
    const auto total = d.count;
    d.count = 0;
    for (std::size_t i = 0; i < total; ++i)
    {
      Edge e{};
      if (!(std::cin >> e.applied >> e.ready >> e.signedRail >> e.traction))
        return 3;
      if (d.count == d.edges.size())
      {
        State boundary{};
        if (!Replay(d, std::min(e.applied, until), boundary))
          return 5;
        d.anchor = boundary;
        d.count = 0;
      }
      if (e.applied <= until)
        d.edges[d.count++] = e;
    }
    State s{};
    if (!Replay(d, until, s))
      return 4;
    std::cout << std::setprecision(17) << s.x << " " << s.v << "\n";
  }
}
