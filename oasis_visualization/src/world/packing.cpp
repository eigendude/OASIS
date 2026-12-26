/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "packing.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <numeric>
#include <stdexcept>

namespace OASIS::WORLD
{
namespace
{
using Indices = std::vector<size_t>;
struct Solution
{
  Indices taken;
  double value{}, bound{};
};

class Search
{
public:
  Search(std::span<const Offer> offers, size_t count)
    : items(offers), used(count), prices(count), degrees(count)
  {
  }

  Solution Run(const Indices& group, size_t& remaining, size_t exclude)
  {
    best = {};
    Indices live;
    for (auto i : group)
      if (i != exclude)
      {
        live.push_back(i);
        if (Free(i))
        {
          Set(i, true);
          best.taken.push_back(i);
          best.value += items[i].utility;
        }
      }
    for (auto i : best.taken)
      Set(i, false);
    best.bound = best.value;
    Visit(live, 0, remaining);
    return best;
  }

private:
  bool Free(size_t i) const
  {
    return std::none_of(items[i].resources.begin(), items[i].resources.end(),
                        [&](size_t r) { return used[r]; });
  }
  void Set(size_t i, bool flag)
  {
    for (auto r : items[i].resources)
      used[r] = flag;
  }
  void Visit(const Indices& live, double value, size_t& remaining)
  {
    if (value > best.value)
    {
      best.value = value;
      best.taken = path;
      best.bound = std::max(best.bound, value);
    }
    if (live.empty())
      return;
    // Distribute each offer's value equally over its resources. No
    // feasible solution can exceed the sum of the largest share at each.
    std::fill(prices.begin(), prices.end(), 0.);
    std::fill(degrees.begin(), degrees.end(), 0);
    for (auto i : live)
      for (auto r : items[i].resources)
      {
        prices[r] = std::max(prices[r], items[i].utility / items[i].resources.size());
        ++degrees[r];
      }
    const double bound = std::accumulate(prices.begin(), prices.end(), value);
    if (bound <= best.value)
      return;
    if (!remaining)
    {
      best.bound = std::max(best.bound, bound);
      return;
    }
    --remaining;
    const size_t pivot = std::max_element(degrees.begin(), degrees.end()) - degrees.begin();
    Indices next;
    for (auto i : live)
    {
      const auto& r = items[i].resources;
      if (std::find(r.begin(), r.end(), pivot) == r.end())
        continue;
      if (!remaining)
      {
        best.bound = std::max(best.bound, bound);
        return;
      }
      path.push_back(i);
      Set(i, true);
      next.clear();
      for (auto j : live)
        if (Free(j))
          next.push_back(j);
      Visit(next, value + items[i].utility, remaining);
      Set(i, false);
      path.pop_back();
    }
    // It can also be clutter, or an unmatched landmark
    used[pivot] = true;
    next.clear();
    for (auto i : live)
      if (Free(i))
        next.push_back(i);
    used[pivot] = false;
    Visit(next, value, remaining);
  }

  std::span<const Offer> items;
  std::vector<bool> used;
  std::vector<double> prices;
  Indices degrees, path;
  Solution best;
};
} // namespace

Packing Pack(std::span<const Offer> offers, size_t budget)
{
  std::map<size_t, Indices> edges;
  for (size_t i = 0; i < offers.size(); ++i)
  {
    const auto& o = offers[i];
    if (!std::isfinite(o.utility) || o.resources.empty())
      throw std::invalid_argument("Invalid offer");
    if (o.utility <= 0)
      continue;
    for (auto r : o.resources)
    {
      auto& js = edges[r];
      if (!js.empty() && js.back() == i)
        throw std::invalid_argument("Repeated resource");
      js.push_back(i);
    }
  }
  Packing result;
  if (edges.empty())
    return result;
  Search search(offers, edges.rbegin()->first + 1);
  std::vector<bool> seen(offers.size());
  std::vector<std::pair<Indices, Solution>> groups;
  size_t remaining = budget;
  while (!edges.empty())
  {
    Indices group{edges.begin()->second.front()};
    seen[group.front()] = true;
    for (size_t j = 0; j < group.size(); ++j)
      for (auto r : offers[group[j]].resources)
        if (auto it = edges.find(r); it != edges.end())
        {
          for (auto k : it->second)
            if (!seen[k])
            {
              seen[k] = true;
              group.push_back(k);
            }
          edges.erase(it);
        }
    std::sort(group.begin(), group.end(),
              [&](size_t a, size_t b)
              {
                return offers[a].utility == offers[b].utility
                           ? a < b
                           : offers[a].utility > offers[b].utility;
              });
    auto solution = search.Run(group, remaining, offers.size());
    result.utility += solution.value;
    result.gap += solution.bound - solution.value;
    groups.emplace_back(std::move(group), std::move(solution));
  }
  result.components = groups.size();
  for (const auto& [group, solution] : groups)
    for (auto chosen : solution.taken)
    {
      auto other = search.Run(group, remaining, chosen);
      result.choices.push_back({chosen, std::max(0., solution.value - other.bound),
                                std::max(0., solution.bound - other.value),
                                std::move(other.taken)});
    }
  result.visits = budget - remaining;
  return result;
}
} // namespace OASIS::WORLD
