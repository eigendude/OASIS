// Copyright (C) 2026 Garrett Brown
// SPDX-License-Identifier: Apache-2.0
#include "pipeline.hpp"

#include <stdexcept>
using namespace station;
using namespace station::travel;
static void check(bool condition)
{
  if (!condition)
    throw std::runtime_error("pipeline invalidation");
}
int main()
{
  Pipeline p(true);
  Image image{};
  Record row{}, item{};
  check(!p.take(item));
  check(p.offer(image, row) && p.take(item) && p.current());
  check(!p.take(item));
  check(p.offer(image, row) && !p.offer(image, row) && !p.current());
  check(!p.complete(1, 100, 10) && p.drops == 1);
  check(p.take(item) && !p.current() && !p.complete(1, 100, 10));
  check(p.offer(image, row) && p.take(item) && p.current());
  p.retire();
  check(!p.complete(1, 100, 10) && !p.current() && !p.offer(image, row));
  check(!p.copied);
}
