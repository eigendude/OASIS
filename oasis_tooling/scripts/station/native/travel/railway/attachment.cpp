// Copyright (C) 2026 Garrett Brown
// SPDX-License-Identifier: Apache-2.0
#include "../worker/attachment.hpp"

#include <new>

// One private attachment per immutable binding. The callback can borrow the
// staged packet through its return, including on expiry or invalidation.
// These entry points expose no ring, hardware or graph.
using station::optional::Attachment;
extern "C"
{
  Attachment* rail_attach(Attachment::Consume consume)
  {
    auto* a = new (std::nothrow) Attachment(nullptr, consume);
    if (a && !a->ready())
    {
      delete a;
      return nullptr;
    }
    return a;
  }
  void rail_stage(Attachment* a, const void* im, const void* obs, int firstRow, Tick deadline)
  {
    if (a)
      a->stage(im, obs, 3, firstRow, deadline);
  }
  void rail_after_release(Attachment* a)
  {
    if (a)
      a->released();
  }
  void rail_detach(Attachment* a)
  {
    delete a;
  }
}
