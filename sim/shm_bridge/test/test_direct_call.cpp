// ------------------------------------------------------------------------------
// Project: Hemerion Copyright (c) 2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: GPL-3.0-only License-Filename: LICENSE
// ------------------------------------------------------------------------------
// test_direct_call.cpp
//
// Native unit test for direct calls through a shared-memory region. Run by CTest under the test-native preset.
// ------------------------------------------------------------------------------
#include <atomic>
#include <cassert>
#include <chrono>
#include <cstdio>
#include <thread>

#include "hemerion/sim/shm_bridge/direct_call.h"

using namespace hemerion::sim::shm_bridge;

namespace
{

void count(void* context) noexcept { ++*static_cast<std::atomic<int>*>(context); }

void test_only_the_same_process_is_served()
{
  DirectEntry entry;
  std::atomic<int> calls{ 0 };
  const std::uint64_t self = process_identity();
  assert(self == process_identity());

  assert(call_directly(entry, self) == DirectCall::kNotAvailable);  // nobody serves yet
  open_direct_entry(entry, &count, &calls);
#if defined(__linux__) || defined(_WIN32)
  assert(self != 0U);
  assert(call_directly(entry, self) == DirectCall::kDone);
  assert(calls == 1);
#endif
  // Another process: same start time with another id, and the same id with another start time.
  assert(call_directly(entry, self ^ 1U) == DirectCall::kNotAvailable);
  assert(call_directly(entry, self ^ (std::uint64_t{ 1 } << 40U)) == DirectCall::kNotAvailable);
  assert(call_directly(entry, 0U) == DirectCall::kNotAvailable);
  assert(calls <= 1);

  assert(!has_direct_client(entry));
  entry.client.store(self);
  assert(has_direct_client(entry) == (self != 0U));
  close_direct_entry(entry);
}

// After close_direct_entry() the service may be destroyed, so no call may be under way or start later.
void test_close_waits_for_calls()
{
  const std::uint64_t self = process_identity();
  if (self == 0U)
  {
    return;
  }
  struct Service
  {
    std::atomic<bool> alive{ true };
    std::atomic<bool> used_after_close{ false };
  };
  for (int round = 0; round < 200; ++round)
  {
    DirectEntry entry;
    Service service;
    open_direct_entry(
        entry,
        [](void* context) noexcept {
          auto& s = *static_cast<Service*>(context);
          for (int i = 0; i < 50; ++i)
          {
            if (!s.alive)
            {
              s.used_after_close = true;
            }
          }
        },
        &service);
    std::atomic<bool> started{ false };
    std::thread client([&] {
      while (call_directly(entry, self) == DirectCall::kDone)
      {
        started = true;
      }
    });
    while (!started)
    {
      std::this_thread::yield();
    }
    close_direct_entry(entry);
    service.alive = false;
    client.join();
    assert(!service.used_after_close);
    assert(call_directly(entry, self) == DirectCall::kClosed);
  }
}

}  // namespace

int main()
{
  test_only_the_same_process_is_served();
  test_close_waits_for_calls();

  std::puts("test_direct_call: all checks passed");
  return 0;
}
