// ------------------------------------------------------------------------------
// Project: Hemerion Copyright (c) 2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: GPL-3.0-only License-Filename: LICENSE
// ------------------------------------------------------------------------------
#include "hemerion/sim/shm_bridge/direct_call.h"

#include <array>
#include <thread>

#if defined(_WIN32)
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#elif defined(__linux__)
#include <unistd.h>

#include <cstdio>
#include <cstdlib>
#include <cstring>
#endif

namespace hemerion::sim::shm_bridge
{

namespace
{

// Start time above, process id in the low 32 bits. Process ids fit: pid_t and DWORD have 32 bits.
[[nodiscard]] std::uint64_t combine(std::uint64_t start_time, std::uint32_t process_id) noexcept
{
  return start_time == 0U ? 0U : (start_time << 32U) | process_id;
}

}  // namespace

std::uint64_t process_identity() noexcept
{
#if defined(_WIN32)
  FILETIME created{};
  FILETIME exited{};
  FILETIME kernel{};
  FILETIME user{};
  if (GetProcessTimes(GetCurrentProcess(), &created, &exited, &kernel, &user) == 0)
  {
    return 0;
  }
  return combine(created.dwLowDateTime, GetCurrentProcessId());
#elif defined(__linux__)
  std::FILE* file = std::fopen("/proc/self/stat", "r");
  if (file == nullptr)
  {
    return 0;
  }
  std::array<char, 1024> text{};
  // Nothing read leaves an empty text, which has no parenthesis and gives 0 below.
  [[maybe_unused]] const std::size_t length = std::fread(text.data(), 1, text.size() - 1, file);
  std::fclose(file);
  // Field 22 is the start time in clock ticks since boot. Field 2, the name, is in parentheses and may hold spaces, so
  // count from the last closing one: 20 spaces lie between it and field 22.
  const char* at = std::strrchr(text.data(), ')');
  for (int field = 2; at != nullptr && field < 22; ++field)
  {
    at = std::strchr(at + 1, ' ');
  }
  return at == nullptr ? 0U : combine(std::strtoull(at, nullptr, 10), static_cast<std::uint32_t>(getpid()));
#else
  return 0;
#endif
}

void open_direct_entry(DirectEntry& entry, DirectFunction function, void* context) noexcept
{
  entry.context.store(context);
  entry.function.store(function);
  entry.process.store(process_identity());
}

void close_direct_entry(DirectEntry& entry) noexcept
{
  // call_directly() counts itself first and reads the function second; here it is the other way round. Both are
  // sequentially consistent, so either the call is seen below or the call sees the null.
  entry.function.store(nullptr);
  while (entry.calls.load() != 0U)
  {
    std::this_thread::yield();
  }
}

bool has_direct_client(const DirectEntry& entry) noexcept
{
  const std::uint64_t process = entry.process.load(std::memory_order_acquire);
  return process != 0U && entry.client.load(std::memory_order_acquire) == process;
}

DirectCall call_directly(DirectEntry& entry, std::uint64_t self) noexcept
{
  if (self == 0U || entry.process.load() != self)
  {
    return DirectCall::kNotAvailable;
  }
  entry.calls.fetch_add(1);
  const DirectFunction function = entry.function.load();
  if (function != nullptr)
  {
    function(entry.context.load());
  }
  entry.calls.fetch_sub(1);
  return function != nullptr ? DirectCall::kDone : DirectCall::kClosed;
}

}  // namespace hemerion::sim::shm_bridge
