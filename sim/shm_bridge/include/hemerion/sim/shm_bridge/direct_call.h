// ------------------------------------------------------------------------------
// Project: Hemerion Copyright (c) 2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: GPL-3.0-only License-Filename: LICENSE
// ------------------------------------------------------------------------------

/// @file direct_call.h
/// @brief Short cut for a shared-memory service whose two sides are one process.
///
/// A co-simulation host loads the sensor FMUs and the FMU with their drivers
/// into one process. Handing every bus transaction to another thread and back
/// then costs far more than the transaction itself. The serving side therefore
/// leaves a function in the region, and a client in the same process calls it
/// in its own thread. A client in another process sees that the function is not
/// for it and uses the handshake.
///
/// A pointer in shared memory means something only in the process that wrote
/// it. process_identity() guards that, and nothing else may read the pointers.
#pragma once

#include <atomic>
#include <cstdint>

namespace hemerion::sim::shm_bridge
{

using DirectFunction = void (*)(void* context) noexcept;

/// Part of a region. All zero: no function, every client uses the handshake.
struct DirectEntry
{
  std::atomic<std::uint64_t> process{ 0 };          ///< process_identity() of the serving side.
  std::atomic<DirectFunction> function{ nullptr };  ///< Valid in that process only; null once closed.
  std::atomic<void*> context{ nullptr };            ///< Argument of the function, likewise.
  std::atomic<std::uint64_t> calls{ 0 };            ///< Calls under way.
  std::atomic<std::uint64_t> client{ 0 };           ///< process_identity() of the attached client, or 0.
};

static_assert(std::atomic<std::uint64_t>::is_always_lock_free && std::atomic<DirectFunction>::is_always_lock_free &&
                  std::atomic<void*>::is_always_lock_free,
              "DirectEntry is shared between processes");

/// Process id and start time in one number. The id alone is not enough: two
/// containers that share /dev/shm can both run process 1. 0 where the start
/// time is not available, which switches direct calls off.
[[nodiscard]] std::uint64_t process_identity() noexcept;

/// Serving side: lets clients of this process call `function`.
void open_direct_entry(DirectEntry& entry, DirectFunction function, void* context) noexcept;

/// Serving side: returns when no call is under way and none can start.
void close_direct_entry(DirectEntry& entry) noexcept;

/// Serving side: true if the attached client is in this process and will not use the handshake.
[[nodiscard]] bool has_direct_client(const DirectEntry& entry) noexcept;

enum class DirectCall : std::uint8_t
{
  kDone,          ///< The function was called and has returned.
  kClosed,        ///< Same process, but the service has stopped.
  kNotAvailable,  ///< Another process, or direct calls are off: use the handshake.
};

/// Client side. `self` is the client's process_identity().
[[nodiscard]] DirectCall call_directly(DirectEntry& entry, std::uint64_t self) noexcept;

}  // namespace hemerion::sim::shm_bridge
