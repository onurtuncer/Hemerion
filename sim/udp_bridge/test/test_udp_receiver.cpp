// ------------------------------------------------------------------------------
// Project: Hemerion Copyright (c) 2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: GPL-3.0-only License-Filename: LICENSE
// ------------------------------------------------------------------------------
// test_udp_receiver.cpp
//
// Native unit test for the receive-only UDP socket the flight computers and the GNC FMU take GPS datagrams on.
// Port 0 throughout, for the reason test_udp_socket.cpp gives: a named port can fall inside a range Windows has
// reserved. The sender is a UdpSocket connected to the receiver's OS-assigned port on 127.0.0.1.
// ------------------------------------------------------------------------------
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <optional>
#include <utility>

#include "hemerion/sim/udp_bridge/udp_receiver.h"
#include "hemerion/sim/udp_bridge/udp_socket.h"

using hemerion::sim::udp_bridge::UdpReceiver;
using hemerion::sim::udp_bridge::UdpSocket;
using namespace std::chrono_literals;

namespace
{

constexpr const char* kLoopback = "127.0.0.1";

void test_receives_a_datagram()
{
  std::optional<UdpReceiver> receiver = UdpReceiver::create(0);
  assert(receiver.has_value());
  assert(receiver->local_port() != 0);

  std::optional<UdpSocket> sender = UdpSocket::create(kLoopback, 0, kLoopback, receiver->local_port());
  assert(sender.has_value());
  const char message[] = "NAV-PVT";
  assert(sender->send(message, sizeof(message)));

  char buffer[sizeof(message)] = {};
  const std::optional<std::size_t> received = receiver->receive(buffer, sizeof(buffer), 1000ms);
  assert(received.has_value());
  assert(*received == sizeof(message));
  assert(std::memcmp(buffer, message, sizeof(message)) == 0);
}

void test_times_out_when_nothing_sent()
{
  std::optional<UdpReceiver> receiver = UdpReceiver::create(0);
  assert(receiver.has_value());
  char buffer[16];
  assert(!receiver->receive(buffer, sizeof(buffer), 20ms).has_value());
  // A zero timeout polls: what the GNC FMU does every step.
  assert(!receiver->receive(buffer, sizeof(buffer), 0ms).has_value());
}

void test_create_fails_if_port_already_bound()
{
  std::optional<UdpReceiver> first = UdpReceiver::create(0);
  assert(first.has_value());
  const std::optional<UdpReceiver> second = UdpReceiver::create(first->local_port());
  assert(!second.has_value());
}

void test_move_transfers_the_socket()
{
  std::optional<UdpReceiver> original = UdpReceiver::create(0);
  assert(original.has_value());
  const std::uint16_t port = original->local_port();

  UdpReceiver moved(std::move(*original));
  assert(moved.local_port() == port);
  // NOLINTNEXTLINE(bugprone-use-after-move,clang-analyzer-cplusplus.Move): the moved-from state is what is tested
  assert(original->local_port() == 0);
  char buffer[4];
  // NOLINTNEXTLINE(bugprone-use-after-move,clang-analyzer-cplusplus.Move)
  assert(!original->receive(buffer, sizeof(buffer), 0ms).has_value());

  std::optional<UdpReceiver> other = UdpReceiver::create(0);
  assert(other.has_value());
  *other = std::move(moved);  // closes other's own socket, takes moved's
  assert(other->local_port() == port);

  std::optional<UdpSocket> sender = UdpSocket::create(kLoopback, 0, kLoopback, port);
  assert(sender.has_value());
  const char message[] = "x";
  assert(sender->send(message, sizeof(message)));
  assert(other->receive(buffer, sizeof(buffer), 1000ms).has_value());
}

}  // namespace

int main()
{
  test_receives_a_datagram();
  test_times_out_when_nothing_sent();
  test_create_fails_if_port_already_bound();
  test_move_transfers_the_socket();
  std::puts("test_udp_receiver: all tests passed");
  return 0;
}
