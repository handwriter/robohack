#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>

#include "unitree_go/msg/low_state.hpp"

namespace go1_hardware
{

constexpr std::size_t LOW_STATE_FRAME_SIZE = 807;
constexpr std::size_t LOW_STATE_MAX_DATAGRAM_SIZE = 820;

constexpr bool is_newer_tick(std::uint32_t tick, std::uint32_t previous)
{
  const std::uint32_t delta = tick - previous;
  return delta != 0 && delta < 0x80000000u;
}

std::optional<unitree_go::msg::LowState> decode_low_state(
  const std::uint8_t * data, std::size_t size);

}  // namespace go1_hardware
