#pragma once
#include <cstddef>
#include <cstdint>
namespace colt_motor_hw {
inline bool isFeedbackHeader(const std::uint8_t* bytes, std::size_t length) {
  return bytes && length >= 2 && bytes[0] == 0xfd && bytes[1] == 0xee;
}
}  // namespace colt_motor_hw
