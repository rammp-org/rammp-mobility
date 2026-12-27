#pragma once

#include <bit>
#include <cstdint>

namespace rammp::level::sim {

/**
 * @brief Numbers that repeat for a seed, on every machine.
 * @details A linear congruential generator, the one behind Unreal's FRandomStream: a run of this
 *          simulated robot is the same there and here. The standard library's distributions differ
 *          from one to another.
 */
class Random {
public:
  explicit Random(int seed)
      : state_(static_cast<std::uint32_t>(seed)) {}

  /// @brief In [0, 1).
  double next() {
    state_ = state_ * 196314165u + 907633515u;
    return std::bit_cast<float>(0x3F800000u | (state_ >> 9)) - 1.0f;
  }
  /// @brief In [low, high).
  double in(double low, double high) { return low + (high - low) * next(); }

private:
  std::uint32_t state_;
};

} // namespace rammp::level::sim
