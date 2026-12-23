#pragma once
#include <cmath>
#include <cstdint>

namespace crash {

// Fast random numbers that are the same on every computer.
class Random {
 public:
  explicit Random(std::uint64_t seed) : state_(mix(seed)) {}

  std::uint64_t bits() { return mix(state_ += 0x9E3779B97F4A7C15ULL); }
  double uniform() { return (double(bits() >> 11) + 0.5) * 0x1.0p-53; }  // between 0 and 1
  double normal() {
    if (has_spare_) {
      has_spare_ = false;
      return spare_;
    }
    double x, y, square;
    do {
      x = 2 * uniform() - 1;
      y = 2 * uniform() - 1;
      square = x * x + y * y;
    } while (square >= 1 || square == 0);
    const double scale = std::sqrt(-2 * std::log(square) / square);
    spare_ = scale * y;
    has_spare_ = true;
    return scale * x;
  }

 private:
  static std::uint64_t mix(std::uint64_t value) {
    value = (value ^ (value >> 30)) * 0xBF58476D1CE4E5B9ULL;
    value = (value ^ (value >> 27)) * 0x94D049BB133111EBULL;
    return value ^ (value >> 31);
  }
  std::uint64_t state_;
  double spare_ = 0;
  bool has_spare_ = false;
};

double normalShare(double z);         // share of a standard normal below z
double normalQuantile(double share);  // the inverse

}  // namespace crash
