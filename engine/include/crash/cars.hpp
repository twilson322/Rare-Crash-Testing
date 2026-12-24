#pragma once
#include "crash/estimate.hpp"

namespace crash {

// The three designs that the studies compare.
inline Setup firstCar() {
  Setup setup;
  setup.car.watches_brakes = false;
  return setup;
}
inline Setup betterCar() {
  return {};
}
inline Setup finalCar() {
  Setup setup;
  setup.car.looks_needed = 2;
  setup.car.time_gap = 2;
  setup.car.least_visibility = 0.6;
  return setup;
}

}  // namespace crash
