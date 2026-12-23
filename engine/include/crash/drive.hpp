#pragma once
#include <functional>
#include <vector>

#include "crash/random.hpp"
#include "crash/scenario.hpp"

namespace crash {

// The automated car: its sensors, its adaptive cruise control and its emergency brake.
struct CarDesign {
  // Sensors look every 50 ms.
  double clear_range = 110;  // m at which half the looks see a car in clear air
  double best_detection = 0.98;
  double range_noise = 0.25;    // m
  double rate_noise = 0.25;     // m/s
  double side_noise = 0.12;     // m
  int looks_needed = 3;         // of the last five before the car believes what it sees
  double least_visibility = 0;  // below this it hands over to the driver and is not driving
  // Between seeing and braking.
  double reaction = 0.15;   // s
  double brake_lag = 0.15;  // s for the brakes to build up
  // Adaptive cruise control.
  double time_gap = 1.5;       // s to the car ahead
  double comfort_braking = 3;  // m/s2, the most it may use
  // Emergency brake. It acts when stopping in time would take this much braking, or when a crash is
  // this close.
  bool watches_brakes = true;                      // counts how hard the car ahead is braking
  double partial_need = 3.0, full_need = 4.5;      // m/s2
  double partial_time = 1.8, full_time = 1.1;      // s
  double partial_braking = 5, full_braking = 9.5;  // m/s2
};

constexpr double kStep = 0.05;   // s
constexpr double kLongest = 12;  // s
constexpr int kSteps = 240;
constexpr int kNoisePerStep = 4;
constexpr double kCarLength = 4.8, kCarWidth = 1.9, kLaneWidth = 3.6;  // m

struct Moment {
  double time, gap, side, ego_speed, lead_speed, ego_braking;
  bool seen, believed, emergency;
};

struct Result {
  bool crashed = false;
  double impact_speed = 0;  // m/s between the cars
  double closest = 1e9;     // m, once the other car is in the way
  double hardest_need = 0;  // m/s2, the most braking that was ever needed to avoid a crash
  // One number for how safely it went, for the estimators. It reaches zero as the braking needed
  // grows without limit, and in a crash it is the impact speed with a minus sign. The smallest gap
  // would mislead them, because following closely at the same speed is no danger.
  double margin() const { return crashed ? -impact_speed : 1 / (0.05 + hardest_need); }
};

// Where the sensors' random errors come from. Every call returns the next standard normal number.
template <class Noise>
Result drive(const CutIn& cut_in, const CarDesign& car, Noise&& noise,
             std::vector<Moment>* record = nullptr);

Result driveRandom(const CutIn& cut_in, const CarDesign& car, Random& random,
                   std::vector<Moment>* record = nullptr);
// With the sensor errors given in advance, kSteps * kNoisePerStep of them.
Result driveWith(const CutIn& cut_in, const CarDesign& car, const double* noise);

}  // namespace crash
