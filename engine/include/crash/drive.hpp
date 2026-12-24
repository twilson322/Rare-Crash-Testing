#pragma once
#include <functional>
#include <vector>

#include "crash/pilot.hpp"
#include "crash/random.hpp"
#include "crash/scenario.hpp"

namespace crash {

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

// Where the other car is at a moment of its lane change, in m to the side of the lane's center.
double sideAt(const CutIn& cut_in, double time);

Result driveRandom(const CutIn& cut_in, const CarDesign& car, Random& random,
                   std::vector<Moment>* record = nullptr);
// With the sensor errors given in advance, kSteps * kNoisePerStep of them.
Result driveWith(const CutIn& cut_in, const CarDesign& car, const double* noise);

}  // namespace crash
