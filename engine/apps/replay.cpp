// The engine as a library for the replay in Gazebo, called from gazebo/engine.py.
#include <algorithm>
#include <functional>
#include <numeric>

#include "crash/cars.hpp"

using namespace crash;

namespace {
Setup carNumber(int index) {
  return index == 0 ? firstCar() : index == 1 ? betterCar() : finalCar();
}

struct Seat {
  Setup setup;
  Random random;
  Pilot pilot;

  Seat(int car, double visibility, std::uint64_t seed)
      : setup(carNumber(car)), random(seed), pilot(setup.car, visibility) {}
  Seat(const Seat&) = delete;
};
}  // namespace

extern "C" {

// Cut-ins that this car has crashed in, each as often as it would come up in traffic. Returns how
// many it wrote.
int replay_cut_ins(int car, int count, std::uint64_t seed, CutIn* out) {
  const Setup setup = carNumber(car);
  const Estimate estimate = focusOnCrashes(setup, 200000, seed);
  if (estimate.crashes.empty()) {
    return 0;
  }
  std::vector<double> reached(estimate.crashes.size());
  std::transform_inclusive_scan(estimate.crashes.begin(), estimate.crashes.end(), reached.begin(),
                                std::plus<>{}, [](const Crash& crash) { return crash.weight; });
  Random random(seed);
  for (int index = 0; index < count; ++index) {
    const double pick = random.uniform() * reached.back();
    const auto place = std::lower_bound(reached.begin(), reached.end(), pick) - reached.begin();
    out[index] = drawnFrom(estimate.crashes[place].dice, setup.traffic);
  }
  return count;
}

// What the engine itself makes of a cut-in with these sensor errors.
void replay_drive(int car, const CutIn* cut_in, std::uint64_t seed, double* crashed,
                  double* impact_speed, double* closest) {
  Random random(seed);
  const Result result = driveRandom(*cut_in, carNumber(car).car, random);
  *crashed = result.crashed;
  *impact_speed = result.impact_speed;
  *closest = result.closest;
}

double replay_side(const CutIn* cut_in, double time) {
  return sideAt(*cut_in, time);
}
double replay_brake_lag(int car) {
  return carNumber(car).car.brake_lag;
}

// The same sensors and the same computer, to sit in another simulator's car.
Seat* replay_pilot(int car, double visibility, std::uint64_t seed) {
  return new Seat(car, visibility, seed);
}
double replay_braking(Seat* seat, double gap, double rate, double side, double own_speed) {
  return seat->pilot.braking({gap, rate, side, own_speed}, [&] { return seat->random.normal(); });
}
void replay_done(Seat* seat) {
  delete seat;
}
}
