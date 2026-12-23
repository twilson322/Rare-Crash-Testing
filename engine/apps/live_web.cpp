// The engine behind the project page, compiled to WebAssembly by tools/build_web.sh.
#include <algorithm>
#include <cmath>

#include "crash/estimate.hpp"

using namespace crash;

namespace {
constexpr int kValues = 9;
Setup setup;
std::vector<float> moments;
float answer[4];

CutIn cutIn(double ego_speed, double range, double closing_speed, double lane_change,
            double lead_braking, double braking_after, double grip, double visibility) {
  return {ego_speed,    range,         closing_speed, lane_change,
          lead_braking, braking_after, grip,          visibility};
}
}  // namespace

extern "C" {

// The car every other call uses.
void live_car(int watches_brakes, int looks_needed, double time_gap, double least_visibility) {
  setup = {};
  setup.car.watches_brakes = watches_brakes;
  setup.car.looks_needed = looks_needed;
  setup.car.time_gap = time_gap;
  setup.car.least_visibility = least_visibility;
}

// Drives one cut-in and returns the number of moments. Each has the time, gap, sideways distance,
// both speeds, braking, whether the sensors saw the other car, whether the car believes it, and
// whether the emergency brake is on.
int live_drive(double ego_speed, double range, double closing_speed, double lane_change,
               double lead_braking, double braking_after, double grip, double visibility,
               int seed) {
  Random random{std::uint64_t(seed)};
  std::vector<Moment> record;
  const Result result = driveRandom(cutIn(ego_speed, range, closing_speed, lane_change,
                                          lead_braking, braking_after, grip, visibility),
                                    setup.car, random, &record);
  moments.clear();
  for (const Moment& moment : record) {
    for (const double value : {moment.time, moment.gap, moment.side, moment.ego_speed,
                               moment.lead_speed, moment.ego_braking, double(moment.seen),
                               double(moment.believed), double(moment.emergency)}) {
      moments.push_back(float(value));
    }
  }
  answer[0] = result.crashed;
  answer[1] = float(result.impact_speed);
  answer[2] = float(result.closest);
  return int(record.size());
}
const float* live_moments() {
  return moments.data();
}
const float* live_answer() {
  return answer;
}
int live_values() {
  return kValues;
}

// Share of drives through this cut-in that crash, each with fresh sensor errors.
double live_crash_share(double ego_speed, double range, double closing_speed, double lane_change,
                        double lead_braking, double braking_after, double grip, double visibility,
                        int tries) {
  Random random(99);
  int crashes = 0;
  for (int attempt = 0; attempt < tries; ++attempt) {
    crashes += driveRandom(cutIn(ego_speed, range, closing_speed, lane_change, lead_braking,
                                 braking_after, grip, visibility),
                           setup.car, random)
                   .crashed;
  }
  return double(crashes) / tries;
}

// How many times rarer this cut-in is than the most ordinary one.
double live_rarity(double ego_speed, double range, double closing_speed, double lane_change,
                   double lead_braking, double braking_after, double grip, double visibility) {
  const Dice dice = diceFor(cutIn(ego_speed, range, closing_speed, lane_change, lead_braking,
                                  braking_after, grip, visibility));
  double square = 0;
  for (int index = 0; index < kInputs; ++index) {
    // A road or air that is better than usual does not make a crash any more special.
    const bool better_is_ordinary = index >= kInputs - 2;
    const double value = better_is_ordinary ? std::min(0.0, dice[index]) : dice[index];
    square += value * value;
  }
  return std::exp(square / 2);
}

int live_count(int drives, int seed) {
  return int(countCrashes(setup, drives, std::uint64_t(seed)).crashes.size());
}

// Estimates the crash probability the fast way. The answer holds it, its relative error and the
// number of drives.
void live_focus(int final_drives, int seed) {
  const Estimate estimate = focusOnCrashes(setup, final_drives, std::uint64_t(seed));
  answer[0] = float(estimate.probability);
  answer[1] = float(estimate.relative_error);
  answer[2] = float(estimate.drives);
}
}
