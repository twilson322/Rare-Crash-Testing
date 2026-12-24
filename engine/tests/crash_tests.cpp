#include <chrono>
#include <cmath>
#include <cstdio>
#include <string>
#include <utility>
#include <vector>

#include "crash/cars.hpp"
#include "crash/estimate.hpp"

using namespace crash;

namespace {
bool passed = true;

void check(bool right, const char* what, double value) {
  if (!right) {
    std::printf("  %s (%g)\n", what, value);
    passed = false;
  }
}

CutIn harmless() {
  return {30, 45, 0, 5, 0, 3, 0.9, 1};
}

void quantileUndoesShare() {
  for (const double z : {-7.0, -3.0, -0.4, 0.0, 1.2, 6.0}) {
    check(std::abs(normalQuantile(normalShare(z)) - z) < 1e-6, "not the inverse at", z);
  }
}

void diceGiveBackTheirCutIn() {
  Random random(1);
  for (int turn = 0; turn < 2000; ++turn) {
    Dice dice;
    for (double& value : dice) {
      value = 0.8 * random.normal();
    }
    const CutIn made = drawnFrom(dice);
    const CutIn again = drawnFrom(diceFor(made));
    check(std::abs(made.range - again.range) < 1e-6, "range changed", made.range);
    check(std::abs(made.closing_speed - again.closing_speed) < 1e-6, "closing speed changed",
          made.closing_speed);
    check(std::abs(made.lead_braking - again.lead_braking) < 1e-6, "braking changed",
          made.lead_braking);
    check(std::abs(made.visibility - again.visibility) < 1e-9, "visibility changed",
          made.visibility);
  }
}

void trafficHasTheRightShares() {
  Random random(2);
  constexpr int kDraws = 200000;
  double braking = 0, icy = 0, inverse_time = 0;
  for (int draw = 0; draw < kDraws; ++draw) {
    Dice dice;
    for (double& value : dice) {
      value = random.normal();
    }
    const CutIn cut_in = drawnFrom(dice);
    braking += cut_in.lead_braking > 0;
    icy += cut_in.grip < 0.4;
    inverse_time += cut_in.closing_speed / cut_in.range;
  }
  check(std::abs(braking / kDraws - 0.03) < 0.002, "share of braking drivers", braking / kDraws);
  check(std::abs(icy / kDraws - 0.004) < 0.001, "share of icy roads", icy / kDraws);
  check(std::abs(inverse_time / kDraws - 0.035) < 0.001, "mean inverse time",
        inverse_time / kDraws);
}

void harmlessCutInsStayHarmless() {
  Random random(3);
  for (int turn = 0; turn < 500; ++turn) {
    check(!driveRandom(harmless(), CarDesign{}, random).crashed, "crash in drive", turn);
  }
}

void brakesStopAsPhysicsSays() {
  // With 20 m/s of closing speed and no way out, the brakes should take off what they can.
  CutIn wall = harmless();
  wall.closing_speed = 20;
  wall.range = 12;
  wall.lane_change = 0.5;
  Random random(4);
  std::vector<Moment> record;
  const Result result = driveRandom(wall, CarDesign{}, random, &record);
  check(result.crashed, "no crash into a sudden obstacle", result.closest);
  double hardest = 0;
  for (const Moment& moment : record) {
    hardest = std::max(hardest, moment.ego_braking);
  }
  check(hardest <= wall.grip * 9.81 + 1e-9, "braked harder than the road allows", hardest);
  check(result.impact_speed < 20, "the brakes took off no speed", result.impact_speed);
}

void watchingBrakesPreventsCrashes() {
  CutIn braking = harmless();
  braking.lead_braking = 5;
  Random random(5);
  int without = 0, with = 0;
  for (int turn = 0; turn < 200; ++turn) {
    without += driveRandom(braking, firstCar().car, random).crashed;
    with += driveRandom(braking, CarDesign{}, random).crashed;
  }
  check(without > 150, "the first car avoids the crash", without);
  check(with == 0, "the better car crashes", with);
}

void aCarThatHandsOverDoesNotCrash() {
  CutIn blind = harmless();
  blind.visibility = 0.4;
  blind.lead_braking = 8;
  CarDesign careful;
  careful.least_visibility = 0.6;
  Random random(6);
  check(!driveRandom(blind, careful, random).crashed, "crashed although it was not driving", 0);
}

void theSameSeedCountsTheSame() {
  const Estimate one = countCrashes(firstCar(), 100000, 8, 1);
  const Estimate two = countCrashes(firstCar(), 100000, 8, 2);
  check(one.crashes.size() == two.crashes.size(), "threads change the count",
        double(one.crashes.size()) - double(two.crashes.size()));
}

void allMethodsAgree() {
  const Estimate counted = countCrashes(firstCar(), 1500000, 9, 2);
  const Estimate focused = focusRepeatedly(firstCar(), 60000, 9, 2);
  double levels = 0;
  for (int run = 0; run < 12; ++run) {
    levels += climbDownLevels(firstCar(), 50 + run).probability / 12;
  }
  const double apart = std::abs(counted.probability - focused.probability);
  const double expected = std::hypot(counted.probability * counted.relative_error,
                                     focused.probability * focused.relative_error);
  check(apart < 3 * expected, "focus and count differ by this many errors", apart / expected);
  check(std::abs(levels / counted.probability - 1) < 0.2, "levels are off",
        levels / counted.probability);
}

void rareCrashesAreFoundEveryTime() {
  for (int seed = 1; seed <= 4; ++seed) {
    const double found = focusOnCrashes(betterCar(), 60000, seed, {}, 2).probability;
    check(found > 2.6e-5 && found < 3.4e-5, "one run is off", found);
  }
}

// The density of the heavy-tailed mixture has to match its draws, or every weight is wrong.
void theMixtureHasTheDensityOfItsDraws() {
  Random random(12);
  const Mixture mixture = Mixture::standard();
  constexpr int kDraws = 200000;
  double sum = 0;
  for (int draw = 0; draw < kDraws; ++draw) {
    const Dice dice = mixture.draw(random);
    double square = 0;
    for (const double value : dice) {
      square += value * value;
    }
    const double wanted = std::exp(-0.5 * square) / std::pow(2 * 3.14159265358979, 4);
    sum += wanted / std::exp(mixture.logDensity(dice)) / kDraws;
  }
  check(std::abs(sum - 1) < 0.02, "weights do not add up to one", sum);
}

void aBellCurveMixtureFitsItsPoints() {
  Random random(11);
  std::vector<Dice> points;
  for (int point = 0; point < 6000; ++point) {
    Dice dice;
    for (double& value : dice) {
      value = 0.5 * random.normal();
    }
    dice[0] += point % 3 ? 4 : -4;
    points.push_back(dice);
  }
  Mixture mixture;
  mixture.fit(points, std::vector<double>(points.size(), 1), 2, random);
  check(mixture.parts().size() == 2, "wrong number of parts", double(mixture.parts().size()));
  double right = 0;
  for (const Mixture::Part& part : mixture.parts()) {
    right += part.center[0] > 0 ? part.share : 0;
  }
  check(std::abs(right - 2.0 / 3) < 0.03, "the two groups were not told apart", right);
}
}  // namespace

int main() {
  const std::vector<std::pair<const char*, void (*)()>> tests = {
      {"quantileUndoesShare", quantileUndoesShare},
      {"diceGiveBackTheirCutIn", diceGiveBackTheirCutIn},
      {"trafficHasTheRightShares", trafficHasTheRightShares},
      {"harmlessCutInsStayHarmless", harmlessCutInsStayHarmless},
      {"brakesStopAsPhysicsSays", brakesStopAsPhysicsSays},
      {"watchingBrakesPreventsCrashes", watchingBrakesPreventsCrashes},
      {"aCarThatHandsOverDoesNotCrash", aCarThatHandsOverDoesNotCrash},
      {"theSameSeedCountsTheSame", theSameSeedCountsTheSame},
      {"theMixtureHasTheDensityOfItsDraws", theMixtureHasTheDensityOfItsDraws},
      {"aBellCurveMixtureFitsItsPoints", aBellCurveMixtureFitsItsPoints},
      {"allMethodsAgree", allMethodsAgree},
      {"rareCrashesAreFoundEveryTime", rareCrashesAreFoundEveryTime}};
  std::string report;
  size_t failures = 0;
  for (const auto& [name, test] : tests) {
    passed = true;
    const auto begin = std::chrono::steady_clock::now();
    test();
    const double seconds =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - begin).count();
    failures += !passed;
    char line[160];
    std::snprintf(line, sizeof line, "%-40s %s  (%.1f s)\n", name, passed ? "PASS" : "FAIL",
                  seconds);
    std::printf("%s", line);
    report += line;
  }
  std::printf("%zu of %zu tests passed\n", tests.size() - failures, tests.size());
  if (FILE* file = std::fopen("results/tests_engine.txt", "w")) {
    std::fputs(report.c_str(), file);
    std::fclose(file);
  }
  return failures ? 1 : 0;
}
