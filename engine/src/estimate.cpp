#include "crash/estimate.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <functional>
#include <limits>
#include <mutex>
#include <numeric>
#include <thread>

namespace crash {
namespace {
constexpr double kLogRootTwoPi = 0.91893853320467274178;
constexpr double kPi = 3.14159265358979323846;
constexpr int kFreedom = 4;  // of Student's t, lower means heavier tails

Dice rolled(Random& random) {
  Dice dice;
  for (double& value : dice) {
    value = random.normal();
  }
  return dice;
}

double logTraffic(const Dice& dice) {
  double square = 0;
  for (const double value : dice) {
    square += value * value;
  }
  return -0.5 * square - kInputs * kLogRootTwoPi;
}

// Splits `count` drives into fixed blocks with seeds of their own, so that the result does not
// depend on the number of threads.
void inBlocks(long count, std::uint64_t seed, int threads,
              const std::function<void(Random&, long block, long size)>& work) {
  constexpr long kBlock = 20000;
  const long blocks = (count + kBlock - 1) / kBlock;
  std::atomic<long> next{0};
  const auto job = [&] {
    for (long block; (block = next++) < blocks;) {
      Random random(seed * 1000003 + std::uint64_t(block));
      work(random, block, std::min(kBlock, count - block * kBlock));
    }
  };
  std::vector<std::thread> helpers;
  for (int helper = 1; helper < threads; ++helper) {
    helpers.emplace_back(job);
  }
  job();
  for (std::thread& helper : helpers) {
    helper.join();
  }
}

// Lower Cholesky factor of a symmetric positive matrix.
std::array<double, kInputs * kInputs> rootOf(const std::array<double, kInputs * kInputs>& matrix) {
  std::array<double, kInputs * kInputs> root{};
  for (int row = 0; row < kInputs; ++row) {
    for (int column = 0; column <= row; ++column) {
      double left = matrix[row * kInputs + column];
      for (int k = 0; k < column; ++k) {
        left -= root[row * kInputs + k] * root[column * kInputs + k];
      }
      root[row * kInputs + column] =
          row == column ? std::sqrt(std::max(left, 1e-9)) : left / root[column * kInputs + column];
    }
  }
  return root;
}

double logDensityOf(const Mixture::Part& part, const Dice& dice) {
  double square = 0;
  Dice solved;
  for (int row = 0; row < kInputs; ++row) {
    double left = dice[row] - part.center[row];
    for (int k = 0; k < row; ++k) {
      left -= part.root[row * kInputs + k] * solved[k];
    }
    solved[row] = left / part.root[row * kInputs + row];
    square += solved[row] * solved[row];
  }
  return part.log_scale - 0.5 * (kFreedom + kInputs) * std::log1p(square / kFreedom);
}

double logScaleOf(const std::array<double, kInputs * kInputs>& root) {
  double scale = std::lgamma(0.5 * (kFreedom + kInputs)) - std::lgamma(0.5 * kFreedom) -
                 0.5 * kInputs * std::log(kFreedom * kPi);
  for (int k = 0; k < kInputs; ++k) {
    scale -= std::log(root[k * kInputs + k]);
  }
  return scale;
}
}  // namespace

Estimate countCrashes(const Setup& setup, long drives, std::uint64_t seed, int threads) {
  Estimate estimate;
  estimate.drives = drives;
  std::mutex mutex;
  inBlocks(drives, seed, threads, [&](Random& random, long, long size) {
    std::vector<Crash> found;
    for (long drive = 0; drive < size; ++drive) {
      const Dice dice = rolled(random);
      const Result result = driveRandom(drawnFrom(dice, setup.traffic), setup.car, random);
      if (result.crashed) {
        found.push_back({dice, 1, result.impact_speed});
      }
    }
    const std::lock_guard<std::mutex> lock(mutex);
    estimate.crashes.insert(estimate.crashes.end(), found.begin(), found.end());
  });
  const double count = double(estimate.crashes.size());
  estimate.probability = count / double(drives);
  estimate.relative_error = count > 0 ? 1 / std::sqrt(count) : 1;
  return estimate;
}

Mixture Mixture::standard() {
  Mixture mixture;
  Part part{1, {}, {}, 0};
  for (int k = 0; k < kInputs; ++k) {
    part.root[k * kInputs + k] = 1;
  }
  part.log_scale = logScaleOf(part.root);
  mixture.parts_.push_back(part);
  return mixture;
}

Dice Mixture::draw(Random& random) const {
  double pick = random.uniform();
  const Part* chosen = &parts_.back();
  for (const Part& part : parts_) {
    if (pick < part.share) {
      chosen = &part;
      break;
    }
    pick -= part.share;
  }
  Dice noise = rolled(random);
  double square = 0;
  for (int k = 0; k < kFreedom; ++k) {
    square += std::pow(random.normal(), 2);
  }
  for (double& value : noise) {
    value *= std::sqrt(kFreedom / square);
  }
  Dice dice = chosen->center;
  for (int row = 0; row < kInputs; ++row) {
    for (int k = 0; k <= row; ++k) {
      dice[row] += chosen->root[row * kInputs + k] * noise[k];
    }
  }
  return dice;
}

double Mixture::logDensity(const Dice& dice) const {
  double largest = -std::numeric_limits<double>::infinity();
  std::vector<double> logs;
  for (const Part& part : parts_) {
    logs.push_back(std::log(part.share) + logDensityOf(part, dice));
    largest = std::max(largest, logs.back());
  }
  double sum = 0;
  for (const double value : logs) {
    sum += std::exp(value - largest);
  }
  return largest + std::log(sum);
}

void Mixture::fit(const std::vector<Dice>& points, const std::vector<double>& weights, int parts,
                  Random& random) {
  constexpr int kRounds = 25;
  constexpr double kSmallestSpread = 0.05;  // added to every variance
  const double total = std::accumulate(weights.begin(), weights.end(), 0.0);
  const size_t count = points.size();

  // Every point starts in the part whose seed is nearest.
  std::vector<Dice> seeds;
  for (int part = 0; part < parts; ++part) {
    double pick = random.uniform() * total;
    size_t index = 0;
    while (index + 1 < count && pick > weights[index]) {
      pick -= weights[index++];
    }
    seeds.push_back(points[index]);
  }
  std::vector<double> belongs(count * parts);
  for (size_t point = 0; point < count; ++point) {
    int nearest = 0;
    double best = std::numeric_limits<double>::infinity();
    for (int part = 0; part < parts; ++part) {
      double distance = 0;
      for (int k = 0; k < kInputs; ++k) {
        distance += std::pow(points[point][k] - seeds[part][k], 2);
      }
      if (distance < best) {
        best = distance;
        nearest = part;
      }
    }
    belongs[point * parts + nearest] = 1;
  }

  for (int round = 0; round < kRounds; ++round) {
    parts_.clear();
    for (int part = 0; part < parts; ++part) {
      double share = 0;
      Dice center{};
      for (size_t point = 0; point < count; ++point) {
        const double weight = weights[point] * belongs[point * parts + part];
        share += weight;
        for (int k = 0; k < kInputs; ++k) {
          center[k] += weight * points[point][k];
        }
      }
      if (share < 1e-3 * total) {
        continue;
      }
      std::array<double, kInputs * kInputs> covariance{};
      for (double& value : center) {
        value /= share;
      }
      for (size_t point = 0; point < count; ++point) {
        const double weight = weights[point] * belongs[point * parts + part] / share;
        for (int row = 0; row < kInputs; ++row) {
          for (int column = 0; column <= row; ++column) {
            covariance[row * kInputs + column] += weight * (points[point][row] - center[row]) *
                                                  (points[point][column] - center[column]);
          }
        }
      }
      for (int k = 0; k < kInputs; ++k) {
        covariance[k * kInputs + k] += kSmallestSpread;
      }
      const auto root = rootOf(covariance);
      parts_.push_back({share / total, center, root, logScaleOf(root)});
    }
    double kept = 0;
    for (const Part& part : parts_) {
      kept += part.share;
    }
    for (Part& part : parts_) {
      part.share /= kept;
    }
    std::fill(belongs.begin(), belongs.end(), 0.0);
    for (size_t point = 0; point < count; ++point) {
      const double all = logDensity(points[point]);
      for (size_t part = 0; part < parts_.size(); ++part) {
        belongs[point * parts + part] = std::exp(std::log(parts_[part].share) +
                                                 logDensityOf(parts_[part], points[point]) - all);
      }
    }
  }
}

void Mixture::widen(double factor) {
  for (Part& part : parts_) {
    for (double& value : part.root) {
      value *= factor;
    }
    part.log_scale -= kInputs * std::log(factor);
  }
}

Estimate focusOnCrashes(const Setup& setup, long final_drives, std::uint64_t seed,
                        const FocusOptions& options, int threads, Mixture* learned) {
  Random random(seed * 7919 + 1);
  Mixture focus = Mixture::standard();
  Estimate estimate;

  std::vector<Dice> points;
  std::vector<double> weights;
  const auto relearn = [&] {
    focus.fit(points, weights, options.parts, random);
    focus.widen(options.widening);
    points.clear();
    weights.clear();
  };
  for (int scout = 0; scout < options.scouts; ++scout) {
    const Estimate found = climbDownLevels(setup, seed * 131 + scout);
    estimate.drives += found.drives;
    for (const Crash& crash : found.crashes) {
      points.push_back(crash.dice);
      weights.push_back(1.0 / found.crashes.size());
    }
  }
  if (points.empty()) {
    return estimate;
  }
  relearn();
  for (int round = 0; round < options.rounds; ++round) {
    for (int drive = 0; drive < options.learning_drives; ++drive) {
      const Dice dice = focus.draw(random);
      if (driveRandom(drawnFrom(dice, setup.traffic), setup.car, random).crashed) {
        points.push_back(dice);
        weights.push_back(std::exp(logTraffic(dice) - focus.logDensity(dice)));
      }
    }
    estimate.drives += options.learning_drives;
    relearn();
  }

  std::mutex mutex;
  double sum = 0, square = 0;
  inBlocks(final_drives, seed, threads, [&](Random& local, long, long size) {
    double block_sum = 0, block_square = 0;
    std::vector<Crash> found;
    for (long drive = 0; drive < size; ++drive) {
      const bool ordinary = local.uniform() < options.ordinary_share;
      const Dice dice = ordinary ? rolled(local) : focus.draw(local);
      const Result result = driveRandom(drawnFrom(dice, setup.traffic), setup.car, local);
      if (!result.crashed) {
        continue;
      }
      const double traffic = logTraffic(dice);
      const double weight =
          1 / (options.ordinary_share +
               (1 - options.ordinary_share) * std::exp(focus.logDensity(dice) - traffic));
      block_sum += weight;
      block_square += weight * weight;
      found.push_back({dice, weight, result.impact_speed});
    }
    const std::lock_guard<std::mutex> lock(mutex);
    sum += block_sum;
    square += block_square;
    estimate.crashes.insert(estimate.crashes.end(), found.begin(), found.end());
  });
  estimate.drives += final_drives;
  estimate.probability = sum / double(final_drives);
  const double variance = square / double(final_drives) - std::pow(estimate.probability, 2);
  if (sum > 0) {
    estimate.relative_error = std::sqrt(variance / double(final_drives)) / estimate.probability;
  }
  if (learned) {
    *learned = focus;
  }
  return estimate;
}

Estimate focusRepeatedly(const Setup& setup, long final_drives, std::uint64_t seed, int threads) {
  constexpr double kErrorsWide = 2.776;  // of Student's t for five runs
  static_assert(kSearches == 5);
  Estimate all;
  double square = 0;
  for (int run = 0; run < kSearches; ++run) {
    Estimate one = focusOnCrashes(setup, final_drives, seed * kSearches + run, {}, threads);
    all.probability += one.probability / kSearches;
    square += one.probability * one.probability / kSearches;
    all.drives += one.drives;
    for (Crash& crash : one.crashes) {
      crash.weight /= kSearches;
      all.crashes.push_back(crash);
    }
  }
  const double spread = std::sqrt(std::max(0.0, square - all.probability * all.probability));
  all.relative_error =
      all.probability > 0 ? spread / std::sqrt(kSearches - 1.0) / all.probability : 1;
  all.errors_wide = kErrorsWide;
  return all;
}

Estimate climbDownLevels(const Setup& setup, std::uint64_t seed, const LevelOptions& options,
                         std::vector<double>* levels) {
  constexpr int kNoise = kSteps * kNoisePerStep;
  constexpr int kMostLevels = 14;
  struct State {
    Dice dice;
    std::vector<double> noise;
    Result result;
  };
  Random random(seed * 104729 + 3);
  const int count = options.drives_per_level;
  const int kept = std::max(2, int(options.kept_share * count));
  Estimate estimate;

  std::vector<State> states(count);
  for (State& state : states) {
    state.dice = rolled(random);
    state.noise.resize(kNoise);
    for (double& value : state.noise) {
      value = random.normal();
    }
    state.result = driveWith(drawnFrom(state.dice, setup.traffic), setup.car, state.noise.data());
  }
  estimate.drives = count;
  double probability = 1;
  double error_square = 0;

  for (int depth = 0; depth < kMostLevels; ++depth) {
    std::sort(states.begin(), states.end(),
              [](const State& a, const State& b) { return a.result.margin() < b.result.margin(); });
    const int crashed = int(std::count_if(states.begin(), states.end(),
                                          [](const State& s) { return s.result.crashed; }));
    const bool last = crashed >= kept;
    const double level = last ? 0 : states[kept].result.margin();
    const double share = last ? double(crashed) / count : double(kept) / count;
    probability *= share;
    // Drives that descend from one another repeat each other, which makes the spread a few times
    // larger than for independent ones.
    constexpr double kRelated = 3;
    error_square += (depth == 0 ? 1 : 1 + kRelated) * (1 - share) / (share * count);
    if (levels) {
      levels->push_back(level);
    }
    if (last) {
      for (int k = 0; k < crashed; ++k) {
        estimate.crashes.push_back(
            {states[k].dice, probability * count / crashed, states[k].result.impact_speed});
      }
      break;
    }
    const std::vector<State> parents(states.begin(), states.begin() + kept);
    const double keep = std::sqrt(1 - options.step * options.step);
    for (int chain = 0, index = 0; index < count; ++chain) {
      State state = parents[chain % kept];
      for (int link = 0; link < (count + kept - 1) / kept && index < count; ++link) {
        for (int move = 0; move < options.moves; ++move) {
          State trial = state;
          for (double& value : trial.dice) {
            value = keep * value + options.step * random.normal();
          }
          for (double& value : trial.noise) {
            value = keep * value + options.step * random.normal();
          }
          trial.result =
              driveWith(drawnFrom(trial.dice, setup.traffic), setup.car, trial.noise.data());
          ++estimate.drives;
          if (trial.result.margin() <= level) {
            state = std::move(trial);
          }
        }
        states[index++] = state;
      }
    }
  }
  estimate.probability = estimate.crashes.empty() ? 0 : probability;
  estimate.relative_error = std::sqrt(error_square);
  return estimate;
}

Dice likeliestCrash(const Setup& setup, std::uint64_t seed) {
  constexpr int kTries = 60, kRounds = 400, kFewChecks = 9, kManyChecks = 300;
  Random random(seed);
  const auto crashesMostly = [&](const Dice& dice, int checks) {
    int crashes = 0;
    for (int check = 0; check < checks; ++check) {
      crashes += driveRandom(drawnFrom(dice, setup.traffic), setup.car, random).crashed;
    }
    return 2 * crashes > checks;
  };
  // A few checks alone would let a lucky cut-in through sooner or later.
  const auto usuallyCrashes = [&](const Dice& dice) {
    return crashesMostly(dice, kFewChecks) && crashesMostly(dice, kManyChecks);
  };
  const auto length = [](const Dice& dice) {
    return std::inner_product(dice.begin(), dice.end(), dice.begin(), 0.0);
  };
  Mixture focus;
  const Estimate known = focusOnCrashes(setup, 40000, seed, {}, 1, &focus);
  Dice best{};
  double shortest = std::numeric_limits<double>::infinity();
  for (const Crash& crash : known.crashes) {
    if (length(crash.dice) < shortest && usuallyCrashes(crash.dice)) {
      best = crash.dice;
      shortest = length(crash.dice);
    }
  }
  double step = 0.4;
  for (int round = 0; round < kRounds; ++round) {
    bool better = false;
    for (int attempt = 0; attempt < kTries && !better; ++attempt) {
      Dice trial;
      for (int k = 0; k < kInputs; ++k) {
        trial[k] = best[k] * (1 - 0.1 * step) + step * random.normal() * 0.5;
      }
      if (length(trial) < shortest && usuallyCrashes(trial)) {
        best = trial;
        shortest = length(trial);
        better = true;
      }
    }
    if (!better) {
      step *= 0.7;
    }
    if (step < 0.01) {
      break;
    }
  }
  return best;
}

}  // namespace crash
