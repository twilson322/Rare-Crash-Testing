// Estimates how often a car design crashes when another car cuts in.
// Example: estimate --method focus --drives 200000 --looks 2 --least-visibility 0.6
#include "crash/estimate.hpp"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <thread>

using namespace crash;

namespace {
struct Options {
  Setup setup;
  std::string method = "focus";
  long drives = 200000;
  unsigned long seed = 1;
};

bool readOptions(int argc, char** argv, Options& options) {
  for (int argument = 1; argument < argc; ++argument) {
    const auto is = [&](const char* flag) { return std::strcmp(argv[argument], flag) == 0; };
    CarDesign& car = options.setup.car;
    if (is("--ignores-brakes")) {
      car.watches_brakes = false;
      continue;
    }
    if (argument + 1 >= argc) {
      return false;
    }
    const char* value = argv[argument + 1];
    if (is("--method")) {
      options.method = value;
    } else if (is("--drives")) {
      options.drives = std::atol(value);
    } else if (is("--seed")) {
      options.seed = std::strtoul(value, nullptr, 10);
    } else if (is("--looks")) {
      car.looks_needed = std::atoi(value);
    } else if (is("--time-gap")) {
      car.time_gap = std::atof(value);
    } else if (is("--reaction")) {
      car.reaction = std::atof(value);
    } else if (is("--least-visibility")) {
      car.least_visibility = std::atof(value);
    } else {
      return false;
    }
    ++argument;
  }
  return options.drives > 0;
}
}  // namespace

int main(int argc, char** argv) {
  Options options;
  if (!readOptions(argc, argv, options)) {
    std::fprintf(
        stderr,
        "estimate [--method count|focus|levels] [--drives n] [--seed n] [--ignores-brakes] "
        "[--looks n] [--time-gap s] [--reaction s] [--least-visibility 0..1]\n");
    return 1;
  }
  const int threads = int(std::max(1u, std::thread::hardware_concurrency()));
  const Estimate estimate =
      options.method == "count" ? countCrashes(options.setup, options.drives, options.seed, threads)
      : options.method == "levels"
          ? climbDownLevels(options.setup, options.seed)
          : focusRepeatedly(options.setup, options.drives / kSearches, options.seed, threads);
  std::printf("%.3g crashes per cut-in, 95%% sure of %.3g to %.3g, from %ld drives\n",
              estimate.probability, std::max(0.0, estimate.low()), estimate.high(),
              estimate.drives);
}
