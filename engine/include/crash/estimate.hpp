#pragma once
#include <cstdint>
#include <vector>

#include "crash/drive.hpp"

namespace crash {

struct Setup {
  CarDesign car;
  Traffic traffic;
};

// One crash a method found, with how much it counts for. The weights of all crashes, divided by the
// number of drives, add up to the crash probability.
struct Crash {
  Dice dice;
  double weight, impact_speed;
};

struct Estimate {
  double probability = 0;
  double relative_error = 1;  // standard error divided by the probability
  long drives = 0;            // simulated in total, including those spent on learning where to look
  double errors_wide = 1.96;  // standard errors on each side that hold the answer 95% of the time
  std::vector<Crash> crashes;

  double reach() const { return errors_wide * relative_error; }
  double low() const { return probability * (1 - reach()); }
  double high() const { return probability * (1 + reach()); }
};

// Drives at random, as in traffic, and counts.
Estimate countCrashes(const Setup& setup, long drives, std::uint64_t seed, int threads = 1);

// Several bell curves in the space of the eight dice, with heavier tails than ordinary ones
// (Student's t), so that unusual kinds of crash are still tried now and then.
class Mixture {
 public:
  struct Part {
    double share;
    Dice center;
    std::array<double, kInputs * kInputs> root;  // lower Cholesky factor of the covariance
    double log_scale;                            // log of the density at the center
  };

  static Mixture standard();
  Dice draw(Random& random) const;
  double logDensity(const Dice& dice) const;
  // Moves the parts onto weighted points with a few rounds of expectation maximization.
  void fit(const std::vector<Dice>& points, const std::vector<double>& weights, int parts,
           Random& random);
  void widen(double factor);
  const std::vector<Part>& parts() const { return parts_; }

 private:
  std::vector<Part> parts_;
};

struct LevelOptions {
  int drives_per_level = 2000;
  double kept_share = 0.1;
  double step = 0.35;  // how far each new drive may differ from the one it comes from
  int moves = 2;       // tries between two drives that are kept
};
// Subset simulation (Au and Beck, 2001). It splits the rare event into steps that are each likely:
// first a little hard braking, then more, and so on up to a crash. Sensor errors are varied too.
Estimate climbDownLevels(const Setup& setup, std::uint64_t seed, const LevelOptions& options = {},
                         std::vector<double>* levels = nullptr);

struct FocusOptions {
  int scouts = 6;  // runs of climbDownLevels that look for places where crashes happen
  int parts = 6;
  int rounds = 4;
  int learning_drives = 12000;  // in each round
  double widening = 1.2;        // of every spread, so that the edges of a crash region are seen too
  double ordinary_share = 0.1;  // of the final drives still come from plain traffic
};
// Importance sampling. Scouts find where crashes happen, a few rounds learn the shape of those
// places (the cross-entropy method, Rubinstein and Kroese, 2004), and the final drives go mostly
// there. Each crash then counts for less, by exactly as much as it was made more likely.
Estimate focusOnCrashes(const Setup& setup, long final_drives, std::uint64_t seed,
                        const FocusOptions& options = {}, int threads = 1,
                        Mixture* learned = nullptr);

// Runs the whole search several times and averages. One search can miss a rare kind of crash
// without noticing. How far the runs lie apart shows that, so the range comes from there.
constexpr int kSearches = 5;
Estimate focusRepeatedly(const Setup& setup, long final_drives, std::uint64_t seed,
                         int threads = 1);

// The crash that is most likely to happen: the shortest set of dice that still crashes with typical
// sensor errors, found by a simple evolution strategy.
Dice likeliestCrash(const Setup& setup, std::uint64_t seed);

}  // namespace crash
