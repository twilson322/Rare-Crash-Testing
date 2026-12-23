#include "crash/scenario.hpp"

#include <algorithm>
#include <cmath>

#include "crash/random.hpp"

namespace crash {
namespace {
constexpr double kHardestBraking = 8;                         // m/s2
constexpr double kBrakingEarliest = 0.5, kBrakingLatest = 5;  // s

struct Weather {
  double share, low, high;  // of all driving, and its range of values
};
constexpr Weather kGrip[] = {{0.004, 0.15, 0.30}, {0.146, 0.45, 0.65}, {0.85, 0.75, 1.0}};
constexpr Weather kVisibility[] = {{0.01, 0.35, 0.6}, {0.14, 0.6, 0.9}, {0.85, 0.9, 1.0}};

double valueAt(const Weather (&parts)[3], double share) {
  double below = 0;
  for (const Weather& part : parts) {
    if (share <= below + part.share || &part == &parts[2]) {
      return part.low + (part.high - part.low) * std::min(1.0, (share - below) / part.share);
    }
    below += part.share;
  }
  return parts[2].high;
}

double shareAt(const Weather (&parts)[3], double value) {
  double below = 0;
  for (const Weather& part : parts) {
    if (value <= part.high) {
      const double inside = std::clamp((value - part.low) / (part.high - part.low), 0.0, 1.0);
      return below + part.share * inside;
    }
    below += part.share;
  }
  return 1;
}

double keptInside(double share) {
  return std::clamp(share, 1e-12, 1 - 1e-12);
}
}  // namespace

CutIn drawnFrom(const Dice& dice, const Traffic& traffic) {
  CutIn cut_in;
  cut_in.ego_speed = std::clamp(traffic.speed_mean + traffic.speed_spread * dice[0], 15.0, 45.0);
  cut_in.range = traffic.range_median * std::exp(traffic.range_spread * dice[1]);
  const double inverse_time = -traffic.inverse_time_mean * std::log(normalShare(-dice[2]));
  cut_in.closing_speed = std::min(inverse_time * cut_in.range, cut_in.ego_speed - 5);
  cut_in.lane_change = traffic.lane_change_median * std::exp(traffic.lane_change_spread * dice[3]);
  const double braking = normalShare(-dice[4]) / traffic.braking_share;
  cut_in.lead_braking =
      braking < 1 ? std::min(-traffic.braking_mean * std::log(braking), kHardestBraking) : 0;
  cut_in.braking_after =
      kBrakingEarliest + (kBrakingLatest - kBrakingEarliest) * normalShare(dice[5]);
  cut_in.grip = valueAt(kGrip, normalShare(dice[6]));
  cut_in.visibility = valueAt(kVisibility, normalShare(dice[7]));
  return cut_in;
}

Dice diceFor(const CutIn& cut_in, const Traffic& traffic) {
  Dice dice;
  dice[0] = (cut_in.ego_speed - traffic.speed_mean) / traffic.speed_spread;
  dice[1] = std::log(cut_in.range / traffic.range_median) / traffic.range_spread;
  const double inverse_time = std::max(0.0, cut_in.closing_speed / cut_in.range);
  dice[2] = -normalQuantile(keptInside(std::exp(-inverse_time / traffic.inverse_time_mean)));
  dice[3] = std::log(cut_in.lane_change / traffic.lane_change_median) / traffic.lane_change_spread;
  dice[4] = cut_in.lead_braking > 0
                ? -normalQuantile(keptInside(traffic.braking_share *
                                             std::exp(-cut_in.lead_braking / traffic.braking_mean)))
                : 0;
  dice[5] = normalQuantile(
      keptInside((cut_in.braking_after - kBrakingEarliest) / (kBrakingLatest - kBrakingEarliest)));
  dice[6] = normalQuantile(keptInside(shareAt(kGrip, cut_in.grip)));
  dice[7] = normalQuantile(keptInside(shareAt(kVisibility, cut_in.visibility)));
  return dice;
}

}  // namespace crash
