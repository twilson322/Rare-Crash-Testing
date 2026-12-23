#pragma once
#include <array>

namespace crash {

// Everything that describes one cut-in before it starts. Range and closing speed are those at the
// moment the other car crosses the line, as in the recorded lane changes.
struct CutIn {
  double ego_speed;      // m/s, the automated car
  double range;          // m between the bumpers
  double closing_speed;  // m/s, how much faster the automated car is
  double lane_change;    // s to move over by one lane
  double lead_braking;   // m/s2, how hard the other car brakes once it is in
  double braking_after;  // s from the start of the lane change to that braking
  double grip;           // friction of the road, about 0.9 when dry
  double visibility;     // 1 in clear air, lower in rain and spray
};
constexpr int kInputs = 8;

// How people drive on highways. The shapes follow published recordings, the numbers are
// assumptions.
struct Traffic {
  double speed_mean = 30, speed_spread = 3;       // m/s
  double range_median = 32, range_spread = 0.45;  // m, and the spread of its logarithm
  // The inverse of the time to collision is close to exponential in 173,692 recorded lane changes
  // (Zhao and others, 2017).
  double inverse_time_mean = 0.035;                           // 1/s
  double lane_change_median = 5.0, lane_change_spread = 0.3;  // s, and of its logarithm
  // Few drivers brake right after they merge.
  double braking_share = 0.03, braking_mean = 1.6;  // m/s2
};

// The estimators work with eight independent standard normal numbers. This turns them into a cut-in
// that is as likely as it is in the assumed traffic.
using Dice = std::array<double, kInputs>;
CutIn drawnFrom(const Dice& dice, const Traffic& traffic = {});
// The dice that give this cut-in, for scoring one that a person made up.
Dice diceFor(const CutIn& cut_in, const Traffic& traffic = {});

}  // namespace crash
