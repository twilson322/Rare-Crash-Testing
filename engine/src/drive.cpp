#include "crash/drive.hpp"

#include <algorithm>
#include <cmath>

namespace crash {
namespace {
constexpr double kGravity = 9.81;

double smoothShare(double share) {
  const double x = std::clamp(share, 0.0, 1.0);
  return x * x * x * (10 + x * (6 * x - 15));
}

}  // namespace

double sideAt(const CutIn& cut_in, double time) {
  return kLaneWidth * (1 - smoothShare(time / cut_in.lane_change));
}

template <class Noise>
Result drive(const CutIn& cut_in, const CarDesign& car, Noise&& noise,
             std::vector<Moment>* record) {
  Result result;
  if (cut_in.visibility < car.least_visibility) {
    return result;
  }
  Pilot pilot(car, cut_in.visibility);
  const double lag = 1 - std::exp(-kStep / car.brake_lag);
  // The simulation starts half a lane change earlier, when the other car begins to move over.
  double gap = cut_in.range + 0.5 * cut_in.lane_change * cut_in.closing_speed;
  double speed = cut_in.ego_speed;
  double lead_speed = cut_in.ego_speed - cut_in.closing_speed;
  double braking = 0;

  for (int step = 0; step < kSteps; ++step) {
    const double time = step * kStep;
    const double side = sideAt(cut_in, time);
    const double rate = lead_speed - speed;
    const bool in_the_way = side < kCarWidth;

    const double command = pilot.braking({gap, rate, side, speed}, noise);
    braking += lag * (std::min(command, cut_in.grip * kGravity) - braking);
    const double lead_braking = time >= cut_in.braking_after && in_the_way
                                    ? std::min(cut_in.lead_braking, cut_in.grip * kGravity)
                                    : 0;
    if (record) {
      record->push_back({time, gap, side, speed, lead_speed, braking, pilot.sees(),
                         pilot.believes(), pilot.emergency()});
    }
    const double next_speed = std::max(0.0, speed - kStep * braking);
    const double next_lead = std::max(0.0, lead_speed - kStep * lead_braking);
    gap += 0.5 * kStep * (lead_speed + next_lead - speed - next_speed);
    speed = next_speed;
    lead_speed = next_lead;

    if (in_the_way) {
      const double closing = std::max(0.0, speed - lead_speed);
      result.closest = std::min(result.closest, gap);
      result.hardest_need =
          std::max(result.hardest_need, closing * closing / (2 * std::max(gap, 0.05)));
      if (gap <= 0) {
        result.crashed = true;
        result.impact_speed = std::max(0.01, speed - lead_speed);
        break;
      }
    } else if (gap < -2 * kCarLength) {
      break;  // the automated car has passed before the other one moved over
    }
    // Once the other car has merged, will not brake any more and is not getting closer, all is
    // well.
    const bool lead_done = cut_in.lead_braking == 0 || lead_speed == 0;
    if (time > cut_in.lane_change && lead_done && lead_speed >= speed) {
      break;
    }
  }
  return result;
}

Result driveRandom(const CutIn& cut_in, const CarDesign& car, Random& random,
                   std::vector<Moment>* record) {
  return drive(cut_in, car, [&] { return random.normal(); }, record);
}

Result driveWith(const CutIn& cut_in, const CarDesign& car, const double* noise) {
  return drive(cut_in, car, [&] { return *noise++; });
}

}  // namespace crash
