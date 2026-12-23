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

// What the car believes about the one in front, built up from noisy looks.
class Track {
 public:
  Track(const CarDesign& car) : car_(car) {}

  void look(bool seen, double gap, double rate, double side, double own_speed) {
    looks_ = ((looks_ << 1) | unsigned(seen)) & 0x1F;
    if (started_) {
      gap_ += kStep * (lead_speed_ - own_speed);
      lead_speed_ -= kStep * lead_braking_;
      side_ += kStep * side_rate_;
    }
    if (seen && !started_) {
      gap_ = gap;
      lead_speed_ = own_speed + rate;
      side_ = side;
      started_ = true;
    } else if (seen) {
      gap_ += 0.4 * (gap - gap_);
      const double faster = own_speed + rate - lead_speed_;
      lead_speed_ += 0.45 * faster;
      lead_braking_ -= 0.07 / kStep * faster;
      const double miss = side - side_;
      side_ += 0.35 * miss;
      side_rate_ += 0.08 / kStep * miss;
    }
    if (looks_ == 0) {
      started_ = believed_ = false;
      side_rate_ = lead_braking_ = 0;
    }
    if (__builtin_popcount(looks_) >= car_.looks_needed) {
      believed_ = true;
    }
  }
  bool believed() const { return believed_; }
  double gap() const { return gap_; }
  double leadSpeed() const { return lead_speed_; }
  double leadBraking() const { return lead_braking_; }  // m/s2
  // Whether the other car is in the way or will be within a moment.
  bool inTheWay() const {
    constexpr double kAhead = 0.6;  // s
    constexpr double kSpare = 0.2;  // m
    const double soon = side_ + kAhead * std::min(side_rate_, 0.0);
    return believed_ && std::min(std::abs(side_), std::abs(soon)) < kCarWidth + kSpare;
  }

 private:
  const CarDesign& car_;
  unsigned looks_ = 0;
  bool started_ = false, believed_ = false;
  double gap_ = 0, lead_speed_ = 0, lead_braking_ = 0, side_ = 0, side_rate_ = 0;
};

// Braking the car asks for, in m/s2.
class Brain {
 public:
  Brain(const CarDesign& car) : car_(car) {}

  double braking(const Track& track, double speed) {
    if (!track.inTheWay()) {
      stage_ = 0;
      return 0;
    }
    constexpr double kStandstill = 2;  // m to keep when stopped
    const double closing = std::max(0.0, speed - track.leadSpeed());
    const double room = std::max(0.1, track.gap() - 1);
    constexpr double kSurelyBraking = 1.5;  // m/s2, above the noise of the estimate
    const bool lead_brakes = car_.watches_brakes && track.leadBraking() > kSurelyBraking;
    const double need = (lead_brakes ? track.leadBraking() : 0) + closing * closing / (2 * room);
    const double time_left = closing > 0.1 ? track.gap() / closing : 1e9;
    if (need > car_.full_need || time_left < car_.full_time) {
      stage_ = 2;
    } else if (need > car_.partial_need || time_left < car_.partial_time) {
      stage_ = std::max(stage_, 1);
    } else if (closing < 0.5) {
      stage_ = 0;
    }
    const double short_by = kStandstill + car_.time_gap * speed - track.gap();
    const double cruise =
        std::clamp(0.12 * short_by + 0.6 * (speed - track.leadSpeed()), 0.0, car_.comfort_braking);
    return std::max(cruise, stage_ == 2   ? car_.full_braking
                            : stage_ == 1 ? car_.partial_braking
                                          : 0.0);
  }
  bool emergency() const { return stage_ > 0; }

 private:
  const CarDesign& car_;
  int stage_ = 0;
};
}  // namespace

template <class Noise>
Result drive(const CutIn& cut_in, const CarDesign& car, Noise&& noise,
             std::vector<Moment>* record) {
  Result result;
  if (cut_in.visibility < car.least_visibility) {
    return result;
  }
  Track track(car);
  Brain brain(car);
  constexpr int kMostDelay = 32;
  double wanted[kMostDelay] = {};
  const int delay = std::min(kMostDelay - 1, int(std::lround(car.reaction / kStep)));
  const double lag = 1 - std::exp(-kStep / car.brake_lag);
  const double reach = car.clear_range * cut_in.visibility;
  // The simulation starts half a lane change earlier, when the other car begins to move over.
  double gap = cut_in.range + 0.5 * cut_in.lane_change * cut_in.closing_speed;
  double speed = cut_in.ego_speed;
  double lead_speed = cut_in.ego_speed - cut_in.closing_speed;
  double braking = 0;

  for (int step = 0; step < kSteps; ++step) {
    const double time = step * kStep;
    const double side = kLaneWidth * (1 - smoothShare(time / cut_in.lane_change));
    const double rate = lead_speed - speed;
    const bool in_the_way = side < kCarWidth;

    const double chance =
        car.best_detection * cut_in.visibility / (1 + std::exp((gap - reach) / 12));
    const double detection_draw = noise();
    const double gap_seen = gap + car.range_noise * noise();
    const double rate_seen = rate + car.rate_noise * noise();
    const double side_seen = side + car.side_noise * noise();
    const bool seen = normalShare(detection_draw) < chance;
    track.look(seen, gap_seen, rate_seen, side_seen, speed);
    wanted[step % kMostDelay] = brain.braking(track, speed);
    const double command = step >= delay ? wanted[(step - delay) % kMostDelay] : 0;

    braking += lag * (std::min(command, cut_in.grip * kGravity) - braking);
    const double lead_braking = time >= cut_in.braking_after && in_the_way
                                    ? std::min(cut_in.lead_braking, cut_in.grip * kGravity)
                                    : 0;
    if (record) {
      record->push_back(
          {time, gap, side, speed, lead_speed, braking, seen, track.believed(), brain.emergency()});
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
