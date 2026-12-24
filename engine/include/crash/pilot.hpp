#pragma once
#include <algorithm>
#include <array>
#include <cmath>

#include "crash/random.hpp"

namespace crash {

// The automated car: its sensors, its adaptive cruise control and its emergency brake.
struct CarDesign {
  // Sensors look every 50 ms.
  double clear_range = 110;  // m at which half the looks see a car in clear air
  double best_detection = 0.98;
  double range_noise = 0.25;    // m
  double rate_noise = 0.25;     // m/s
  double side_noise = 0.12;     // m
  int looks_needed = 3;         // of the last five before the car believes what it sees
  double least_visibility = 0;  // below this it hands over to the driver and is not driving
  // Between seeing and braking.
  double reaction = 0.15;   // s
  double brake_lag = 0.15;  // s for the brakes to build up
  // Adaptive cruise control.
  double time_gap = 1.5;       // s to the car ahead
  double comfort_braking = 3;  // m/s2, the most it may use
  // Emergency brake. It acts when stopping in time would take this much braking, or when a crash is
  // this close.
  bool watches_brakes = true;                      // counts how hard the car ahead is braking
  double partial_need = 3.0, full_need = 4.5;      // m/s2
  double partial_time = 1.8, full_time = 1.1;      // s
  double partial_braking = 5, full_braking = 9.5;  // m/s2
};

constexpr double kStep = 0.05;   // s
constexpr double kLongest = 12;  // s
constexpr int kSteps = 240;
constexpr int kNoisePerStep = 4;
constexpr double kCarLength = 4.8, kCarWidth = 1.9, kLaneWidth = 3.6;  // m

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

// The computer of the automated car. It sees the other car through its imperfect sensors and says
// how hard to brake.
class Pilot {
 public:
  struct Truth {
    double gap, rate, side, own_speed;  // rate is negative while the other car gets closer
  };

  Pilot(const CarDesign& car, double visibility)
      : car_(car),
        track_(car),
        brain_(car),
        visibility_(visibility),
        delay_(std::min(kMostDelay - 1, int(std::lround(car.reaction / kStep)))) {}

  // Takes one look, every kStep seconds, and returns the braking after the reaction time, in m/s2.
  // Every call of `noise` returns the next standard normal number.
  template <class Noise>
  double braking(const Truth& truth, Noise&& noise) {
    const double reach = car_.clear_range * visibility_;
    const double chance =
        car_.best_detection * visibility_ / (1 + std::exp((truth.gap - reach) / 12));
    seen_ = normalShare(noise()) < chance;
    const double gap = truth.gap + car_.range_noise * noise();
    const double rate = truth.rate + car_.rate_noise * noise();
    const double side = truth.side + car_.side_noise * noise();
    track_.look(seen_, gap, rate, side, truth.own_speed);
    wanted_[step_ % kMostDelay] = brain_.braking(track_, truth.own_speed);
    const double command = step_ >= delay_ ? wanted_[(step_ - delay_) % kMostDelay] : 0;
    ++step_;
    return command;
  }
  bool sees() const { return seen_; }
  bool believes() const { return track_.believed(); }
  bool emergency() const { return brain_.emergency(); }

 private:
  static constexpr int kMostDelay = 32;
  const CarDesign& car_;
  Track track_;
  Brain brain_;
  double visibility_;
  int delay_;
  int step_ = 0;
  bool seen_ = false;
  std::array<double, kMostDelay> wanted_{};
};

}  // namespace crash
