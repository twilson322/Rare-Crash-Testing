// Runs the studies and writes each to results/<name>.json. Usage: study [name ...]
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <functional>
#include <numeric>
#include <sstream>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "crash/cars.hpp"
#include "crash/estimate.hpp"

using namespace crash;

namespace {
constexpr long kFocusDrives = 200000;
constexpr long kRunDrives = 60000;  // in each run of focusRepeatedly

int threads() {
  return int(std::max(1u, std::thread::hardware_concurrency()));
}

class Row {
 public:
  Row& add(const char* key, double value) { return raw(key, number(value)); }
  Row& add(const char* key, const std::string& value) { return raw(key, "\"" + value + "\""); }
  Row& add(const char* key, const std::vector<double>& values) {
    std::string list;
    for (const double value : values) {
      list += (list.empty() ? "" : ", ") + number(value);
    }
    return raw(key, "[" + list + "]");
  }
  Row& add(const Estimate& estimate) {
    return add("probability", estimate.probability)
        .add("relative_error", estimate.relative_error)
        .add("reach", estimate.reach())
        .add("drives", double(estimate.drives))
        .add("crashes", double(estimate.crashes.size()));
  }
  std::string text() const { return "{" + out_ + "}"; }

 private:
  static std::string number(double value) {
    std::ostringstream out;
    out.precision(7);
    out << value;
    return out.str();
  }
  Row& raw(const char* key, const std::string& value) {
    out_ += (out_.empty() ? "\"" : ", \"") + std::string(key) + "\": " + value;
    return *this;
  }
  std::string out_;
};

void save(const std::string& name, const std::vector<Row>& rows) {
  std::ofstream file("results/" + name + ".json");
  file << "[\n";
  for (size_t index = 0; index < rows.size(); ++index) {
    file << "  " << rows[index].text() << (index + 1 < rows.size() ? ",\n" : "\n");
  }
  file << "]\n";
  std::printf("results/%s.json: %zu rows\n", name.c_str(), rows.size());
  std::fflush(stdout);
}

const std::vector<std::pair<std::string, Setup>>& cars() {
  static const std::vector<std::pair<std::string, Setup>> all = {
      {"first", firstCar()}, {"better", betterCar()}, {"final", finalCar()}};
  return all;
}

// The same crash probability by brute force and by both faster methods.
void methods() {
  const long counted[] = {4000000, 30000000, 120000000};
  std::vector<Row> rows;
  for (size_t index = 0; index < cars().size(); ++index) {
    const auto& [name, setup] = cars()[index];
    rows.push_back(Row()
                       .add("car", name)
                       .add("method", "focus")
                       .add(focusRepeatedly(setup, kRunDrives, 1, threads())));
    rows.push_back(Row().add("car", name).add("method", "levels").add(climbDownLevels(setup, 1)));
    rows.push_back(Row()
                       .add("car", name)
                       .add("method", "count")
                       .add(countCrashes(setup, counted[index], 77, threads())));
    save("methods", rows);
  }
}

// Repeats every fast method many times, to see whether its range tells the truth.
void repeats() {
  constexpr int kRepeats = 48;
  using Method = std::function<Estimate(const Setup&, int seed)>;
  const std::vector<std::pair<std::string, Method>> methods = {
      {"focus",
       [](const Setup& setup, int seed) { return focusRepeatedly(setup, kRunDrives, seed); }},
      {"once",
       [](const Setup& setup, int seed) { return focusOnCrashes(setup, kRunDrives, seed); }},
      {"levels", [](const Setup& setup, int seed) { return climbDownLevels(setup, seed); }}};
  std::vector<Row> rows;
  for (const auto& [car, setup] : cars()) {
    for (const auto& [name, method] : methods) {
      std::vector<Estimate> found(kRepeats);
      std::atomic<int> next{0};
      const auto job = [&, &setup = setup, &method = method] {
        for (int repeat; (repeat = next++) < kRepeats;) {
          found[repeat] = method(setup, 100 + repeat);
          found[repeat].crashes = {};
        }
      };
      std::vector<std::thread> helpers;
      for (int helper = 1; helper < threads(); ++helper) {
        helpers.emplace_back(job);
      }
      job();
      for (std::thread& helper : helpers) {
        helper.join();
      }
      std::vector<double> probability, reach;
      double drives = 0;
      for (const Estimate& estimate : found) {
        probability.push_back(estimate.probability);
        reach.push_back(estimate.reach());
        drives += double(estimate.drives) / kRepeats;
      }
      rows.push_back(Row()
                         .add("car", car)
                         .add("method", name)
                         .add("probability", probability)
                         .add("reach", reach)
                         .add("drives", drives));
    }
    save("repeats", rows);
  }
}

// One change at a time to the better car.
void fixes() {
  using Change = std::function<void(CarDesign&)>;
  const std::vector<std::pair<std::string, Change>> changes = {
      {"no change", [](CarDesign&) {}},
      {"believes after 2 looks", [](CarDesign& car) { car.looks_needed = 2; }},
      {"reacts in half the time", [](CarDesign& car) { car.reaction = 0.075; }},
      {"brakes build up in half the time", [](CarDesign& car) { car.brake_lag = 0.075; }},
      {"sees 40 m farther", [](CarDesign& car) { car.clear_range += 40; }},
      {"keeps 2 s of distance", [](CarDesign& car) { car.time_gap = 2; }},
      {"brakes harder in comfort", [](CarDesign& car) { car.comfort_braking = 4; }},
      {"emergency brake acts sooner",
       [](CarDesign& car) {
         car.partial_need = 2;
         car.full_need = 3;
       }},
      {"hands over in thick spray", [](CarDesign& car) { car.least_visibility = 0.6; }}};
  std::vector<Row> rows;
  for (const auto& [name, change] : changes) {
    Setup setup = betterCar();
    change(setup.car);
    rows.push_back(Row().add("fix", name).add(focusRepeatedly(setup, kRunDrives, 5, threads())));
    save("fixes", rows);
  }
}

// Drives every crash again with one thing made ordinary, and counts how many crashes that prevents.
void causes() {
  const std::pair<const char*, int> things[] = {{"speed", 0},
                                                {"range", 1},
                                                {"closing speed", 2},
                                                {"lane change time", 3},
                                                {"other car brakes", 4},
                                                {"road grip", 6},
                                                {"visibility", 7}};
  constexpr int kTries = 20;
  std::vector<Row> rows;
  for (const auto& [name, setup] : cars()) {
    const Estimate estimate = focusOnCrashes(setup, kFocusDrives, 9, {}, threads());
    double all = 0;
    for (const Crash& crash : estimate.crashes) {
      all += crash.weight;
    }
    Random random(3);
    const auto stillCrashes = [&](const Dice& dice) {
      int crashes = 0;
      for (int attempt = 0; attempt < kTries; ++attempt) {
        crashes += driveRandom(drawnFrom(dice, setup.traffic), setup.car, random).crashed;
      }
      return double(crashes) / kTries;
    };
    // Crashes that fresh sensor errors avoid were bad luck of the sensors as well.
    double luck = 0;
    std::vector<double> prevented(std::size(things));
    const size_t stride = std::max<size_t>(1, estimate.crashes.size() / 20000);
    double looked_at = 0;
    for (size_t index = 0; index < estimate.crashes.size(); index += stride) {
      const Crash& crash = estimate.crashes[index];
      looked_at += crash.weight;
      luck += crash.weight * (1 - stillCrashes(crash.dice));
      for (size_t thing = 0; thing < std::size(things); ++thing) {
        Dice changed = crash.dice;
        changed[things[thing].second] = 0;
        prevented[thing] += crash.weight * (1 - stillCrashes(changed));
      }
    }
    Row row;
    row.add("car", name).add("sensor luck", luck / looked_at);
    for (size_t thing = 0; thing < std::size(things); ++thing) {
      row.add(things[thing].first, prevented[thing] / looked_at);
    }
    rows.push_back(row);
  }
  save("causes", rows);
}

// Crash probability for each combination of range and closing speed, from the same crashes.
void map() {
  constexpr int kColumns = 14, kRows = 10;
  constexpr double kRangeStep = 5, kSpeedStep = 2;
  constexpr long kTrafficDrives = 20000000;
  std::vector<Row> rows;
  for (const auto& [name, setup] : cars()) {
    const Estimate estimate = focusOnCrashes(setup, 1000000, 21, {}, threads());
    std::vector<double> crashes(kColumns * kRows), traffic(kColumns * kRows);
    const auto cellOf = [&](const CutIn& cut_in) {
      const int column = int(cut_in.range / kRangeStep);
      const int row = int(cut_in.closing_speed / kSpeedStep);
      return column < kColumns && row < kRows ? row * kColumns + column : -1;
    };
    for (const Crash& crash : estimate.crashes) {
      const int cell = cellOf(drawnFrom(crash.dice, setup.traffic));
      if (cell >= 0) {
        crashes[cell] += crash.weight / 1000000;
      }
    }
    Random random(5);
    for (long drive = 0; drive < kTrafficDrives; ++drive) {
      Dice dice{};
      dice[0] = random.normal();
      dice[1] = random.normal();
      dice[2] = random.normal();
      const int cell = cellOf(drawnFrom(dice, setup.traffic));
      if (cell >= 0) {
        traffic[cell] += 1.0 / kTrafficDrives;
      }
    }
    rows.push_back(Row()
                       .add("car", name)
                       .add("columns", kColumns)
                       .add("range_step", kRangeStep)
                       .add("speed_step", kSpeedStep)
                       .add("crashes", crashes)
                       .add("traffic", traffic));
  }
  save("map", rows);
}

// How much the answer moves when an assumption about traffic does.
void assumptions() {
  using Change = std::function<void(Traffic&)>;
  const std::vector<std::pair<std::string, Change>> changes = {
      {"as assumed", [](Traffic&) {}},
      {"twice as many drivers brake", [](Traffic& traffic) { traffic.braking_share *= 2; }},
      {"they brake 25% harder", [](Traffic& traffic) { traffic.braking_mean *= 1.25; }},
      {"cars merge 20% closer", [](Traffic& traffic) { traffic.range_median *= 0.8; }},
      {"cars merge 25% faster", [](Traffic& traffic) { traffic.lane_change_median *= 0.75; }},
      {"closing in 25% faster", [](Traffic& traffic) { traffic.inverse_time_mean *= 1.25; }}};
  std::vector<Row> rows;
  for (const auto& [name, change] : changes) {
    Setup setup = finalCar();
    change(setup.traffic);
    rows.push_back(
        Row().add("change", name).add(focusRepeatedly(setup, kRunDrives, 13, threads())));
  }
  save("assumptions", rows);
}

// The crash that is easiest to have, for each car.
void likeliest() {
  std::vector<Row> rows;
  for (const auto& [name, setup] : cars()) {
    const Dice dice = likeliestCrash(setup, 1);
    const CutIn cut_in = drawnFrom(dice, setup.traffic);
    const double square = std::inner_product(dice.begin(), dice.end(), dice.begin(), 0.0);
    rows.push_back(Row()
                       .add("car", name)
                       .add("ego_speed", cut_in.ego_speed)
                       .add("range", cut_in.range)
                       .add("closing_speed", cut_in.closing_speed)
                       .add("lane_change", cut_in.lane_change)
                       .add("lead_braking", cut_in.lead_braking)
                       .add("braking_after", cut_in.braking_after)
                       .add("grip", cut_in.grip)
                       .add("visibility", cut_in.visibility)
                       .add("times_rarer", std::exp(square / 2)));
  }
  save("likeliest", rows);
}
}  // namespace

int main(int argc, char** argv) {
  const std::pair<const char*, void (*)()> studies[] = {{"fixes", fixes},
                                                        {"causes", causes},
                                                        {"map", map},
                                                        {"assumptions", assumptions},
                                                        {"likeliest", likeliest},
                                                        {"repeats", repeats},
                                                        {"methods", methods}};
  bool found = argc < 2;
  for (const auto& [name, run] : studies) {
    bool wanted = argc < 2;
    for (int argument = 1; argument < argc; ++argument) {
      wanted |= std::strcmp(argv[argument], name) == 0;
    }
    if (wanted) {
      run();
      found = true;
    }
  }
  if (!found) {
    std::fprintf(stderr, "no study has that name\n");
    return 1;
  }
}
