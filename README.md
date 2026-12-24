# Rare Crash Testing

A C++ simulation of cars cutting in front of a self-driving car, with methods that measure how often it crashes even when that is once in hundreds of thousands of cut-ins, find out why, and say what to change.

The project is built in four parts:

1. **The drive**: one cut-in in steps of 50 ms, with sensors that make errors and miss things, tracking, cruise control, an emergency brake and road grip.
2. **The count**: importance sampling that learns where crashes happen, with ranges from repeated searches, subset simulation, and plain counting to check both.
3. **The causes**: every crash driven again with one thing made ordinary, one design change at a time, and how much the answer depends on the assumed traffic.
4. **The second opinion**: the dangerous cut-ins again in Gazebo, where the car has wheels, springs, tires and anti-lock brakes (Python).

Project page, with the engine running live: https://whoistristanwilson.com/rare-crash-testing/

## Results

- The first car, which ignores how hard the other car brakes, crashes in 1 of 560 cut-ins. The better car watches the brakes and crashes in 1 of 34,000. The final car crashes in 1 of 400,000 while it drives itself.
- Averaged over 48 runs, the fast method agrees with 154 million random drives within 3% for all three cars. The count for the final car is itself uncertain by 12%.
- For the final car one run of the fast method needs 1,200,000 drives. Counting would need about 1.1 billion to be as sure.
- Over 48 repeats per car, the 95% range of the fast method held the right answer in 90% to 98% of the runs. The range of a single search held it in only 88% for the better car.
- 1,200 dangerous cut-ins were driven again in Gazebo with the same sensor errors, and 96% ended the same way. Gazebo crashes slightly more often, by 3% for the final car.

## Limits

- The closing speeds follow a published shape from 173,692 recorded lane changes. All other traffic numbers and the car's own values are assumptions. Changing one of them moves the final car's crash rate by up to 3.0 times, so the results compare designs and do not predict crash rates on the road.
- In thick spray, about 1% of the time, the final car hands over to the driver. Those drives count as no crash of the automated car.
- The car only brakes, and no other traffic can hit it.
- In Gazebo the other car follows its path exactly, and the sensors are the engine's, not simulated radar or cameras.

## Running It

It needs CMake and a C++17 compiler.

```
cmake -S engine -B build
cmake --build build
./build/crash_tests
./build/estimate --looks 2
./build/estimate --method count --drives 20000000 --ignores-brakes
./build/study              # every study, about 1.5 hours on two cores, or name one
```

The replay needs Gazebo Harmonic with its Python bindings (`python3-gz-sim8`), and `cmake --build build` first:

```
python3 -m gazebo.run_replays
```

Then `python3 tools/export_web_data.py <site page folder> <site projects.json>` writes the page's data and this README from `results/`.

## Layout

- `engine/include/crash/scenario.hpp`: a cut-in, and how likely each one is in the assumed traffic
- `engine/include/crash/drive.hpp`: the car and one simulated drive
- `engine/include/crash/pilot.hpp`: the car's sensors and computer, used by the engine and in Gazebo
- `engine/include/crash/estimate.hpp`: the three ways to measure the crash probability
- `engine/apps`: `estimate` measures one car, `study` runs the studies, `live_web` is the page's interface, `replay` is Gazebo's
- `engine/tests`: 12 automated tests
- `gazebo`: the two cars as a Gazebo world, and the replay
- `tools`: the WebAssembly build and the page's data export

## References

- Zhao and others (2017), Accelerated evaluation of automated vehicles safety in lane-change scenarios, IEEE Transactions on Intelligent Transportation Systems
- Thiemann and others (2008), Estimating acceleration and lane-changing dynamics from trajectory data, Transportation Research Record
- Au and Beck (2001), Estimation of small failure probabilities in high dimensions by subset simulation, Probabilistic Engineering Mechanics
- Rubinstein and Kroese (2004), The Cross-Entropy Method, Springer
