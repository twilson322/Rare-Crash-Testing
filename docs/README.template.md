# Rare Crash Testing

A C++ simulation of cars cutting in front of a self-driving car, with methods that measure how often it crashes even when that is once in hundreds of thousands of cut-ins, find out why, and say what to change.

The project is built in three parts:

1. **The drive**: one cut-in in steps of 50 ms, with sensors that make errors and miss things, tracking, cruise control, an emergency brake and road grip.
2. **The count**: importance sampling that learns where crashes happen, subset simulation, and plain counting to check both.
3. **The causes**: every crash driven again with one thing made ordinary, one design change at a time, and how much the answer depends on the assumed traffic.

Project page, with the engine running live: {siteUrl}

## Results

- The first car, which ignores how hard the other car brakes, crashes in 1 of {firstIn} cut-ins. The better car watches the brakes and crashes in 1 of {betterIn}. The final car crashes in 1 of {finalIn} while it drives itself.
- Averaged over {repeats} runs, the fast method agrees with {countDrives} million random drives within {worstMismatch}% for all three cars. The count for the final car is itself uncertain by {countUncertainty}%.
- For the final car one run of the fast method needs {fastDrives} drives. Counting would need about {countNeeded} to be as sure.
- Over {repeats} repeats per car, the fast method's 95% range held the right answer in {rightLow}% to {rightHigh}% of the runs. Subset simulation alone managed {stepsLow}% to {stepsHigh}%.

## Limits

- The closing speeds follow a published shape from 173,692 recorded lane changes. All other traffic numbers and the car's own values are assumptions. Changing one of them moves the final car's crash rate by up to {worstAssumption} times, so the results compare designs and do not predict crash rates on the road.
- In thick spray, about 1% of the time, the final car hands over to the driver. Those drives count as no crash of the automated car.
- The car only brakes, and no other traffic can hit it.

## Running It

It needs CMake and a C++17 compiler.

```
cmake -S engine -B build
cmake --build build
./build/crash_tests
./build/estimate --looks 2
./build/estimate --method count --drives 20000000 --ignores-brakes
./build/study              # every study, about an hour on two cores, or name one
```

Then `python3 tools/export_web_data.py <site page folder> <site projects.json>` writes the page's data and this README from `results/`.

## Layout

- `engine/include/crash/scenario.hpp`: a cut-in, and how likely each one is in the assumed traffic
- `engine/include/crash/drive.hpp`: the car and one simulated drive
- `engine/include/crash/estimate.hpp`: the three ways to measure the crash probability
- `engine/apps`: `estimate` measures one car, `study` runs the studies, `live_web` is the page's interface
- `engine/tests`: {testCount} automated tests
- `tools`: the WebAssembly build and the page's data export

## References

- Zhao and others (2017), Accelerated evaluation of automated vehicles safety in lane-change scenarios, IEEE Transactions on Intelligent Transportation Systems
- Thiemann and others (2008), Estimating acceleration and lane-changing dynamics from trajectory data, Transportation Research Record
- Au and Beck (2001), Estimation of small failure probabilities in high dimensions by subset simulation, Probabilistic Engineering Mechanics
- Rubinstein and Kroese (2004), The Cross-Entropy Method, Springer
