"""Replays the cut-ins that crash in the engine on cars with wheels, springs and tyres in Gazebo.

    python3 -m gazebo.run_replays

Both simulators get the same cut-in, the same sensor errors and the same computer in the car. Many
of these cut-ins crash only with some sensor errors, so there are close calls among them too.
"""

import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

from . import engine
from .replay import Replay

RESULTS = Path(__file__).resolve().parent.parent / "results"
CUT_INS = 400
CORES = 2


def compare(job):
    car, seed, values = job
    cut_in = engine.CutIn(**values)
    replay = Replay(car, cut_in, seed)
    return {
        "car": car,
        "cut_in": values,
        "engine": engine.drive(car, cut_in, seed),
        "gazebo": replay.run(),
    }


def main():
    jobs = [
        (car, seed, cut_in.as_dict())
        for car in engine.CARS
        for seed, cut_in in enumerate(engine.hard_cut_ins(car, CUT_INS, seed=17))
    ]
    with ProcessPoolExecutor(CORES) as pool:
        rows = list(pool.map(compare, jobs, chunksize=10))
    (RESULTS / "gazebo.json").write_text(json.dumps(rows) + "\n")
    for car in engine.CARS:
        mine = [
            (row["engine"]["crashed"], row["gazebo"]["crashed"])
            for row in rows
            if row["car"] == car
        ]
        print(car, {pair: mine.count(pair) for pair in sorted(set(mine))})


if __name__ == "__main__":
    main()
