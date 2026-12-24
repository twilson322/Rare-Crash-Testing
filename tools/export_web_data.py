"""Writes the crash page's data, its registry entry and README.md from the saved studies.

    python3 tools/export_web_data.py <site page folder> <site projects.json>

Run from the repository root after the studies and tests. It stops if a study no longer supports a
sentence in the templates.
"""

import math
import re
import statistics
import sys
from pathlib import Path
from types import SimpleNamespace

from page_export import require, study, write

CARS = {"first": "First", "better": "Better", "final": "Final"}
STUDIES = ("methods", "repeats", "fixes", "causes", "map", "assumptions", "likeliest", "gazebo")
SPEEDS_ON_CHART = 7  # rows of the map, the rest have almost no traffic
JUDGE_TRIES = 60  # drives with new sensor errors behind the page's verdict on a cut-in
LIVE_FOCUS_DRIVES = 60000  # the same as in the repeats study


def round_two(value):
    """Two significant digits, as an integer with thousands separators."""
    return f"{round(value, 1 - math.floor(math.log10(value))):,.0f}"


def one_in(probability):
    return f"1 in {round_two(1 / probability)}"


def drives_text(count):
    for size, word in ((1e9, "billion"), (1e6, "million")):
        if count >= size:
            return (
                f"{count / size:.2g} {word}"
                if count < 100 * size
                else f"{round_two(count / size)} {word}"
            )
    return round_two(count)


def pick(rows, **wanted):
    return next(row for row in rows if all(row[key] == value for key, value in wanted.items()))


def drives_by_counting(probability, relative_error):
    """How many random drives give the same relative error, from the binomial distribution."""
    return (1 - probability) / (probability * relative_error**2)


def car_defaults():
    text = Path("engine/include/crash/pilot.hpp").read_text()
    return {name: float(value) for name, value in re.findall(r"(\w+) = (\d[\d.e-]*)", text)}


def searches_in_a_run():
    text = Path("engine/include/crash/estimate.hpp").read_text()
    return int(re.search(r"kSearches = (\d+)", text).group(1))


def fast_answer(results, car):
    """The fast method's answer from all its repeats, and how much one of them differs from it."""
    row = pick(results.repeats, car=car, method="focus")
    probability = statistics.mean(row["probability"])
    return {
        "probability": probability,
        "relative_error": statistics.stdev(row["probability"]) / probability,
        "drives": row["drives"],
        "runs": len(row["probability"]),
    }


def mismatch(results, car):
    counted = pick(results.methods, car=car, method="count")
    return fast_answer(results, car)["probability"] / counted["probability"] - 1


def share_right(results, car, method):
    """Share of the repeats whose 95% range holds the right answer.

    The right answer is the average of all repeats of the fast method, which plain counting
    confirms.
    """
    truth = fast_answer(results, car)["probability"]
    row = pick(results.repeats, car=car, method=method)
    runs = list(zip(row["probability"], row["reach"], strict=True))
    held = [abs(value - truth) <= reach * value for value, reach in runs]
    return sum(held) / len(held)


def typical_error(results, car, method):
    """Half of the repeats land closer to the right answer than this share of it."""
    truth = fast_answer(results, car)["probability"]
    row = pick(results.repeats, car=car, method=method)
    return statistics.median(abs(value / truth - 1) for value in row["probability"])


def replays(results, car=None):
    """Whether each replayed cut-in crashed in the engine and in Gazebo."""
    return [
        (row["engine"]["crashed"], row["gazebo"]["crashed"])
        for row in results.gazebo
        if car in (None, row["car"])
    ]


def share_alike(pairs):
    return 100 * sum(mine == theirs for mine, theirs in pairs) / len(pairs)


def more_crashes(pairs):
    """By how many percent Gazebo crashes more often than the engine."""
    mine, theirs = (sum(pair[side] for pair in pairs) for side in (0, 1))
    return 100 * (theirs / mine - 1)


def by_closing_speed(results, car, what):
    """Percent of all cut-ins or crashes in each band of closing speed."""
    row = pick(results.map, car=car)
    columns = int(row["columns"])
    values = row[what]
    total = sum(values)
    return [
        100 * sum(values[start : start + columns]) / total
        for start in range(0, len(values), columns)
    ]


def load_results():
    results = SimpleNamespace(**{name: study(name) for name in STUDIES})
    results.defaults = car_defaults()
    return results


def check_claims(results):
    for car in CARS:
        counted = pick(results.methods, car=car, method="count")
        fast = fast_answer(results, car)
        spread = math.hypot(
            counted["relative_error"], fast["relative_error"] / math.sqrt(fast["runs"])
        )
        require(
            abs(mismatch(results, car)) < 2.5 * spread, f"the methods disagree on the {car} car"
        )
        require(share_right(results, car, "focus") > 0.87, "the fast method's range is too narrow")
        require(share_alike(replays(results, car)) > 90, f"Gazebo disagrees on the {car} car")
        require(more_crashes(replays(results, car)) > 0, "Gazebo no longer crashes more often")

    first, better, final = (pick(results.causes, car=car) for car in CARS)
    things = [key for key in first if key not in ("car", "sensor luck")]
    top = {car["car"]: max(things, key=car.get) for car in (first, better, final)}
    require(
        top["first"] == "other car brakes" and top["better"] == "visibility",
        "the main causes of the crashes changed",
    )
    require(
        sorted(things, key=final.get)[-2:]
        in (
            ["closing speed", "road grip"],
            ["road grip", "closing speed"],
        ),
        "the main causes of the final car's crashes changed",
    )

    base = pick(results.fixes, fix="no change")["probability"]
    kept = {row["fix"]: row["probability"] / base for row in results.fixes}
    require(
        min(kept, key=kept.get) == "hands over in thick spray", "another fix is now the best one"
    )
    for fix in ("believes after 2 looks", "sees 40 m farther"):
        require(0.4 < kept[fix] < 0.6, f"'{fix}' no longer prevents about half")
    for fix in ("brakes build up in half the time", "keeps 2 s of distance"):
        require(kept[fix] > 0.9, f"'{fix}' now helps a lot")

    traffic = by_closing_speed(results, "final", "traffic")[0]
    require(
        abs(by_closing_speed(results, "first", "crashes")[0] - traffic) < 5,
        "the first car's crashes no longer follow the traffic",
    )


def table(columns, rows):
    return {"type": "table", "columns": columns, "rows": rows}


def cars_table(results):
    design = {"first": ("No", "3 of 5", "1.5 s", "No"), "better": ("Yes", "3 of 5", "1.5 s", "No")}
    design["final"] = ("Yes", "2 of 5", "2 s", "Yes")
    return table(
        [
            "Car",
            "Watches brakes",
            "Looks needed",
            "Distance",
            "Hands over in spray",
            "Crashes per cut-in",
        ],
        [
            [
                name,
                *design[car],
                one_in(fast_answer(results, car)["probability"]),
            ]
            for car, name in CARS.items()
        ],
    )


def methods_table(results):
    names = {"count": "Random drives, counted", "focus": "Looks where crashes are"}
    rows = []
    for car, car_name in CARS.items():
        for method, name in names.items():
            row = (
                fast_answer(results, car)
                if method == "focus"
                else pick(results.methods, car=car, method=method)
            )
            rows.append(
                [
                    car_name,
                    name,
                    one_in(row["probability"]),
                    f"± {196 * row['relative_error']:.0f}%",
                    drives_text(row["drives"]),
                ]
            )
    return table(["Car", "Method", "Crashes per cut-in", "95% sure within", "Drives"], rows)


def repeats_table(results):
    names = {
        "focus": f"{searches_in_a_run()} searches",
        "once": "One search",
        "levels": "Step by step only",
    }
    rows = []
    for car, car_name in CARS.items():
        for method, name in names.items():
            rows.append(
                [
                    car_name,
                    name,
                    f"{100 * typical_error(results, car, method):.0f}%",
                    f"{100 * share_right(results, car, method):.0f}%",
                ]
            )
    return table(
        ["Car", "Method", "Typical distance from the right answer", "Runs with it in range"], rows
    )


def gazebo_table(results):
    rows = []
    for car, name in CARS.items():
        pairs = replays(results, car)
        rows.append(
            [name, *[str(pairs.count(pair)) for pair in ((True, True), (False, False))]]
            + [str(pairs.count(pair)) for pair in ((False, True), (True, False))]
            + [f"{share_alike(pairs):.0f}%"]
        )
    return table(
        ["Car", "Both crash", "Both safe", "Only Gazebo", "Only my engine", "Same end"], rows
    )


def causes_table(results):
    names = {
        "other car brakes": "The other car brakes",
        "visibility": "Rain or spray in the air",
        "road grip": "Slippery road",
        "closing speed": "Blue car much faster",
        "range": "Unusual distance",
        "speed": "Unusual speed",
        "lane change time": "Unusually quick or slow merge",
        "sensor luck": "Bad luck with the sensors",
    }
    return table(
        ["Made ordinary", *[f"{name} car" for name in CARS.values()]],
        [
            [name, *[f"{100 * pick(results.causes, car=car)[key]:.0f}%" for car in CARS]]
            for key, name in names.items()
        ],
    )


def fixes_table(results):
    names = {
        "no change": "No change",
        "hands over in thick spray": "Hands over to the driver in thick spray",
        "believes after 2 looks": "Believes after 2 looks, was 3",
        "sees 40 m farther": "Sees 40 m farther",
        "emergency brake acts sooner": "Emergency brake acts sooner",
        "reacts in half the time": "Reacts in half the time",
        "brakes harder in comfort": "Normal braking may be harder",
        "brakes build up in half the time": "Brakes build up in half the time",
        "keeps 2 s of distance": "Keeps 2 s of distance, was 1.5 s",
    }
    base = pick(results.fixes, fix="no change")["probability"]
    rows = []
    for key, name in names.items():
        chance = pick(results.fixes, fix=key)["probability"]
        prevented = "" if key == "no change" else f"{100 * (1 - chance / base):.0f}%"
        rows.append([name, one_in(chance), prevented])
    return table(["Change to the better car", "Crashes per cut-in", "Crashes prevented"], rows)


def speeds_chart(results):
    step = 3.6 * pick(results.map, car="final")["speed_step"]
    middles = [round(step * (row + 0.5)) for row in range(SPEEDS_ON_CHART)]

    def shares(car, what):
        return [round(v, 2) for v in by_closing_speed(results, car, what)[:SPEEDS_ON_CHART]]

    return {
        "type": "line",
        "x": middles,
        "xLabel": "How much faster the blue car is, km/h",
        "yLabel": "Percent of the total",
        "digits": 0,
        "xDigits": 0,
        "markers": True,
        "series": [
            {"name": "Crashes of the final car", "y": shares("final", "crashes")},
            {"name": "All cut-ins", "y": shares("final", "traffic")},
        ],
        "xTicks": [0, 10, 20, 30, 40, 50],
        "yRange": [0, 100],
        "yTicks": [0, 25, 50, 75, 100],
    }


def assumptions_table(results):
    names = {
        "as assumed": "As assumed",
        "twice as many drivers brake": "Twice as many drivers brake after they cut in",
        "they brake 25% harder": "They brake 25% harder",
        "cars merge 20% closer": "They cut in 20% closer",
        "cars merge 25% faster": "They change lanes 25% faster",
        "closing in 25% faster": "The blue car closes in 25% faster",
    }
    base = pick(results.assumptions, change="as assumed")["probability"]
    rows = []
    for key, name in names.items():
        chance = pick(results.assumptions, change=key)["probability"]
        rows.append([name, one_in(chance), "" if key == "as assumed" else f"{chance / base:.1f}×"])
    return table(["Traffic", "Crashes per cut-in, final car", "Compared with as assumed"], rows)


def numbers_for_text(results):
    fast = {car: fast_answer(results, car) for car in CARS}
    counted = {car: pick(results.methods, car=car, method="count") for car in CARS}
    final = fast["final"]
    needed = drives_by_counting(final["probability"], final["relative_error"])
    base = pick(results.assumptions, change="as assumed")["probability"]
    shares = [share_right(results, car, "focus") for car in CARS]
    once = {car: share_right(results, car, "once") for car in CARS}
    least_sure = min(once, key=once.get)
    pairs = replays(results)
    defaults = results.defaults
    return {
        **{f"{car}In": round_two(1 / fast[car]["probability"]) for car in CARS},
        "fewer": round_two(needed / final["drives"]),
        "countDrives": f"{sum(row['drives'] for row in counted.values()) / 1e6:.0f}",
        "countNeeded": drives_text(needed),
        "fastDrives": round_two(final["drives"]),
        "worstMismatch": f"{math.ceil(100 * max(abs(mismatch(results, car)) for car in CARS))}",
        "countUncertainty": f"{196 * counted['final']['relative_error']:.0f}",
        "repeats": str(len(results.repeats[0]["probability"])),
        "rightLow": f"{100 * min(shares):.0f}",
        "rightHigh": f"{100 * max(shares):.0f}",
        "onceLow": f"{100 * once[least_sure]:.0f}",
        "onceWorst": least_sure,
        "searches": str(searches_in_a_run()),
        "gazeboCutIns": f"{len(pairs):,}",
        "gazeboEach": str(len(replays(results, "final"))),
        "gazeboAgree": f"{share_alike(pairs):.0f}",
        "gazeboMore": f"{more_crashes(replays(results, 'final')):.0f}",
        "tries": str(JUDGE_TRIES),
        "looksPerSecond": f"{1 / defaults['kStep']:.0f}",
        "firstLooks": f"{defaults['looks_needed']:.0f}",
        "finalLooks": "2",
        "reaction": f"{defaults['reaction']:g}",
        "brakeLag": f"{defaults['brake_lag']:g}",
        "slowTraffic": f"{by_closing_speed(results, 'final', 'traffic')[0]:.0f}",
        "slowCrashes": f"{by_closing_speed(results, 'final', 'crashes')[0]:.0f}",
        "speedStep": f"{3.6 * pick(results.map, car='final')['speed_step']:.0f}",
        "worstAssumption": f"{max(row['probability'] for row in results.assumptions) / base:.1f}",
    }


def page_settings(results):
    """What the page's stations start with, and what its model check compares with."""
    cars = {
        "first": {"watchesBrakes": False, "looksNeeded": 3, "timeGap": 1.5, "leastVisibility": 0},
        "better": {"watchesBrakes": True, "looksNeeded": 3, "timeGap": 1.5, "leastVisibility": 0},
        "final": {"watchesBrakes": True, "looksNeeded": 2, "timeGap": 2, "leastVisibility": 0.6},
    }

    def cut_in(**changes):
        return {
            "egoSpeed": 30,
            "range": 30,
            "closingSpeed": 3,
            "laneChange": 4,
            "leadBraking": 0,
            "brakingAfter": 2.5,
            "grip": 0.9,
            "visibility": 1,
            **changes,
        }

    truth = {}
    for car in CARS:
        fast = fast_answer(results, car)
        truth[car] = drives_text(drives_by_counting(fast["probability"], fast["relative_error"]))
    return {
        "cars": cars,
        "opening": {
            "cutIns": [
                cut_in(car="final", range=20, closingSpeed=2, leadBraking=5, seed=4),
                cut_in(car="first", range=20, closingSpeed=2, leadBraking=6, seed=2),
                cut_in(car="final", range=15, closingSpeed=4, seed=3),
            ]
        },
        "model": {
            "car": "final",
            "seed": 6,
            "cutIn": cut_in(range=20, closingSpeed=2, leadBraking=5),
        },
        "drive": {
            "ordinary": cut_in(),
            "start": {"range": 40, "closingSpeed": 1, "laneChange": 5, "leadBraking": 1},
            "tries": JUDGE_TRIES,
            "easiest": {row["car"]: row["times_rarer"] for row in results.likeliest},
        },
        "count": {"block": 10000, "focusDrives": LIVE_FOCUS_DRIVES, "truth": truth},
        "check": {car: fast_answer(results, car)["probability"] for car in CARS},
    }


def main(site_folder, registry_path):
    results = load_results()
    check_claims(results)
    charts = {
        "cars": cars_table(results),
        "methods": methods_table(results),
        "repeats": repeats_table(results),
        "gazebo": gazebo_table(results),
        "causes": causes_table(results),
        "fixes": fixes_table(results),
        "speeds": speeds_chart(results),
        "assumptions": assumptions_table(results),
    }
    write(
        "rare-crash-testing",
        site_folder,
        registry_path,
        numbers_for_text(results),
        charts,
        page_settings(results),
    )


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])
