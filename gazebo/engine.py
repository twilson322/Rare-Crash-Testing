"""The C++ engine, called from Python: hard cut-ins, its own answers, and the car's computer."""

import ctypes
from pathlib import Path

LIBRARY = Path(__file__).resolve().parent.parent / "build" / "libreplay.so"
CARS = ("first", "better", "final")
STEP = 0.05  # s between two looks of the sensors


class CutIn(ctypes.Structure):
    _fields_ = [
        (name, ctypes.c_double)
        for name in (
            "ego_speed", "range", "closing_speed", "lane_change", "lead_braking", "braking_after",
            "grip", "visibility",
        )
    ]  # fmt: skip

    def as_dict(self):
        return {name: getattr(self, name) for name, _ in self._fields_}


def load():
    library = ctypes.CDLL(str(LIBRARY))
    number, seed, cut_in = ctypes.c_double, ctypes.c_uint64, ctypes.POINTER(CutIn)
    answer = ctypes.POINTER(number)
    library.replay_cut_ins.argtypes = [ctypes.c_int, ctypes.c_int, seed, cut_in]
    library.replay_drive.argtypes = [ctypes.c_int, cut_in, seed, answer, answer, answer]
    library.replay_side.argtypes = [cut_in, number]
    library.replay_side.restype = number
    library.replay_brake_lag.argtypes = [ctypes.c_int]
    library.replay_brake_lag.restype = number
    library.replay_pilot.argtypes = [ctypes.c_int, number, seed]
    library.replay_pilot.restype = ctypes.c_void_p
    library.replay_braking.argtypes = [ctypes.c_void_p, number, number, number, number]
    library.replay_braking.restype = number
    library.replay_done.argtypes = [ctypes.c_void_p]
    return library


ENGINE = load()


def hard_cut_ins(car, count, seed):
    """Cut-ins that this car has crashed in, as often as each comes up in traffic."""
    found = (CutIn * count)()
    if ENGINE.replay_cut_ins(CARS.index(car), count, seed, found) != count:
        raise RuntimeError(f"the engine found no crashes of the {car} car")
    return list(found)


def drive(car, cut_in, seed):
    answers = [ctypes.c_double() for _ in range(3)]
    ENGINE.replay_drive(CARS.index(car), cut_in, seed, *map(ctypes.byref, answers))
    crashed, impact_speed, closest = (answer.value for answer in answers)
    return {"crashed": bool(crashed), "impact_speed": impact_speed, "closest": closest}


def side_at(cut_in, time):
    return ENGINE.replay_side(cut_in, time)


def brake_lag(car):
    return ENGINE.replay_brake_lag(CARS.index(car))


class Pilot:
    """The computer of the automated car with its imperfect sensors."""

    def __init__(self, car, visibility, seed):
        self.seat = ENGINE.replay_pilot(CARS.index(car), visibility, seed)

    def braking(self, gap, rate, side, own_speed):
        return ENGINE.replay_braking(self.seat, gap, rate, side, own_speed)

    def close(self):
        ENGINE.replay_done(self.seat)
