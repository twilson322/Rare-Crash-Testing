"""One cut-in in Gazebo, driven by the same computer and sensors as in the engine."""

import math
import tempfile
from pathlib import Path

from gz.math7 import Vector3d
from gz.sim8 import Joint, Link, Model, TestFixture, World, world_entity

from . import engine
from .world import LENGTH, MASS, RADIUS, STEP, WHEEL_INERTIA, WHEELS, WIDTH, world

GRAVITY = 9.81
LOOK_EVERY = round(engine.STEP / STEP)
# Before the cut-in begins the car is pushed up to speed and then rolls freely for a moment.
PUSHED, ROLLING = 1.0, 0.4  # s
SETTLING = PUSHED + 0.2 + ROLLING
LONGEST = 12.0  # s
FRONT_SHARE = 0.62  # of the braking


class AntiLock:
    """Lets go of a wheel that turns much slower than the car moves, and grabs again when the wheel
    has caught up."""

    SLIP_ALLOWED = 0.12
    RELEASE, GRAB = 25.0, 8.0  # share of the torque per second

    def __init__(self):
        self.share = 1.0

    def torque(self, wanted, turning, speed):
        slip = 1 - turning * RADIUS / speed if speed > 1 else 0.0
        self.share += STEP * (-self.RELEASE if slip > self.SLIP_ALLOWED else self.GRAB)
        self.share = min(max(self.share, 0.0), 1.0)
        return wanted * self.share


class Replay:
    def __init__(self, car, cut_in, seed):
        self.cut_in = cut_in
        self.pilot = engine.Pilot(car, cut_in.visibility, seed)
        self.lag = 1 - math.exp(-STEP / engine.brake_lag(car))
        self.lead_speed = cut_in.ego_speed - cut_in.closing_speed
        self.steps, self.command, self.braking = 0, 0.0, 0.0
        self.crashed, self.impact_speed, self.closest = False, 0.0, math.inf
        self.brakes = {name: AntiLock() for name in WHEELS}
        self.body, self.over, self.path = None, False, []
        gap = cut_in.range + 0.5 * cut_in.lane_change * cut_in.closing_speed
        self.gap = gap
        self.lead_x = gap + LENGTH

    def find_parts(self, state):
        highway = World(world_entity(state))
        ego, lead = (Model(highway.model_by_name(state, name)) for name in ("ego", "lead"))
        self.body = Link(ego.link_by_name(state, "body"))
        self.lead = Link(lead.link_by_name(state, "body"))
        self.body.enable_velocity_checks(state, True)
        self.axles = {name: Joint(ego.joint_by_name(state, f"{name}_axle")) for name in WHEELS}
        for axle in self.axles.values():
            axle.enable_velocity_check(state, True)

    def before_step(self, _, state):
        if self.body is None:
            self.find_parts(state)
            return
        time = self.steps * STEP - SETTLING
        speed = self.body.world_linear_velocity(state).x()
        if time < -ROLLING:
            self.push_off(state, speed)
        x = self.body.world_pose(state).pos().x()
        if time < 0:
            self.lead_x = x + self.gap + LENGTH  # it waits for the cut-in to begin
        gap = self.lead_x - x - LENGTH
        side = engine.side_at(self.cut_in, max(time, 0.0))
        in_the_way = side < WIDTH
        if time >= 0 and not self.over:
            self.judge(time, gap, speed, in_the_way)
            look = round(time / STEP)
            if look % LOOK_EVERY == 0:
                self.command = self.pilot.braking(gap, self.lead_speed - speed, side, speed)
                self.path.append((time, gap, side, speed, self.lead_speed, self.braking))
        self.braking += self.lag * (self.command - self.braking)
        self.brake(state, speed)
        self.move_lead(state, time, side, in_the_way, speed)
        self.steps += 1

    def push_off(self, state, speed):
        """Brings the car up to speed before the cut-in, like a sled in a crash test."""
        wanted = self.cut_in.ego_speed * min(1.0, (self.steps + 1) * STEP / PUSHED)
        pull = min(MASS * (wanted - speed) / STEP * 0.2, 80 * MASS)
        self.body.add_world_force(state, Vector3d(pull, 0, 0))
        for axle in self.axles.values():
            axle.reset_velocity(state, [speed / RADIUS])

    def judge(self, time, gap, speed, in_the_way):
        if in_the_way:
            self.closest = min(self.closest, gap)
            if gap <= 0:
                self.crashed, self.over = True, True
                self.impact_speed = max(0.01, speed - self.lead_speed)
        elif gap < -2 * LENGTH:
            self.over = True
        lead_done = self.cut_in.lead_braking == 0 or self.lead_speed == 0
        if time > self.cut_in.lane_change and lead_done and self.lead_speed >= speed:
            self.over = True

    def brake(self, state, speed):
        for name, axle in self.axles.items():
            turning = axle.velocity(state)
            if not turning:
                continue
            share = FRONT_SHARE if name.startswith("front") else 1 - FRONT_SHARE
            wanted = 0.5 * share * MASS * self.braking * RADIUS
            torque = self.brakes[name].torque(wanted, turning[0], speed)
            # A brake can stop a wheel but not turn it backwards.
            most = WHEEL_INERTIA * abs(turning[0]) / STEP
            axle.set_force(state, [-math.copysign(min(torque, most), turning[0])])

    def move_lead(self, state, time, side, in_the_way, speed_now):
        cut_in = self.cut_in
        speed = speed_now if time < 0 else self.lead_speed
        if time >= cut_in.braking_after and in_the_way:
            slowing = min(cut_in.lead_braking, cut_in.grip * GRAVITY)
            self.lead_speed = max(0.0, self.lead_speed - STEP * slowing)
        self.lead_x += STEP * speed
        next_side = engine.side_at(cut_in, max(time + STEP, 0.0))
        self.lead.set_linear_velocity(state, Vector3d(speed, (next_side - side) / STEP, 0))

    def run(self):
        start = self.lead_x
        text = world(self.cut_in.grip, start, engine.side_at(self.cut_in, 0.0))
        with tempfile.NamedTemporaryFile("w", suffix=".sdf", delete=False) as file:
            file.write(text)
        fixture = TestFixture(file.name)
        fixture.on_pre_update(self.before_step)
        fixture.finalize()
        block = round(0.25 / STEP)
        while not self.over and self.steps * STEP < LONGEST + SETTLING:
            fixture.server().run(True, block, False)
        Path(file.name).unlink()
        self.pilot.close()
        return {
            "crashed": self.crashed,
            "impact_speed": self.impact_speed,
            "closest": self.closest,
        }
