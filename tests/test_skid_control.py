"""The skid-steer controller against four simulated wheels that stick and a body that slips."""

import math
import os
import sys

# the models package itself has nothing in it, so this does not pull in the viam sdk
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src"))

from models.skid_control import (
    SkidController,
    SkidGeometry,
    TachSpeed,
    WheelGains,
    battery_percent,
)

DT = 0.01
TICKS = 90.0
CIRCUMFERENCE = 0.798
TRACK = 0.387
# how many times wider than its track the simulated base behaves when it turns
SLIP = 2.0


def test_wheel_speeds_for_a_spin_and_back():
    g = SkidGeometry(CIRCUMFERENCE, TRACK)
    left, right = g.wheel_rpm(0.0, math.radians(15.0))
    assert math.isclose(right, 3.81, abs_tol=0.01) and math.isclose(left, -right)
    linear, angular = g.body_velocity(left, right)
    assert abs(linear) < 1e-9 and math.isclose(angular, math.radians(15.0))
    assert g.wheel_rpm(0.2, 0.0) == (0.2 * 60 / CIRCUMFERENCE,) * 2


def test_traction_factor_asks_the_wheels_for_more_and_expects_less_turn_back():
    plain = SkidGeometry(CIRCUMFERENCE, TRACK)
    slipping = SkidGeometry(CIRCUMFERENCE, TRACK, traction_factor=2.0)
    assert math.isclose(slipping.wheel_rpm(0.0, 1.0)[1], 2.0 * plain.wheel_rpm(0.0, 1.0)[1])
    assert math.isclose(slipping.body_velocity(-10.0, 10.0)[1], 0.5 * plain.body_velocity(-10.0, 10.0)[1])
    # a straight line is not affected
    assert slipping.wheel_rpm(0.3, 0.0) == plain.wheel_rpm(0.3, 0.0)


def test_battery_percent():
    assert battery_percent(42.0, 34.0, 42.0) == 100.0
    assert battery_percent(33.0, 34.0, 42.0) == 0.0
    assert math.isclose(battery_percent(37.0, 34.0, 42.0), 37.5)


class StickyWheel:
    """A wheel that needs `static` duty to start and `kinetic` to keep turning."""

    RPM_PER_DUTY = 300.0
    TAU_S = 0.2

    def __init__(self, static=0.07, kinetic=0.03):
        self.static = static
        self.kinetic = kinetic
        self.rpm = 0.0
        self.revs = 0.0
        self.tach = 0
        self.tick_time = None

    def step(self, duty, now):
        moving = abs(self.rpm) > 0.05
        if not moving and abs(duty) < self.static:
            self.rpm = 0.0
        else:
            drive = max(0.0, abs(duty) - self.kinetic) * self.RPM_PER_DUTY
            self.rpm += (math.copysign(drive, duty) - self.rpm) * DT / self.TAU_S
        self.revs += self.rpm / 60.0 * DT
        tach = math.floor(self.revs * TICKS)
        if tach != self.tach:
            self.tach, self.tick_time = tach, now


def _drive(controller, wheels, linear, angular, seconds, voltage=0.0, start=0.0):
    """Runs the controller on the wheels. Returns each wheel's speeds and the body's turn rates."""
    geometry = SkidGeometry(CIRCUMFERENCE, TRACK, traction_factor=SLIP)
    speeds, turns = [[] for _ in wheels], []
    now = start
    # the controller sees what the base gives it: speed counted from the tachometer
    estimators = [TachSpeed(TICKS) for _ in wheels]
    while now < start + seconds:
        measured = [e.update(now, w.tach) for e, w in zip(estimators, wheels)]
        since = [None if w.tick_time is None else now - w.tick_time for w in wheels]
        duties = controller.step(linear, angular, measured, since, DT, voltage)
        now += DT
        for wheel, duty, log in zip(wheels, duties, speeds):
            wheel.step(duty, now)
            log.append(wheel.rpm)
        left = sum(w.rpm for w in wheels[:2]) / 2
        right = sum(w.rpm for w in wheels[2:]) / 2
        turns.append(geometry.body_velocity(left, right)[1])
    return speeds, turns


def _controller(traction_factor=1.0, **gains):
    return SkidController(
        SkidGeometry(CIRCUMFERENCE, TRACK, traction_factor=traction_factor),
        WheelGains(**gains),
        left_wheels=2,
        right_wheels=2,
        ticks_per_rotation=TICKS,
    )


def _first_motion_s(log):
    return next((i * DT for i, rpm in enumerate(log) if abs(rpm) > 0.05), None)


def test_a_slow_spin_starts_every_wheel_quickly_and_holds_the_speed_asked_for():
    wheels = [StickyWheel() for _ in range(4)]
    controller = _controller()
    speeds, _ = _drive(controller, wheels, 0.0, math.radians(15.0), 5.0)
    for log, target in zip(speeds, controller.targets):
        assert _first_motion_s(log) < 0.5
        settled = log[int(2.0 / DT) :]
        assert abs(sum(settled) / len(settled) - target) < 0.25 * abs(target)
        # and it does not leap far past the setpoint on the way
        assert max(abs(rpm) for rpm in log) < 3.5 * abs(target)


def test_a_wheel_that_sticks_harder_still_starts():
    # one wheel on each side needs more than the others, which is what left a diagonal pair of
    # wheels standing still when each wheel's integrator worked alone
    wheels = [StickyWheel(), StickyWheel(static=0.095), StickyWheel(static=0.095), StickyWheel()]
    speeds, _ = _drive(_controller(), wheels, 0.0, math.radians(15.0), 3.0)
    assert all(_first_motion_s(log) is not None and _first_motion_s(log) < 0.6 for log in speeds)


def test_with_the_traction_factor_the_body_turns_at_the_rate_asked_for():
    asked = math.radians(30.0)
    _, plain = _drive(_controller(), [StickyWheel() for _ in range(4)], 0.0, asked, 5.0)
    _, corrected = _drive(
        _controller(traction_factor=SLIP), [StickyWheel() for _ in range(4)], 0.0, asked, 5.0
    )
    settled = slice(int(2.0 / DT), None)
    plain_rate = sum(plain[settled]) / len(plain[settled])
    corrected_rate = sum(corrected[settled]) / len(corrected[settled])
    # without it the wheels do as they are told and the body turns at half the rate
    assert abs(plain_rate - asked / SLIP) < 0.2 * asked / SLIP
    assert abs(corrected_rate - asked) < 0.2 * asked


def test_straight_line_speed_is_held():
    wheels = [StickyWheel() for _ in range(4)]
    controller = _controller()
    speeds, turns = _drive(controller, wheels, 0.2, 0.0, 4.0)
    target = 0.2 * 60 / CIRCUMFERENCE
    for log in speeds:
        settled = log[int(2.0 / DT) :]
        assert abs(sum(settled) / len(settled) - target) < 0.15 * target
    assert max(abs(t) for t in turns) < 1e-9


def test_a_zero_command_cuts_the_duty_and_forgets_what_the_wheels_needed():
    wheels = [StickyWheel() for _ in range(4)]
    controller = _controller()
    _drive(controller, wheels, 0.0, math.radians(15.0), 2.0)
    assert any(loop.breakaway.boost > 0 or loop.integral != 0 for loop in controller.loops)
    duties = controller.step(0.0, 0.0, [w.rpm for w in wheels], [0.0] * 4, DT)
    assert duties == [0.0] * 4
    assert all(loop.breakaway.boost == 0 and loop.integral == 0 for loop in controller.loops)


def test_reversing_does_not_carry_the_old_direction_over():
    wheels = [StickyWheel() for _ in range(4)]
    controller = _controller()
    _drive(controller, wheels, 0.2, 0.0, 2.0)
    duties = controller.step(-0.2, 0.0, [w.rpm for w in wheels], [0.0] * 4, DT)
    # the wheels are still rolling forward, and the first reverse tick must not push forward
    assert all(d <= 0.0 for d in duties)


def test_duty_stays_inside_its_limit_whatever_the_speed_reading_says():
    controller = _controller(max_duty=0.2)
    for measured in (-1e6, 0.0, 1e6):
        duties = controller.step(3.0, 0.0, [measured] * 4, [5.0] * 4, DT)
        assert all(0.0 <= d <= 0.2 for d in duties)


def test_a_low_battery_gets_more_duty_for_the_same_speed():
    full = _controller(calibration_voltage=40.0, ki=0.0, kp=0.0, breakaway_duty=0.0)
    low = _controller(calibration_voltage=40.0, ki=0.0, kp=0.0, breakaway_duty=0.0)
    at_full = full.step(1.0, 0.0, [0.0] * 4, [0.0] * 4, DT, bus_voltage=40.0)[0]
    at_low = low.step(1.0, 0.0, [0.0] * 4, [0.0] * 4, DT, bus_voltage=35.0)[0]
    assert math.isclose(at_low, at_full * 40.0 / 35.0)


def test_tach_speed_follows_the_time_between_steps():
    speed = TachSpeed(TICKS)
    assert speed.update(0.0, 100) == 0.0
    out = 0.0
    # 6 steps a second is 4 rpm at 90 steps a turn
    for i in range(1, 200):
        now = i * 0.01
        out = speed.update(now, 100 + math.floor(6 * now))
    assert math.isclose(out, 4.0, abs_tol=0.6)
    # it stops: the speed falls as the wait for the next step grows, then reads still
    after_one_step_time = speed.update(1.99 + 0.3, 100 + 11)
    assert 0.0 < after_one_step_time < 4.0
    assert speed.update(1.99 + 1.0, 100 + 11) == 0.0
    # and backwards is negative
    speed.update(4.0, 100 + 10)
    assert speed.update(4.1, 100 + 9) < 0.0


def test_tach_speed_sees_a_leap_at_the_second_step():
    speed = TachSpeed(TICKS)
    speed.update(0.0, 0)
    speed.update(1.0, 1)
    # two steps 30 ms apart is over 20 rpm, and it says so at once
    assert speed.update(1.03, 2) > 20.0


def test_a_straight_crawl_does_not_throw_the_base_forward():
    # rolling straight a wheel takes about 0.05 duty to start and a quarter of that to keep going
    wheels = [StickyWheel(static=0.05, kinetic=0.012) for _ in range(4)]
    for wheel in wheels:
        wheel.RPM_PER_DUTY, wheel.TAU_S = 877.0, 0.6
    controller = _controller()
    speeds, _ = _drive(controller, wheels, 0.08, 0.0, 3.0)
    target = controller.targets[0]
    assert math.isclose(target, 0.08 * 60 / CIRCUMFERENCE)
    for log, wheel in zip(speeds, wheels):
        assert _first_motion_s(log) < 0.5
        assert max(abs(rpm) for rpm in log) < 2.5 * target
        # how far it went is what a goal a few centimetres away cares about
        assert abs(wheel.revs * CIRCUMFERENCE - 0.08 * 3.0) < 0.04
        settled = log[int(1.5 / DT) :]
        assert min(settled) > 0.5 * target and max(settled) < 1.5 * target


def test_a_wheel_that_needs_nearly_as_much_to_keep_turning_does_not_stop_and_start():
    # on the rover a wheel started at 0.06 to 0.10 duty and stood still again at 0.6 of that
    wheels = [StickyWheel(static=s, kinetic=0.85 * s) for s in (0.06, 0.10, 0.07, 0.09)]
    controller = _controller()
    speeds, _ = _drive(controller, wheels, 0.0, math.radians(15.0), 8.0)
    for log, target in zip(speeds, controller.targets):
        settled = log[int(4.0 / DT) :]
        assert abs(sum(settled) / len(settled) - target) < 0.3 * abs(target)
        stopped = sum(1 for rpm in settled if abs(rpm) < 0.05) / len(settled)
        assert stopped < 0.2
