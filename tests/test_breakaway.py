"""The breakaway boost, by itself and driving a simulated wheel that sticks."""

import importlib.util
import math
import os

# loaded by path so the test does not need the viam sdk that the models package imports
_spec = importlib.util.spec_from_file_location(
    "breakaway",
    os.path.join(os.path.dirname(__file__), "..", "src", "models", "breakaway.py"),
)
_mod = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(_mod)
Breakaway = _mod.Breakaway

DT = 0.01
TICKS = 90.0


def test_off_by_default():
    b = Breakaway()
    assert not b.enabled
    for _ in range(200):
        assert b.step(5.0, None, 0.0, DT, TICKS) == 0.0


def test_boost_climbs_while_stalled_and_stops_at_the_cap():
    b = Breakaway(max_duty=0.1, rate=0.3)
    assert b.step(5.0, None, 0.0, DT, TICKS) == 0.3 * DT
    for _ in range(100):
        boost = b.step(5.0, 2.0, 0.0, DT, TICKS)
    assert boost == 0.1
    # a wheel asked to go backwards is pushed backwards
    b.reset()
    assert b.step(-5.0, None, 0.0, DT, TICKS) == -0.3 * DT


def test_a_slow_wheel_between_ticks_is_not_stalled():
    # 4 rpm on a 90 tick wheel ticks every 167 ms, so 200 ms without one is normal
    b = Breakaway(max_duty=0.1, rate=0.3)
    assert b.step(4.0, 0.2, 4.0, DT, TICKS) == 0.0
    assert b.step(4.0, 0.5, 4.0, DT, TICKS) > 0.0


def test_part_of_the_boost_is_kept_once_the_wheel_moves():
    b = Breakaway(max_duty=0.1, rate=0.3, hold=0.6)
    for _ in range(20):
        peak = b.step(5.0, 2.0, 0.0, DT, TICKS)
    kept = b.step(5.0, 0.01, 3.0, DT, TICKS)
    assert math.isclose(kept, 0.6 * peak)
    # and it is cut once only, not on every tick the wheel keeps moving
    assert b.step(5.0, 0.01, 5.0, DT, TICKS) == kept


def test_boost_comes_off_when_the_wheel_runs_away():
    b = Breakaway(max_duty=0.1, rate=0.3, hold=1.0)
    for _ in range(20):
        b.step(5.0, 2.0, 0.0, DT, TICKS)
    held = b.step(5.0, 0.01, 5.0, DT, TICKS)
    # a little fast gives it back slowly, well past the setpoint gives it back at the full rate
    eased = b.step(5.0, 0.01, 6.0, DT, TICKS)
    assert math.isclose(held - eased, 0.25 * 0.3 * DT)
    assert math.isclose(eased - b.step(5.0, 0.01, 20.0, DT, TICKS), 0.3 * DT)
    for _ in range(100):
        boost = b.step(5.0, 0.01, 20.0, DT, TICKS)
    assert boost == 0.0


def test_a_stream_of_setpoints_keeps_the_boost_and_a_stop_or_reverse_drops_it():
    b = Breakaway(max_duty=0.1, rate=0.3)
    for _ in range(10):
        b.step(5.0, 2.0, 0.0, DT, TICKS)
    assert b.step(6.0, 2.0, 0.0, DT, TICKS) > 10 * 0.3 * DT
    assert b.step(0.0, 2.0, 0.0, DT, TICKS) == 0.0
    assert b.boost == 0.0
    for _ in range(10):
        b.step(5.0, 2.0, 0.0, DT, TICKS)
    # the first tick the other way starts again from nothing
    assert b.step(-5.0, 2.0, 0.0, DT, TICKS) == -0.3 * DT


class StickyWheel:
    """A wheel that needs STATIC duty to start and KINETIC to keep turning."""

    STATIC = 0.07
    KINETIC = 0.03
    RPM_PER_DUTY = 300.0
    TAU_S = 0.2

    def __init__(self):
        self.rpm = 0.0
        self.revs = 0.0

    def step(self, duty, dt):
        moving = abs(self.rpm) > 0.05
        if not moving and abs(duty) < self.STATIC:
            self.rpm = 0.0
        else:
            drive = max(0.0, abs(duty) - self.KINETIC) * self.RPM_PER_DUTY
            target = math.copysign(drive, duty)
            self.rpm += (target - self.rpm) * dt / self.TAU_S
        self.revs += self.rpm / 60.0 * dt
        return math.floor(self.revs * TICKS)


def _run(setpoint, breakaway, seconds, duty_ref=877.0, ki=0.005, max_duty=0.5):
    """The module's loop on the wheel above: feedforward, crawl floor, boost, then the tach trim.

    Returns the time the wheel first turned (None if it never did) and its speeds over the run.
    """
    wheel = StickyWheel()
    tach_last, tach_last_t, measured, integral = 0, None, 0.0, 0.0
    first_motion, speeds = None, []
    t = 0.0
    while t < seconds:
        duty = setpoint / duty_ref
        floor = 0.05 * min(1.0, abs(setpoint) / 25.0)
        if 0.0 < abs(duty) < floor:
            duty = math.copysign(floor, duty)
        since = None if tach_last_t is None else t - tach_last_t
        duty += breakaway.step(setpoint, since, measured, DT, TICKS)
        duty = max(-max_duty, min(max_duty, duty))
        integral += (setpoint - measured) * DT
        trim = max(-0.2 * max_duty, min(0.2 * max_duty, ki * integral))
        duty = max(-max_duty, min(max_duty, duty + trim))

        tach = wheel.step(duty, DT)
        t += DT
        if tach != tach_last:
            if tach_last_t is not None:
                instant = (tach - tach_last) / TICKS / max(t - tach_last_t, 1e-3) * 60.0
                measured = 0.8 * measured + 0.2 * instant
            tach_last, tach_last_t = tach, t
            if first_motion is None:
                first_motion = t
        speeds.append(wheel.rpm)
    return first_motion, speeds


def test_a_stuck_wheel_starts_in_a_fraction_of_the_time():
    # 3.8 rpm is what a 15 deg/s spin asks of a 387 mm wide base on 798 mm wheels
    slow, _ = _run(3.8, Breakaway(), 6.0)
    fast, speeds = _run(3.8, Breakaway(max_duty=0.12, rate=0.3), 6.0)
    assert slow is not None and slow > 2.5
    assert fast is not None and fast < 0.5
    # and it keeps turning the right way after it breaks free
    assert min(speeds[int(1.0 / DT) :]) > 0.0


def test_a_wheel_that_starts_by_itself_gets_little_boost():
    # the feedforward for 80 rpm is over the static friction, so the wheel ticks within a few
    # loops and the boost stops growing at a fraction of its cap
    start, plain = _run(80.0, Breakaway(), 3.0)
    breakaway = Breakaway(max_duty=0.12, rate=0.3)
    boosted_start, boosted = _run(80.0, breakaway, 3.0)
    assert boosted_start == start
    assert breakaway.boost < 0.025
    assert boosted[-1] >= plain[-1]
