"""Wheel speed control for a skid-steer base, with no I/O so it can be run against a simulation."""

import math
from collections.abc import Sequence
from dataclasses import dataclass, field

from .breakaway import Breakaway


@dataclass
class SkidGeometry:
    """Turns a body velocity into wheel speeds and back.

    A skid-steer base drags its wheels sideways when it turns, so it turns slower than the wheel
    speeds and the track width say. traction_factor is how many times wider the base behaves than
    it measures: 1.0 is a base whose wheels roll without slipping, and a four-wheel base on a hard
    floor is somewhere around 1.5 to 2.5.
    """

    wheel_circumference_m: float
    track_width_m: float
    traction_factor: float = 1.0

    @property
    def effective_track_m(self) -> float:
        return self.track_width_m * self.traction_factor

    def wheel_rpm(self, linear_mps: float, angular_rad_s: float) -> tuple[float, float]:
        """Left and right wheel RPM for a forward speed and a turn rate (positive is to the left)."""
        half = 0.5 * angular_rad_s * self.effective_track_m
        to_rpm = 60.0 / self.wheel_circumference_m
        return (linear_mps - half) * to_rpm, (linear_mps + half) * to_rpm

    def body_velocity(self, left_rpm: float, right_rpm: float) -> tuple[float, float]:
        """Forward speed in m/s and turn rate in rad/s that the wheel speeds amount to."""
        left = left_rpm * self.wheel_circumference_m / 60.0
        right = right_rpm * self.wheel_circumference_m / 60.0
        return 0.5 * (left + right), (right - left) / self.effective_track_m


@dataclass
class WheelGains:
    """How one wheel's duty is worked out from the speed asked for and the speed measured."""

    # the wheel's free-running RPM at full duty, so rpm / rpm_per_duty is the duty that holds a speed
    rpm_per_duty: float = 877.0
    kp: float = 0.002
    ki: float = 0.01
    max_duty: float = 0.5
    # the most duty the speed error may add or take away, so a bad speed reading cannot run the wheel
    correction_limit: float = 0.15
    breakaway_duty: float = 0.1
    breakaway_rate: float = 0.3
    breakaway_hold: float = 0.6
    # the same for a base driving straight, where a wheel that has started rolls on far less duty
    # than it took to start. Keeping more than this throws the base forward before the speed loop
    # can take the duty off. A command between straight and a spin on the spot gets a value between.
    breakaway_hold_straight: float = 0.15
    # the battery voltage rpm_per_duty was measured at. With it set, duty is scaled up as the
    # battery runs down, since the same duty gives less speed at a lower voltage. 0 turns it off.
    calibration_voltage: float = 0.0


@dataclass
class TachSpeed:
    """Wheel speed from the time between steps of the tachometer.

    The speed a VESC reports comes in bursts at a few rpm, a pulse for each step of the motor and
    zero between them, which is no use to a speed loop. Counting steps over a window is steady but
    lags by half the window, and a wheel that leaps as it breaks free is going fast before the count
    shows it. The time from one step to the next gives the speed as soon as the second step is in.
    """

    ticks_per_rotation: float
    # with no step for this long the wheel is taken to be standing still
    still_after_s: float = 0.6
    last_tach: float | None = None
    tick_time: float | None = None
    # steps a second at the last step, signed
    rate: float = 0.0

    def reset(self) -> None:
        self.last_tach = None
        self.tick_time = None
        self.rate = 0.0

    def update(self, now: float, tach: float) -> float:
        """Takes the count at this time and returns the speed in rpm."""
        if self.last_tach is None:
            self.last_tach, self.tick_time = tach, now
            return 0.0
        if tach != self.last_tach:
            if now > self.tick_time:
                self.rate = (tach - self.last_tach) / (now - self.tick_time)
            self.last_tach, self.tick_time = tach, now
        idle = now - self.tick_time
        if idle >= self.still_after_s:
            self.rate = 0.0
            return 0.0
        rate = self.rate
        # a wheel that has not stepped for this long is turning slower than one step in that time,
        # whatever it was doing at its last step
        if idle > 0.0 and abs(rate) > 1.0 / idle:
            rate = math.copysign(1.0 / idle, rate)
        return rate / self.ticks_per_rotation * 60.0


@dataclass
class WheelLoop:
    """Duty for one wheel: a feedforward for the speed asked for, a boost while the wheel is stuck,
    and a correction from the measured speed."""

    gains: WheelGains
    ticks_per_rotation: float
    integral: float = 0.0
    direction: int = 0
    breakaway: Breakaway = field(default_factory=Breakaway)

    def __post_init__(self) -> None:
        self.breakaway = Breakaway(
            max_duty=self.gains.breakaway_duty,
            rate=self.gains.breakaway_rate,
            hold=self.gains.breakaway_hold,
        )

    def reset(self) -> None:
        self.integral = 0.0
        self.direction = 0
        self.breakaway.reset()

    def step(
        self,
        target_rpm: float,
        measured_rpm: float,
        since_tick_s: float | None,
        dt: float,
        bus_voltage: float = 0.0,
        turn_fraction: float = 1.0,
    ) -> float:
        """Returns the duty to send this tick.

        since_tick_s is how long ago the wheel's tachometer last changed, or None if it never has.
        turn_fraction is how much of the base's command is turning: 0 driving straight, 1 for a
        spin on the spot.
        """
        g = self.gains
        if abs(target_rpm) < 1e-9:
            self.reset()
            return 0.0
        direction = 1 if target_rpm > 0 else -1
        if direction != self.direction:
            self.reset()
            self.direction = direction

        feedforward = target_rpm / g.rpm_per_duty
        if g.calibration_voltage > 0.0 and bus_voltage > 0.0:
            feedforward *= g.calibration_voltage / bus_voltage

        turn = max(0.0, min(1.0, turn_fraction))
        self.breakaway.hold = g.breakaway_hold_straight + (g.breakaway_hold - g.breakaway_hold_straight) * turn
        boost = self.breakaway.step(target_rpm, since_tick_s, measured_rpm, dt, self.ticks_per_rotation)

        error = target_rpm - measured_rpm
        if g.ki > 0.0:
            if boost != 0.0 and not self.breakaway.was_stalled:
                # the wheel has started, so what is left of the boost goes into the integral and
                # the speed error alone moves the duty from here. Kept apart, the boost dropping
                # and the integral catching up took turns and the wheel surged.
                self.integral += boost / g.ki
                self.breakaway.boost = 0.0
                boost = 0.0
            # the integral also grows while the wheel is stuck, so a wheel that needs nearly as
            # much duty to keep turning as to start is not left to stop again
            self.integral += error * dt
            limit = g.correction_limit / g.ki
            self.integral = max(-limit, min(limit, self.integral))
        correction = g.kp * error + g.ki * self.integral
        correction = max(-g.correction_limit, min(g.correction_limit, correction))

        duty = feedforward + boost + correction
        # never push against the direction asked for, the wheel is slowed by taking duty away
        if duty * direction < 0.0:
            duty = 0.0
        return max(-g.max_duty, min(g.max_duty, duty))


class SkidController:
    """Duties for every wheel of a skid-steer base from one body velocity command."""

    def __init__(
        self,
        geometry: SkidGeometry,
        gains: WheelGains,
        left_wheels: int,
        right_wheels: int,
        ticks_per_rotation: float,
    ):
        self.geometry = geometry
        self.left_wheels = left_wheels
        self.right_wheels = right_wheels
        self.loops: list[WheelLoop] = [
            WheelLoop(gains, ticks_per_rotation) for _ in range(left_wheels + right_wheels)
        ]
        self.targets: list[float] = [0.0] * len(self.loops)

    def reset(self) -> None:
        for loop in self.loops:
            loop.reset()
        self.targets = [0.0] * len(self.loops)

    def step(
        self,
        linear_mps: float,
        angular_rad_s: float,
        measured_rpm: Sequence[float],
        since_tick_s: Sequence[float | None],
        dt: float,
        bus_voltage: float = 0.0,
    ) -> list[float]:
        """Returns one duty per wheel, the left wheels first, then the right.

        measured_rpm and since_tick_s are in the same order.
        """
        left, right = self.geometry.wheel_rpm(linear_mps, angular_rad_s)
        self.targets = [left] * self.left_wheels + [right] * self.right_wheels
        # the sides run against each other for a spin and together for a straight line
        total = abs(left) + abs(right)
        turn_fraction = abs(right - left) / total if total > 1e-9 else 0.0
        return [
            loop.step(target, measured, since, dt, bus_voltage, turn_fraction)
            for loop, target, measured, since in zip(self.loops, self.targets, measured_rpm, since_tick_s)
        ]

    def body_velocity(self, measured_rpm: Sequence[float]) -> tuple[float, float]:
        """Forward speed and turn rate from the measured wheel speeds, each side averaged."""
        left = sum(measured_rpm[: self.left_wheels]) / max(1, self.left_wheels)
        right = sum(measured_rpm[self.left_wheels :]) / max(1, self.right_wheels)
        return self.geometry.body_velocity(left, right)


def battery_percent(voltage: float, empty_voltage: float, full_voltage: float) -> float:
    """Charge as a straight line between the empty and full voltages, held to 0 to 100.

    A battery's voltage sags under load, so this reads low while the base is driving.
    """
    if full_voltage <= empty_voltage or not math.isfinite(voltage):
        return 0.0
    return max(0.0, min(100.0, 100.0 * (voltage - empty_voltage) / (full_voltage - empty_voltage)))
