"""Wheel speed control for a skid-steer base, with no I/O so it can be run against a simulation."""

import math
from collections import deque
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
    # the battery voltage rpm_per_duty was measured at. With it set, duty is scaled up as the
    # battery runs down, since the same duty gives less speed at a lower voltage. 0 turns it off.
    calibration_voltage: float = 0.0


@dataclass
class TachSpeed:
    """Wheel speed from how far the tachometer moved over the last moment.

    The speed a VESC reports comes in bursts at a few rpm, a pulse for each step of the motor and
    zero between them, which is no use to a speed loop. Counting steps over a window gives a steady
    number down to one step in the window, at the price of lagging by half of it.
    """

    ticks_per_rotation: float
    window_s: float = 0.5
    samples: deque = field(default_factory=deque)

    def reset(self) -> None:
        self.samples.clear()

    def update(self, now: float, tach: float) -> float:
        """Takes the count at this time and returns the speed in rpm, 0 until there is a window."""
        self.samples.append((now, tach))
        # keep one sample from before the window, so the span is always the whole window
        while len(self.samples) > 2 and now - self.samples[1][0] >= self.window_s:
            self.samples.popleft()
        then, old = self.samples[0]
        if now - then < 0.2 * self.window_s:
            return 0.0
        return (tach - old) / self.ticks_per_rotation / (now - then) * 60.0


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
    ) -> float:
        """Returns the duty to send this tick.

        since_tick_s is how long ago the wheel's tachometer last changed, or None if it never has.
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
        return [
            loop.step(target, measured, since, dt, bus_voltage)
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
