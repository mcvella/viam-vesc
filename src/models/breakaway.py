"""Extra duty that gets a stuck wheel turning under closed-loop RPM."""

from dataclasses import dataclass

# A wheel counts as stuck when its tachometer has not ticked for this many tick intervals at the
# speed asked for, held between the two bounds so a slow crawl is not taken for a stall and a
# fast setpoint still waits long enough for one status frame.
STALL_TICK_INTERVALS = 2.0
STALL_AFTER_MIN_S = 0.15
STALL_AFTER_MAX_S = 0.6
# The wheel is running away once it is this far past the speed asked for.
OVERSPEED_RATIO = 1.5
OVERSPEED_MARGIN_RPM = 2.0
# A wheel that is only a little fast gives the boost back at this fraction of the rate, so the
# boost settles near what the wheel needs and is gone at speeds where it was never needed.
EASE_OFF_FRACTION = 0.25


@dataclass
class Breakaway:
    """Duty added on top of the RPM feedforward while a wheel is not turning.

    A wheel on the floor needs more duty to start than to keep going, and far more when a skid
    steer base has to drag it sideways through a turn. The feedforward for a slow setpoint is
    well below that, so the wheel sits still. While the tachometer shows no motion we raise the
    boost at a fixed rate, the same for every wheel, so the wheels of a base break free together.
    Once the wheel moves we keep part of the boost, since the friction that held it is still
    there, and we take it off again while the wheel runs faster than its setpoint.

    The boost is dropped when the setpoint goes to zero or changes direction. A new setpoint in
    the same direction keeps it, because a base driven by a stream of velocity commands would
    otherwise start from nothing on every one.
    """

    max_duty: float = 0.0
    rate: float = 0.3
    hold: float = 0.6
    boost: float = 0.0
    direction: int = 0
    was_stalled: bool = False

    @property
    def enabled(self) -> bool:
        return self.max_duty > 0.0 and self.rate > 0.0

    def reset(self) -> None:
        self.boost = 0.0
        self.direction = 0
        self.was_stalled = False

    def step(
        self,
        setpoint_rpm: float,
        since_tick_s,
        measured_rpm: float,
        dt: float,
        ticks_per_rotation: float,
    ) -> float:
        """Returns the signed duty to add this tick.

        since_tick_s is how long ago the tachometer last changed, or None if it never has.
        """
        if not self.enabled or abs(setpoint_rpm) < 1e-9:
            self.reset()
            return 0.0
        direction = 1 if setpoint_rpm > 0 else -1
        if direction != self.direction:
            self.reset()
            self.direction = direction

        tick_interval = 60.0 / (abs(setpoint_rpm) * max(abs(ticks_per_rotation), 1e-9))
        stall_after = min(
            STALL_AFTER_MAX_S, max(STALL_AFTER_MIN_S, STALL_TICK_INTERVALS * tick_interval)
        )
        if since_tick_s is None or since_tick_s > stall_after:
            self.boost = min(self.max_duty, self.boost + self.rate * dt)
            self.was_stalled = True
        else:
            if self.was_stalled:
                self.boost *= self.hold
                self.was_stalled = False
            speed = measured_rpm * direction
            if speed > OVERSPEED_RATIO * abs(setpoint_rpm) + OVERSPEED_MARGIN_RPM:
                self.boost = max(0.0, self.boost - self.rate * dt)
            elif speed > abs(setpoint_rpm):
                self.boost = max(0.0, self.boost - EASE_OFF_FRACTION * self.rate * dt)
        return direction * self.boost
