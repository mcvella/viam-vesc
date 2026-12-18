"""A skid-steer base that drives its VESCs over CAN itself, with wheel speed feedback."""

import asyncio
import math
import time
from collections import deque
from collections.abc import Mapping, Sequence
from typing import Any, ClassVar, Self

from viam.components.base import Base, Vector3
from viam.proto.app.robot import ComponentConfig
from viam.proto.common import Geometry, ResourceName
from viam.resource.base import ResourceBase
from viam.resource.easy_resource import EasyResource
from viam.resource.types import Model, ModelFamily
from viam.utils import ValueTypes, struct_to_dict

from .can_transport import CanTransport
from .skid_control import SkidController, SkidGeometry, TachSpeed, WheelGains, battery_percent

# VESC counts six tachometer steps for each electrical revolution.
TACH_STEPS_PER_ELECTRICAL_REV = 6.0
# After a stop we keep sending zero duty for this long, then go quiet and let the controllers'
# own timeout hold the motors off.
STOP_HOLD_S = 0.5
# Below this wheel speed we count tachometer steps, and above it we take the speed the VESC
# reports, which is steady once the motor turns fast enough and does not lag.
TACH_SPEED_BELOW_RPM = 20.0
# The trace keeps one row in every few ticks of the loop, for about this long.
TRACE_HZ = 20.0
TRACE_SECONDS = 40.0


def _ids(attributes: Mapping[str, Any], key: str) -> list[int]:
    raw = attributes.get(key)
    if not isinstance(raw, (list, tuple)) or not raw:
        raise ValueError(f"'{key}' must be a list of VESC controller ids")
    return [int(v) for v in raw]


class SkidSteerBase(Base, EasyResource):
    """Drives every wheel of a skid-steer base from one control loop.

    A wheeled base built from separate motor components sends each motor a speed and leaves it to
    get there alone. On a skid-steer base that fails at low speed: the wheels have to be dragged
    sideways to turn, the duty a slow speed asks for does not move them, and each motor works that
    out at its own pace. Here one loop reads all the controllers, starts stuck wheels together, and
    corrects each wheel's duty from its measured speed.

    The base opens its own connection to each controller, so the same controller ids should not
    also be driven by a motor component.
    """

    MODEL: ClassVar[Model] = Model(ModelFamily("mcvella", "vesc"), "skid-steer")

    def __init__(self, name: str):
        super().__init__(name)
        self._transports: list[CanTransport] = []
        self._controller: SkidController | None = None
        self._lock = asyncio.Lock()
        self._task: asyncio.Task | None = None
        # what the loop is asked to do: "idle", "velocity" or "power"
        self._mode = "idle"
        self._linear_mps = 0.0
        self._angular_rad_s = 0.0
        self._power: tuple[float, float] = (0.0, 0.0)
        self._command_time = 0.0
        # bumped by every command, so a move_straight or spin can tell it has been replaced
        self._generation = 0
        self._measured: list[float] = []
        self._duties: list[float] = []
        self._voltage = 0.0
        self._current_in = 0.0
        self._watt_hours = 0.0
        self._fet_temp = 0.0
        self._last_error = ""
        self._trace: deque[list[float]] = deque(maxlen=int(TRACE_HZ * TRACE_SECONDS))
        self._trace_tick = 0

    @classmethod
    def new(cls, config: ComponentConfig, dependencies: Mapping[ResourceName, ResourceBase]) -> Self:
        # EasyResource only makes the object, so the config has to be applied here
        self = cls(config.name)
        self.reconfigure(config, dependencies)
        return self

    @classmethod
    def validate_config(cls, config: ComponentConfig) -> tuple[Sequence[str], Sequence[str]]:
        attributes = struct_to_dict(config.attributes)
        if not attributes.get("interface"):
            raise ValueError("'interface' is required, for example 'can0'")
        left, right = _ids(attributes, "left_ids"), _ids(attributes, "right_ids")
        if set(left) & set(right):
            raise ValueError("a controller id cannot be on both sides")
        for key in ("wheel_circumference_mm", "width_mm"):
            if float(attributes.get(key, 0.0)) <= 0.0:
                raise ValueError(f"'{key}' is required and must be above 0")
        return [], []

    def reconfigure(self, config: ComponentConfig, dependencies: Mapping[ResourceName, ResourceBase]):
        attributes = struct_to_dict(config.attributes)
        self._close_transports()

        self._interface = str(attributes["interface"])
        self._left_ids = _ids(attributes, "left_ids")
        self._right_ids = _ids(attributes, "right_ids")
        self._signs = [-1.0 if attributes.get("left_inverted") else 1.0] * len(self._left_ids) + [
            -1.0 if attributes.get("right_inverted") else 1.0
        ] * len(self._right_ids)
        self._ticks = float(attributes.get("ticks_per_rotation", 90.0))
        if self._ticks <= 0.0:
            raise ValueError("ticks_per_rotation must be above 0")
        self._pole_pairs = self._ticks / TACH_STEPS_PER_ELECTRICAL_REV
        self._geometry = SkidGeometry(
            wheel_circumference_m=float(attributes["wheel_circumference_mm"]) / 1000.0,
            track_width_m=float(attributes["width_mm"]) / 1000.0,
            traction_factor=max(0.1, float(attributes.get("traction_factor", 1.0))),
        )
        defaults = WheelGains()
        self._gains = WheelGains(
            rpm_per_duty=max(10.0, float(attributes.get("rpm_duty_ref", defaults.rpm_per_duty))),
            kp=float(attributes.get("rpm_kp", defaults.kp)),
            ki=float(attributes.get("rpm_ki", defaults.ki)),
            max_duty=min(1.0, max(0.01, float(attributes.get("max_power_pct", defaults.max_duty)))),
            correction_limit=float(attributes.get("rpm_correction_limit", defaults.correction_limit)),
            breakaway_duty=max(0.0, float(attributes.get("rpm_breakaway_duty", defaults.breakaway_duty))),
            breakaway_rate=max(0.0, float(attributes.get("rpm_breakaway_rate", defaults.breakaway_rate))),
            breakaway_hold=min(1.0, max(0.0, float(attributes.get("rpm_breakaway_hold", defaults.breakaway_hold)))),
            breakaway_hold_straight=min(
                1.0,
                max(0.0, float(attributes.get("rpm_breakaway_hold_straight", defaults.breakaway_hold_straight))),
            ),
            calibration_voltage=max(0.0, float(attributes.get("calibration_voltage", 0.0))),
        )
        self._controller = SkidController(
            self._geometry, self._gains, len(self._left_ids), len(self._right_ids), self._ticks
        )
        self._interval = 1.0 / min(200.0, max(10.0, float(attributes.get("control_hz", 100.0))))
        # 0 keeps a command until the next one, as other Viam bases do
        self._command_timeout = max(0.0, float(attributes.get("command_timeout_s", 0.0)))
        self._status_timeout = max(0.05, float(attributes.get("status_timeout_s", 0.5)))
        self._battery_empty = float(attributes.get("battery_empty_voltage", 34.0))
        self._battery_full = float(attributes.get("battery_full_voltage", 42.0))

        count = len(self._signs)
        self._measured = [0.0] * count
        self._speed_age: list[float | None] = [None] * count
        self._tach_speed = [TachSpeed(self._ticks) for _ in range(count)]
        self._duties = [0.0] * count
        self._tach_last: list[float | None] = [None] * count
        self._tick_time: list[float | None] = [None] * count
        self._mode = "idle"
        self._generation += 1

        for vesc_id in self._left_ids + self._right_ids:
            transport = CanTransport(self._interface, vesc_id, debug=False, logger=self.logger)
            transport.open()
            self._transports.append(transport)
        self.logger.info(
            "skid-steer base on %s: left=%s right=%s track=%.3f m x %.2f wheel=%.3f m "
            "rpm_duty_ref=%.0f kp=%s ki=%s max_duty=%.2f breakaway=%.3f",
            self._interface,
            self._left_ids,
            self._right_ids,
            self._geometry.track_width_m,
            self._geometry.traction_factor,
            self._geometry.wheel_circumference_m,
            self._gains.rpm_per_duty,
            self._gains.kp,
            self._gains.ki,
            self._gains.max_duty,
            self._gains.breakaway_duty,
        )

    def _close_transports(self) -> None:
        for transport in self._transports:
            try:
                transport.set_duty(0.0)
                transport.close()
            except Exception as e:  # a controller that is already gone must not stop the rest closing
                self.logger.warning(f"closing VESC {transport.vesc_id}: {e}")
        self._transports = []

    def _read_wheels(self, now: float) -> str | None:
        """Updates the measured speeds and tick times. Returns what is wrong if a controller is silent."""
        wall = time.time()
        voltages = []
        current_in = watt_hours = fet_temp = 0.0
        for i, transport in enumerate(self._transports):
            status = transport.get_status()
            if status is None or wall - status.status5_last_update > self._status_timeout:
                return f"no status from VESC {transport.vesc_id} for {self._status_timeout:.2f} s"
            if self._tach_last[i] is None or status.tachometer != self._tach_last[i]:
                # the first reading is not a tick, so a wheel that has never moved reads as stuck
                if self._tach_last[i] is not None:
                    self._tick_time[i] = now
                self._tach_last[i] = status.tachometer
            self._speed_age[i] = wall - status.status1_last_update if status.status1_last_update > 0.0 else None
            counted = self._signs[i] * self._tach_speed[i].update(now, status.tachometer)
            reported = self._signs[i] * status.rpm / self._pole_pairs
            fresh = wall - status.status1_last_update <= self._status_timeout
            # at a few rpm the reported speed is a pulse for each step of the motor and zero between
            # them, so it is only taken once it reads fast. It is not held back until the count
            # agrees, because the count lags and a wheel that leaps as it starts would be seen late.
            self._measured[i] = reported if fresh and abs(reported) >= TACH_SPEED_BELOW_RPM else counted
            if status.input_voltage > 0.0:
                voltages.append(status.input_voltage)
            # these come in frames a controller may not be set to send, and then they stay at zero
            current_in += status.current_in
            watt_hours += status.watt_hours - status.watt_hours_charged
            fet_temp = max(fet_temp, status.fet_temp)
        if voltages:
            self._voltage = sum(voltages) / len(voltages)
        self._current_in, self._watt_hours, self._fet_temp = current_in, watt_hours, fet_temp
        return None

    async def _loop(self) -> None:
        """Sends every wheel a duty each tick until the base has been idle for a moment."""
        idle_since: float | None = None
        while True:
            start = time.monotonic()
            async with self._lock:
                mode = self._mode
                if (
                    mode != "idle"
                    and self._command_timeout > 0.0
                    and start - self._command_time > self._command_timeout
                ):
                    self._last_error = f"no command for {self._command_timeout:.2f} s, stopped"
                    self.logger.warning(self._last_error)
                    mode = self._mode = "idle"
                problem = self._read_wheels(start)
                if problem is not None and mode != "idle":
                    self._last_error = problem
                    self.logger.error(f"{problem}, stopping the base")
                    mode = self._mode = "idle"

                if mode == "velocity" and self._controller is not None:
                    since = [None if t is None else start - t for t in self._tick_time]
                    duties = self._controller.step(
                        self._linear_mps, self._angular_rad_s, self._measured, since, self._interval, self._voltage
                    )
                elif mode == "power":
                    left, right = self._power
                    duties = [left] * len(self._left_ids) + [right] * len(self._right_ids)
                else:
                    if self._controller is not None:
                        self._controller.reset()
                    duties = [0.0] * len(self._transports)
                self._duties = duties
                self._record(mode, duties)
                for transport, sign, duty in zip(self._transports, self._signs, duties):
                    transport.set_duty(sign * duty)

                if mode == "idle":
                    idle_since = idle_since if idle_since is not None else start
                    if start - idle_since > STOP_HOLD_S:
                        self._task = None
                        return
                else:
                    idle_since = None
            await asyncio.sleep(max(0.0, self._interval - (time.monotonic() - start)))

    def _record(self, mode: str, duties: list[float]) -> None:
        """Keeps what the loop saw and sent, so a move can be looked at after it is over."""
        self._trace_tick += 1
        if mode == "idle" or self._trace_tick % max(1, round(1.0 / (self._interval * TRACE_HZ))) != 0:
            return
        targets = self._controller.targets if mode == "velocity" and self._controller is not None else []
        row = [time.time()]
        for i in range(len(self._transports)):
            row += [
                targets[i] if i < len(targets) else 0.0,
                self._measured[i],
                duties[i],
                self._controller.loops[i].breakaway.boost if self._controller is not None else 0.0,
                self._signs[i] * (self._tach_last[i] or 0.0),
            ]
        self._trace.append(row)

    def _ensure_loop(self) -> None:
        if self._task is None or self._task.done():
            self._task = asyncio.create_task(self._loop())

    async def _command(self, mode: str, **fields: Any) -> int:
        """Sets what the loop should do and returns the generation of this command."""
        async with self._lock:
            if not self._transports:
                raise RuntimeError("the base has no open CAN connection")
            self._mode = mode
            for key, value in fields.items():
                setattr(self, key, value)
            self._command_time = time.monotonic()
            self._generation += 1
            if mode != "idle":
                self._last_error = ""
            self._ensure_loop()
            return self._generation

    async def set_velocity(
        self,
        linear: Vector3,
        angular: Vector3,
        *,
        extra: dict[str, Any] | None = None,
        timeout: float | None = None,
        **kwargs,
    ):
        linear_mps = linear.y / 1000.0
        angular_rad_s = math.radians(angular.z)
        if abs(linear_mps) < 1e-9 and abs(angular_rad_s) < 1e-9:
            await self._command("idle")
            return
        await self._command("velocity", _linear_mps=linear_mps, _angular_rad_s=angular_rad_s)

    async def set_power(
        self,
        linear: Vector3,
        angular: Vector3,
        *,
        extra: dict[str, Any] | None = None,
        timeout: float | None = None,
        **kwargs,
    ):
        limit = self._gains.max_duty
        left = max(-limit, min(limit, (linear.y - angular.z) * limit))
        right = max(-limit, min(limit, (linear.y + angular.z) * limit))
        if abs(left) < 1e-9 and abs(right) < 1e-9:
            await self._command("idle")
            return
        await self._command("power", _power=(left, right))

    async def stop(self, *, extra: dict[str, Any] | None = None, timeout: float | None = None, **kwargs):
        await self._command("idle")

    def _travel(self) -> tuple[float, float]:
        """Metres each side has rolled, from the tachometers, each side averaged."""
        revs = [
            sign * (tach or 0.0) / self._ticks for sign, tach in zip(self._signs, self._tach_last)
        ]
        split = len(self._left_ids)
        circumference = self._geometry.wheel_circumference_m
        return (
            circumference * sum(revs[:split]) / max(1, split),
            circumference * sum(revs[split:]) / max(1, len(revs) - split),
        )

    async def _run_until(self, generation: int, done) -> None:
        """Waits for done() to hold, then stops, unless another command has taken over meanwhile."""
        while True:
            await asyncio.sleep(self._interval)
            async with self._lock:
                if self._generation != generation or self._mode == "idle":
                    return
                finished = done()
            if finished:
                await self.stop()
                return

    async def move_straight(
        self,
        distance: int,
        velocity: float,
        *,
        extra: dict[str, Any] | None = None,
        timeout: float | None = None,
        **kwargs,
    ):
        if distance == 0 or velocity == 0:
            await self.stop()
            return
        direction = math.copysign(1.0, distance) * math.copysign(1.0, velocity)
        start = sum(self._travel()) / 2.0
        generation = await self._command(
            "velocity", _linear_mps=direction * abs(velocity) / 1000.0, _angular_rad_s=0.0
        )
        goal = abs(distance) / 1000.0
        await self._run_until(generation, lambda: abs(sum(self._travel()) / 2.0 - start) >= goal)

    async def spin(
        self,
        angle: float,
        velocity: float,
        *,
        extra: dict[str, Any] | None = None,
        timeout: float | None = None,
        **kwargs,
    ):
        if angle == 0 or velocity == 0:
            await self.stop()
            return
        direction = math.copysign(1.0, angle) * math.copysign(1.0, velocity)
        left0, right0 = self._travel()
        generation = await self._command(
            "velocity", _linear_mps=0.0, _angular_rad_s=direction * math.radians(abs(velocity))
        )
        goal = math.radians(abs(angle))
        track = self._geometry.effective_track_m

        def turned() -> bool:
            left, right = self._travel()
            return abs((right - right0) - (left - left0)) / track >= goal

        await self._run_until(generation, turned)

    async def is_moving(self) -> bool:
        return self._mode != "idle" or any(abs(rpm) > 1.0 for rpm in self._measured)

    async def get_properties(self, *, timeout: float | None = None, **kwargs) -> Base.Properties:
        return Base.Properties(
            width_meters=self._geometry.track_width_m,
            turning_radius_meters=0.0,
            wheel_circumference_meters=self._geometry.wheel_circumference_m,
        )

    async def get_geometries(
        self, *, extra: dict[str, Any] | None = None, timeout: float | None = None
    ) -> list[Geometry]:
        return []

    async def do_command(
        self, command: Mapping[str, ValueTypes], *, timeout: float | None = None, **kwargs
    ) -> Mapping[str, ValueTypes]:
        if command.get("command") == "trace":
            # one row per sample: the time, then target rpm, measured rpm, duty, boost and tachometer
            # count for each wheel, in the order of ids
            return {"status": "success", "ids": self._left_ids + self._right_ids, "rows": list(self._trace)}
        if command.get("command") != "status":
            return {"status": "error", "message": f"unknown command: {command.get('command')}"}
        async with self._lock:
            # the loop only reads the controllers while it runs, so read them here for an idle base
            problem = self._read_wheels(time.monotonic())
            targets = self._controller.targets if self._controller is not None else []
            linear, angular = (
                self._controller.body_velocity(self._measured) if self._controller is not None else (0.0, 0.0)
            )
            ids = self._left_ids + self._right_ids
            return {
                "status": "success",
                "mode": self._mode,
                "wheels": [
                    {
                        "id": ids[i],
                        "target_rpm": targets[i] if i < len(targets) else 0.0,
                        "measured_rpm": self._measured[i],
                        # how old the speed is, or -1 when the controller has never sent one
                        "speed_age_s": self._speed_age[i] if self._speed_age[i] is not None else -1.0,
                        "duty": self._duties[i],
                        "boost": self._controller.loops[i].breakaway.boost if self._controller else 0.0,
                    }
                    for i in range(len(ids))
                ],
                "linear_mps": linear,
                "angular_deg_s": math.degrees(angular),
                "voltage": self._voltage,
                "current_in_a": self._current_in,
                "watt_hours_used": self._watt_hours,
                "max_fet_temp_c": self._fet_temp,
                "battery_percent": battery_percent(self._voltage, self._battery_empty, self._battery_full),
                "last_error": problem or self._last_error,
            }

    async def close(self):
        async with self._lock:
            self._mode = "idle"
            self._generation += 1
            task, self._task = self._task, None
        if task is not None:
            task.cancel()
        self._close_transports()
