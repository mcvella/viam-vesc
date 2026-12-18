"""Battery sensor for a pack that feeds a set of VESCs."""

from __future__ import annotations

import asyncio
import statistics
import time
from typing import Any, ClassVar, Mapping, Optional, Sequence

from typing_extensions import Self
from viam.components.base import Base
from viam.components.motor import Motor
from viam.components.power_sensor import PowerSensor
from viam.proto.app.robot import ComponentConfig
from viam.proto.common import ResourceName
from viam.resource.base import ResourceBase
from viam.resource.easy_resource import EasyResource
from viam.resource.types import Model, ModelFamily
from viam.utils import SensorReading, ValueTypes, struct_to_dict

from .battery_estimate import (
    CHARGE_HOLD_S,
    CHARGE_MAX_CELL_V,
    CHARGE_MIN_RATE_V_PER_H,
    CHARGE_WINDOW_S,
    BatteryEstimate,
)


class Battery(PowerSensor, EasyResource):
    """Reports the pack's voltage, charge and the power the motors draw.

    The VESCs are read through a component that already owns them, either a skid-steer base or a
    list of motors, since only one resource should talk to a controller. The current is what the
    motors draw. Anything else on the pack, and the charger, is not seen.
    """

    MODEL: ClassVar[Model] = Model(ModelFamily("mcvella", "vesc"), "battery")

    def __init__(self, name: str):
        super().__init__(name)
        self._base: Optional[Base] = None
        self._motors: dict[str, Motor] = {}
        self._estimate = BatteryEstimate()
        self._idle_current = 1.0
        self._interval = 5.0
        self._task: Optional[asyncio.Task] = None
        self._last: dict[str, Any] = {}

    @classmethod
    def new(cls, config: ComponentConfig, dependencies: Mapping[ResourceName, ResourceBase]) -> Self:
        # EasyResource only makes the object, so the config has to be applied here
        self = cls(config.name)
        self.reconfigure(config, dependencies)
        return self

    @classmethod
    def validate_config(cls, config: ComponentConfig) -> tuple[Sequence[str], Sequence[str]]:
        attributes = struct_to_dict(config.attributes)
        base = attributes.get("base")
        motors = attributes.get("motors")
        if bool(base) == bool(motors):
            raise ValueError("set exactly one of 'base' (a skid-steer base) or 'motors' (a list of VESC motors)")
        if motors is not None and not isinstance(motors, list):
            raise ValueError("'motors' must be a list of motor names")
        if int(attributes.get("cells_in_series", 10)) < 1:
            raise ValueError("'cells_in_series' must be at least 1")
        interval = float(attributes.get("sample_interval_s", 5.0))
        if interval <= 0:
            raise ValueError("'sample_interval_s' must be greater than 0")
        window = float(attributes.get("charge_window_s", CHARGE_WINDOW_S))
        if window < 6 * interval:
            raise ValueError("'charge_window_s' must hold at least 6 samples: 6 x 'sample_interval_s' or more")
        if float(attributes.get("charge_min_rate_v_per_h", CHARGE_MIN_RATE_V_PER_H)) <= 0:
            raise ValueError("'charge_min_rate_v_per_h' must be greater than 0")
        if float(attributes.get("charge_hold_s", CHARGE_HOLD_S)) < 0:
            raise ValueError("'charge_hold_s' must be 0 or more")
        if not 3.0 <= float(attributes.get("charge_max_cell_v", CHARGE_MAX_CELL_V)) <= 4.5:
            raise ValueError("'charge_max_cell_v' must be a lithium-ion cell voltage, between 3.0 and 4.5")
        return ([str(base)] if base else [str(m) for m in motors]), []

    def reconfigure(self, config: ComponentConfig, dependencies: Mapping[ResourceName, ResourceBase]):
        attributes = struct_to_dict(config.attributes)
        self._base = None
        self._motors = {}
        if attributes.get("base"):
            self._base = dependencies[Base.get_resource_name(str(attributes["base"]))]  # type: ignore[assignment]
        else:
            for name in attributes.get("motors", []):
                self._motors[str(name)] = dependencies[Motor.get_resource_name(str(name))]  # type: ignore[assignment]
        self._estimate = BatteryEstimate(
            cells=int(attributes.get("cells_in_series", 10)),
            charge_window_s=float(attributes.get("charge_window_s", CHARGE_WINDOW_S)),
            charge_min_rate_v_per_h=float(attributes.get("charge_min_rate_v_per_h", CHARGE_MIN_RATE_V_PER_H)),
            charge_hold_s=float(attributes.get("charge_hold_s", CHARGE_HOLD_S)),
            charge_max_cell_v=float(attributes.get("charge_max_cell_v", CHARGE_MAX_CELL_V)),
        )
        self._idle_current = float(attributes.get("idle_current_a", 1.0))
        self._interval = float(attributes.get("sample_interval_s", 5.0))
        self._last = {}
        if self._task is not None:
            self._task.cancel()
        try:
            self._task = asyncio.get_running_loop().create_task(self._sample_loop())
        except RuntimeError:
            # no loop yet, so charging is only tracked across the calls a client makes
            self._task = None

    async def _sample_loop(self) -> None:
        # charging shows as a slow rise in voltage, which needs samples whether or not anyone asks
        while True:
            try:
                await self._snapshot()
            except asyncio.CancelledError:
                raise
            except Exception as e:
                self.logger.debug(f"battery sample failed: {e}")
            await asyncio.sleep(self._interval)

    async def _read_base(self) -> dict[str, Any]:
        status = dict(await self._base.do_command({"command": "status"}))
        if status.get("status") != "success" or float(status.get("voltage", 0.0)) <= 1.0:
            raise RuntimeError(f"base reported no battery voltage: {status.get('last_error') or status.get('message')}")
        return {
            "voltage": float(status["voltage"]),
            "current": float(status.get("current_in_a", 0.0)),
            "driving": status.get("mode") != "idle",
            "watt_hours": float(status.get("watt_hours_used", 0.0)),
            "temp": float(status.get("max_fet_temp_c", 0.0)),
            "reporting": len(status.get("wheels", [])),
        }

    async def _read_motors(self) -> dict[str, Any]:
        async def one(name: str, motor: Motor) -> Optional[dict[str, Any]]:
            try:
                values = dict(await motor.do_command({"command": "get_vesc_values"}))
            except Exception as e:
                self.logger.debug(f"{name}: get_vesc_values failed: {e}")
                return None
            return values if values.get("status") == "success" else None

        values = [v for v in await asyncio.gather(*(one(n, m) for n, m in self._motors.items())) if v is not None]
        volts = [float(v.get("input_voltage", 0.0)) for v in values]
        volts = [v for v in volts if v > 1.0]
        if not volts:
            raise RuntimeError("no VESC reported a battery voltage yet")
        return {
            # the controllers sit on one pack, so the median drops a single bad reading
            "voltage": statistics.median(volts),
            "current": sum(float(v.get("current_in", 0.0)) for v in values),
            "driving": False,
            "watt_hours": sum(
                float(v.get("watt_hours", 0.0)) - float(v.get("watt_hours_charged", 0.0)) for v in values
            ),
            "temp": max(float(v.get("fet_temp", 0.0)) for v in values),
            "reporting": len(values),
        }

    async def _snapshot(self) -> dict[str, Any]:
        read = await (self._read_base() if self._base is not None else self._read_motors())
        resting = not read["driving"] and abs(read["current"]) < self._idle_current
        snapshot = {
            "voltage_v": round(read["voltage"], 2),
            **self._estimate.update(time.time(), read["voltage"], resting),
            "drive_current_a": round(read["current"], 2),
            "drive_power_w": round(read["voltage"] * read["current"], 1),
            "drive_watt_hours_used": round(read["watt_hours"], 3),
            "max_controller_temp_c": read["temp"],
            "vescs_reporting": read["reporting"],
        }
        self._last = snapshot
        return snapshot

    async def get_voltage(
        self, *, extra: Optional[dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs
    ) -> tuple[float, bool]:
        return float((await self._snapshot())["voltage_v"]), False

    async def get_current(
        self, *, extra: Optional[dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs
    ) -> tuple[float, bool]:
        return float((await self._snapshot())["drive_current_a"]), False

    async def get_power(
        self, *, extra: Optional[dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs
    ) -> float:
        return float((await self._snapshot())["drive_power_w"])

    async def get_battery_percent(
        self, *, extra: Optional[dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs
    ) -> tuple[float, bool]:
        snapshot = await self._snapshot()
        return float(snapshot["percent"]), bool(snapshot["is_charging"])

    async def get_properties(
        self, *, extra: Optional[dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs
    ) -> PowerSensor.Properties:
        return PowerSensor.Properties(is_battery_percent_supported=True, is_charging_supported=True)

    async def get_readings(
        self, *, extra: Optional[dict[str, Any]] = None, timeout: Optional[float] = None, **kwargs
    ) -> Mapping[str, SensorReading]:
        return await self._snapshot()

    async def do_command(
        self, command: Mapping[str, ValueTypes], *, timeout: Optional[float] = None, **kwargs
    ) -> Mapping[str, ValueTypes]:
        if command.get("command") == "get_battery":
            return await self._snapshot()
        return {"status": "error", "message": f"unknown command: {command.get('command')}"}

    async def close(self):
        if self._task is not None:
            self._task.cancel()
            self._task = None
