"""The charge estimate, and the sensor against a fake base and fake motors."""

import asyncio
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src"))

from models.battery_estimate import BatteryEstimate, percent_from_cell_voltage


def test_percent_follows_the_curve():
    assert percent_from_cell_voltage(2.5) == 0.0
    assert percent_from_cell_voltage(4.3) == 100.0
    assert percent_from_cell_voltage(3.74) == pytest.approx(50.0)
    # halfway between two points of the curve
    assert percent_from_cell_voltage(3.77) == pytest.approx(55.0)


def test_percent_is_held_while_driving():
    estimate = BatteryEstimate(cells=10)
    assert estimate.update(0.0, 38.0, resting=True)["percent"] == pytest.approx(60.0)
    sagged = estimate.update(5.0, 36.0, resting=False)
    assert sagged["percent"] == pytest.approx(60.0)
    assert sagged["resting_voltage_v"] == 38.0


def test_first_sample_under_load_still_gives_a_percent():
    estimate = BatteryEstimate(cells=10)
    assert estimate.update(0.0, 37.4, resting=False)["percent"] == pytest.approx(50.0)


def _charge(estimate, start_v, rate_v_per_h, seconds, step=5.0, t0=0.0):
    """Feeds a resting pack whose voltage climbs at rate_v_per_h, and returns every estimate."""
    outs = []
    for i in range(int(seconds / step) + 1):
        t = t0 + i * step
        outs.append((t, estimate.update(t, start_v + rate_v_per_h * t / 3600.0, resting=True)))
    return outs


def test_a_dock_charge_shows_once_the_window_fills_and_the_hold_passes():
    # 0.7 V an hour is what the rover's 55 W dock gave its 10S pack
    outs = _charge(BatteryEstimate(cells=10), 36.6, 0.7, 30 * 60)
    first = next(t for t, out in outs if out["is_charging"])
    # 75% of the 15 minute window, then the 3 minute hold
    assert 0.75 * 900 + 180 <= first <= 0.75 * 900 + 180 + 5
    assert outs[-1][1]["is_charging"]
    assert outs[-1][1]["resting_voltage_rate_v_per_h"] == pytest.approx(0.7, abs=0.01)


def test_a_parked_pack_drifting_down_is_not_charging():
    outs = _charge(BatteryEstimate(cells=10), 36.3, -0.012, 60 * 60)
    assert not any(out["is_charging"] for _, out in outs)


def test_a_rise_too_slow_or_too_short_is_not_charging():
    assert not any(out["is_charging"] for _, out in _charge(BatteryEstimate(cells=10), 37.0, 0.2, 40 * 60))
    # a parked pack whose reading flickers between two steps of the controllers' resolution
    estimate = BatteryEstimate(cells=10)
    seed = 7
    outs = []
    for i in range(int(60 * 60 / 5.0)):
        seed = (seed * 1103515245 + 12345) % 2**31
        outs.append(estimate.update(i * 5.0, 37.0 + (0.05 if seed % 3 == 0 else 0.0), resting=True))
    assert not any(out["is_charging"] for out in outs)


def test_nothing_above_the_full_cell_voltage_counts_as_charging():
    outs = _charge(BatteryEstimate(cells=10), 41.05, 0.7, 30 * 60)
    assert not outs[-1][1]["is_charging"]
    assert outs[-1][1]["resting_voltage_v"] > 41.0


def test_charging_thresholds_can_be_set():
    estimate = BatteryEstimate(
        cells=10, charge_window_s=120.0, charge_min_rate_v_per_h=2.0, charge_hold_s=0.0, charge_max_cell_v=4.2
    )
    outs = _charge(estimate, 38.0, 3.0, 120)
    first = next(t for t, out in outs if out["is_charging"])
    assert first == pytest.approx(90.0, abs=5.0)
    assert not any(out["is_charging"] for _, out in _charge(
        BatteryEstimate(cells=10, charge_window_s=120.0, charge_min_rate_v_per_h=2.0, charge_hold_s=0.0),
        38.0, 1.5, 300))


def test_recovery_after_a_drive_is_not_charging():
    estimate = BatteryEstimate(cells=10)
    for i in range(13):
        estimate.update(i * 5.0, 37.0, resting=True)
    estimate.update(65.0, 35.5, resting=False)
    # the voltage comes back up once the load is gone, well above where it sat before the drive
    out = {}
    for i in range(6):
        out = estimate.update(70.0 + i * 5.0, 37.4, resting=True)
    assert not out["is_charging"]


def test_full_pack():
    assert BatteryEstimate(cells=10).update(0.0, 41.6, resting=True)["is_full"]
    assert not BatteryEstimate(cells=10).update(0.0, 41.0, resting=True)["is_full"]


viam = pytest.importorskip("viam")

from google.protobuf.struct_pb2 import Struct
from viam.components.base import Base
from viam.components.motor import Motor
from viam.proto.app.robot import ComponentConfig

from models.battery import Battery


class FakeBase:
    def __init__(self):
        self.status = {
            "status": "success",
            "mode": "idle",
            "voltage": 38.0,
            "current_in_a": 0.0,
            "watt_hours_used": 1.5,
            "max_fet_temp_c": 31.0,
            "wheels": [{}, {}, {}, {}],
            "last_error": "",
        }

    async def do_command(self, command, **kwargs):
        assert command == {"command": "status"}
        return self.status


class FakeMotor:
    def __init__(self, voltage, current, ok=True):
        self.values = {
            "status": "success" if ok else "error",
            "input_voltage": voltage,
            "current_in": current,
            "watt_hours": 1.0,
            "watt_hours_charged": 0.25,
            "fet_temp": 30.0,
        }

    async def do_command(self, command, **kwargs):
        return self.values


def _config(**fields):
    attributes = Struct()
    attributes.update(fields)
    return ComponentConfig(name="battery", attributes=attributes)


def _run(coro):
    return asyncio.get_event_loop_policy().get_event_loop().run_until_complete(coro)


def test_config_is_checked():
    assert Battery.validate_config(_config(base="cartbase")) == (["cartbase"], [])
    assert Battery.validate_config(_config(motors=["a", "b"])) == (["a", "b"], [])
    for broken in (
        {},
        {"base": "cartbase", "motors": ["a"]},
        {"motors": "a"},
        {"base": "cartbase", "cells_in_series": 0},
        {"base": "cartbase", "sample_interval_s": 0},
        {"base": "cartbase", "charge_window_s": 20},
        {"base": "cartbase", "sample_interval_s": 60, "charge_window_s": 300},
        {"base": "cartbase", "charge_min_rate_v_per_h": 0},
        {"base": "cartbase", "charge_hold_s": -1},
        {"base": "cartbase", "charge_max_cell_v": 42},
    ):
        with pytest.raises(ValueError):
            Battery.validate_config(_config(**broken))


def test_reads_through_a_base():
    base = FakeBase()
    battery = Battery.new(_config(base="cartbase"), {Base.get_resource_name("cartbase"): base})
    readings = _run(battery.get_readings())
    assert readings["voltage_v"] == 38.0
    assert readings["percent"] == pytest.approx(60.0)
    assert readings["vescs_reporting"] == 4
    assert readings["drive_watt_hours_used"] == 1.5

    # a driving base is under load even when the controllers report no input current
    base.status = {**base.status, "mode": "velocity", "voltage": 36.0}
    readings = _run(battery.get_readings())
    assert readings["voltage_v"] == 36.0
    assert readings["percent"] == pytest.approx(60.0)
    assert _run(battery.get_voltage()) == (36.0, False)
    assert _run(battery.get_battery_percent()) == (pytest.approx(60.0), False)


def test_base_without_a_voltage_is_an_error():
    base = FakeBase()
    base.status = {**base.status, "voltage": 0.0, "last_error": "no status from VESC 3 for 0.50 s"}
    battery = Battery.new(_config(base="cartbase"), {Base.get_resource_name("cartbase"): base})
    with pytest.raises(RuntimeError, match="VESC 3"):
        _run(battery.get_readings())


def test_reads_through_motors():
    motors = {"a": FakeMotor(38.0, 2.0), "b": FakeMotor(38.2, 3.0), "c": FakeMotor(0.0, 0.0, ok=False)}
    battery = Battery.new(
        _config(motors=list(motors)), {Motor.get_resource_name(n): m for n, m in motors.items()}
    )
    readings = _run(battery.get_readings())
    assert readings["voltage_v"] == 38.1
    assert readings["drive_current_a"] == 5.0
    assert readings["drive_power_w"] == pytest.approx(190.5)
    assert readings["drive_watt_hours_used"] == 1.5
    assert readings["vescs_reporting"] == 2
    assert _run(battery.get_current()) == (5.0, False)
