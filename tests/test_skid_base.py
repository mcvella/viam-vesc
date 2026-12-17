"""The base's control loop against fake controllers, to check the plumbing around the controller."""

import asyncio
import math
import os
import sys
import time

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src"))

pytest.importorskip("viam")
pytest.importorskip("can")

from google.protobuf.struct_pb2 import Struct
from viam.components.base import Vector3
from viam.proto.app.robot import ComponentConfig

from models import skid_base
from models.transport import VescStatus

POLE_PAIRS = 15.0
TICKS = 90.0


class FakeVesc:
    """Stands in for one controller on the bus: a wheel that follows duty, reported as a VESC would."""

    wheels = {}

    def __init__(self, interface, vesc_id, debug=False, logger=None):
        self.vesc_id = vesc_id
        self.duty = 0.0
        self.rpm = 0.0
        self.revs = 0.0
        self.silent = False
        self.updated = time.time()
        FakeVesc.wheels[vesc_id] = self

    def open(self):
        pass

    def close(self):
        pass

    def set_duty(self, duty):
        self.duty = duty
        return True

    def get_status(self):
        now = time.time()
        dt = now - self.updated
        self.updated = now
        # free-running speed is 877 rpm at full duty, reached with a short lag
        self.rpm += (self.duty * 877.0 - self.rpm) * min(1.0, dt / 0.05)
        self.revs += self.rpm / 60.0 * dt
        stamp = 0.0 if self.silent else now
        return VescStatus(
            rpm=self.rpm * POLE_PAIRS,
            tachometer=float(math.floor(self.revs * TICKS)),
            input_voltage=38.0,
            last_update=stamp,
            status1_last_update=stamp,
            status5_last_update=stamp,
        )


@pytest.fixture
def base(monkeypatch):
    monkeypatch.setattr(skid_base, "CanTransport", FakeVesc)
    FakeVesc.wheels = {}
    made = []

    def make(**extra):
        attributes = Struct()
        attributes.update(
            {
                "interface": "can0",
                "left_ids": [1, 3],
                "right_ids": [2, 4],
                "wheel_circumference_mm": 798,
                "width_mm": 387,
                **extra,
            }
        )
        # built the way the module builds it, so a base that is made but never configured fails here
        b = skid_base.SkidSteerBase.new(ComponentConfig(name="base", attributes=attributes), {})
        made.append(b)
        return b

    yield make
    for b in made:
        asyncio.get_event_loop_policy().get_event_loop().run_until_complete(b.close())


def _run(coro):
    return asyncio.get_event_loop_policy().get_event_loop().run_until_complete(coro)


def test_config_is_checked():
    def config(**fields):
        attributes = Struct()
        attributes.update(fields)
        return ComponentConfig(name="base", attributes=attributes)

    good = dict(interface="can0", left_ids=[1], right_ids=[2], wheel_circumference_mm=798, width_mm=387)
    assert skid_base.SkidSteerBase.validate_config(config(**good)) == ([], [])
    for broken in (
        {**good, "interface": ""},
        {**good, "left_ids": []},
        {**good, "right_ids": [1]},
        {**good, "width_mm": 0},
    ):
        with pytest.raises(ValueError):
            skid_base.SkidSteerBase.validate_config(config(**broken))


def test_a_spin_turns_the_two_sides_opposite_ways_and_stop_ends_it(base):
    b = base()

    async def go():
        await b.set_velocity(Vector3(x=0, y=0, z=0), Vector3(x=0, y=0, z=45))
        # the speed is counted over half a second, so the loop takes a moment longer to settle
        await asyncio.sleep(2.0)
        status = await b.do_command({"command": "status"})
        moving = await b.is_moving()
        await b.stop()
        await asyncio.sleep(1.0)
        return status, moving

    status, moving = _run(go())
    assert moving and status["mode"] == "velocity"
    rpms = {w["id"]: w["measured_rpm"] for w in status["wheels"]}
    assert rpms[1] < 0 and rpms[3] < 0 and rpms[2] > 0 and rpms[4] > 0
    for w in status["wheels"]:
        assert abs(abs(w["measured_rpm"]) - abs(w["target_rpm"])) < 0.3 * abs(w["target_rpm"])
    assert abs(status["angular_deg_s"] - 45) < 0.3 * 45
    assert math.isclose(status["voltage"], 38.0) and math.isclose(status["battery_percent"], 50.0)
    # after the stop every controller has been sent zero and the loop has ended
    assert all(w.duty == 0.0 for w in FakeVesc.wheels.values())
    assert b._task is None


def test_forward_is_linear_y_and_both_sides_agree(base):
    b = base()

    async def go():
        await b.set_velocity(Vector3(x=0, y=200, z=0), Vector3(x=0, y=0, z=0))
        await asyncio.sleep(1.0)
        return await b.do_command({"command": "status"})

    status = _run(go())
    assert abs(status["linear_mps"] - 0.2) < 0.05
    assert abs(status["angular_deg_s"]) < 3.0


def test_a_silent_controller_stops_the_base(base):
    b = base(status_timeout_s=0.2)

    async def go():
        await b.set_velocity(Vector3(x=0, y=200, z=0), Vector3(x=0, y=0, z=0))
        await asyncio.sleep(0.3)
        FakeVesc.wheels[3].silent = True
        await asyncio.sleep(0.5)
        return await b.do_command({"command": "status"})

    status = _run(go())
    assert status["mode"] == "idle"
    assert "VESC 3" in status["last_error"]
    assert all(w.duty == 0.0 for w in FakeVesc.wheels.values())


def test_a_command_timeout_stops_the_base_only_when_it_is_set(base):
    held = base()
    timed = base(left_ids=[5, 7], right_ids=[6, 8], command_timeout_s=0.3)

    async def go():
        for b in (held, timed):
            await b.set_velocity(Vector3(x=0, y=200, z=0), Vector3(x=0, y=0, z=0))
        await asyncio.sleep(0.8)
        return (await held.do_command({"command": "status"}), await timed.do_command({"command": "status"}))

    held_status, timed_status = _run(go())
    assert held_status["mode"] == "velocity"
    assert timed_status["mode"] == "idle" and "no command" in timed_status["last_error"]


def test_move_straight_and_spin_end_by_themselves(base):
    b = base()

    async def go():
        before = sum(b._travel()) / 2
        await asyncio.wait_for(b.move_straight(300, 300), timeout=5.0)
        moved = sum(b._travel()) / 2 - before
        left0, right0 = b._travel()
        await asyncio.wait_for(b.spin(-90, 60), timeout=8.0)
        left1, right1 = b._travel()
        return moved, ((right1 - right0) - (left1 - left0)) / 0.387

    moved, turned = _run(go())
    assert 0.3 <= moved < 0.4
    assert -math.radians(110) < turned <= -math.radians(90)
    assert b._mode == "idle"


def test_a_new_command_takes_over_from_a_move_in_progress(base):
    b = base()

    async def go():
        move = asyncio.ensure_future(b.move_straight(5000, 200))
        await asyncio.sleep(0.3)
        await b.set_power(Vector3(x=0, y=0.5, z=0), Vector3(x=0, y=0, z=0))
        await asyncio.wait_for(move, timeout=1.0)
        status = await b.do_command({"command": "status"})
        await b.stop()
        return status

    status = _run(go())
    # the move gave way without stopping the base that the new command is driving
    assert status["mode"] == "power"
    assert all(math.isclose(w["duty"], 0.25) for w in status["wheels"])


def test_trace_keeps_what_the_loop_did(base):
    b = base()

    async def drive():
        await b.set_velocity(Vector3(x=0, y=200, z=0), Vector3(x=0, y=0, z=0))
        await asyncio.sleep(0.5)
        await b.stop()
        return await b.do_command({"command": "trace"})

    trace = _run(drive())
    assert trace["ids"] == [1, 3, 2, 4]
    assert len(trace["rows"]) >= 5
    # the time, then five numbers for each of the four wheels
    assert all(len(row) == 21 for row in trace["rows"])
    assert trace["rows"][-1][1] == pytest.approx(200.0 / 798.0 * 60.0)


def test_can_status_copy_carries_every_field():
    from types import SimpleNamespace

    from models.can_transport import CAN_PACKET_STATUS, CanTransport

    transport = CanTransport(interface="can0", vesc_id=3, debug=False, logger=None)
    frame = (1350).to_bytes(4, "big", signed=True) + (12).to_bytes(2, "big", signed=True) + (50).to_bytes(2, "big")
    transport._handle_status_message(SimpleNamespace(arbitration_id=(CAN_PACKET_STATUS << 8) | 3, data=frame))
    status = transport.get_status()
    assert status.rpm == 1350.0
    # the base reads a wheel's speed as zero when this stamp is missing, so it must survive the copy
    assert status.status1_last_update > 0.0
