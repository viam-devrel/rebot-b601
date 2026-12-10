import logging
import math

import pytest

from src.rebot_b601.arm import B601Arm
from src.rebot_b601.bus import SharedBus
from src.rebot_b601.damiao import MotorFault
from src.rebot_b601.gripper import B601Gripper
from tests.conftest import make_config


async def test_open_and_grab_without_object(gripper):
    g, motor = gripper
    await g.open()
    assert math.isclose(math.degrees(motor.pos), -270.0, abs_tol=2.0)
    held = await g.grab()
    assert held is False
    assert math.isclose(math.degrees(motor.pos), 0.0, abs_tol=2.0)
    status = await g.is_holding_something()
    assert status.is_holding_something is False


async def test_grab_detects_object_by_stall(gripper):
    g, motor = gripper
    await g.open()
    motor.stall_at = math.radians(-120.0)  # jaws meet an object here
    held = await g.grab()
    assert held is True
    status = await g.is_holding_something()
    assert status.is_holding_something and math.isclose(status.meta["stall_position_deg"], -120.0, abs_tol=2.0)


async def test_set_percent_open_detects_holding_and_clears_it(gripper):
    g, motor = gripper
    await g.open()
    motor.stall_at = math.radians(-120.0)  # jaws meet an object here
    await g.set_percent_open(0.0)
    assert (await g.is_holding_something()).is_holding_something is True
    motor.stall_at = None
    await g.set_percent_open(1.0)
    assert (await g.is_holding_something()).is_holding_something is False


async def test_set_pct_follows_a_teleop_leader_without_waiting(gripper, monkeypatch):
    """viam:teleop's command mode sends {"set_pct": <0..100 opening>} whenever the leader's grip
    moves 3 %. DM takes position, speed and force in one frame, so the jaw is commanded and the
    call returns at once: waiting for it to settle (0.2 s minimum) would leave it trailing the hand."""
    g, motor = gripper
    monkeypatch.setattr(g, "_move_until_settled", lambda *a, **k: pytest.fail("set_pct waited on DM"))
    out = await g.do_command({"set_pct": 50})
    half = (g.open_deg + g.closed_deg) / 2
    assert out["set_pct"]["target_deg"] == pytest.approx(half)
    assert math.degrees(motor.commands[-1][1]) == pytest.approx(half)
    assert (await g.do_command({"set_pct": 150}))["set_pct"]["target_deg"] == pytest.approx(g.open_deg)
    assert (await g.do_command({"set_pct": -5}))["set_pct"]["target_deg"] == pytest.approx(g.closed_deg)


async def test_gripper_has_no_kinematic_inputs(gripper):
    """0 DoF: motion never plans or drives the jaw; open/grab do."""
    g, motor = gripper
    before = motor.pos
    assert await g.get_current_inputs() == []
    await g.go_to_inputs([])
    assert motor.pos == before
    with pytest.raises(ValueError):
        await g.go_to_inputs([0.025])
    kin = await g.get_kinematics()
    assert b"prismatic" not in kin[1] and len(kin) == 2
    geos = await g.get_geometries()
    assert len(geos) == 3


async def test_do_commands(gripper):
    g, motor = gripper
    res = await g.do_command({"set": {"fraction": 0.5}})
    assert math.isclose(res["set"]["open_fraction"], 0.5, abs_tol=0.02)
    res = await g.do_command({"get": True})
    assert math.isclose(res["get"]["pos_deg"], -135.0, abs_tol=2.0)
    res = await g.do_command({"set_speed": 500, "set_force": 0.2})
    assert res["set_speed"] == 500.0 and res["set_force"] == 0.2
    res = await g.do_command({"grab_with_force": {"position": 0, "speed": 800, "force": 0.5}})
    assert res["grab_with_force"]["holding"] is False
    last = [c for c in motor.commands if c[0] == "force_pos"][-1]
    assert math.isclose(last[2], math.radians(800)) and last[3] == 0.5
    with pytest.raises(ValueError):
        await g.do_command({"set_force": 2.0})
    res = await g.do_command({"status": True})
    assert res["status"]["status"] == "enabled" and "open_fraction" in res["status"]


async def test_percent_open_uses_the_api_scale(gripper):
    """0.0 is closed (where grab goes), 1.0 is open (where open goes), like {"set": {"fraction": f}}."""
    g, motor = gripper
    assert (await g.get_properties()).percent_open_supported is True
    await g.set_percent_open(0.5)
    assert math.isclose(math.degrees(motor.pos), -135.0, abs_tol=2.0)
    assert math.isclose(await g.get_percent_open(), 0.5, abs_tol=0.02)
    await g.set_percent_open(1.0)
    assert math.isclose(math.degrees(motor.pos), g.open_deg, abs_tol=2.0)
    await g.set_percent_open(0.0)
    assert math.isclose(math.degrees(motor.pos), g.closed_deg, abs_tol=2.0)
    assert math.isclose(await g.get_percent_open(), 0.0, abs_tol=0.02)


@pytest.mark.parametrize("bad", [-0.1, 1.5])
async def test_set_percent_open_rejects_out_of_range(gripper, bad):
    g, motor = gripper
    with pytest.raises(ValueError):
        await g.set_percent_open(bad)
    assert motor.commands == []


async def test_position_do_commands_warn_once_and_still_work(gripper, caplog):
    g, motor = gripper
    with caplog.at_level(logging.WARNING, logger="src.rebot_b601.gripper"):
        for _ in range(2):
            res = await g.do_command({"set": {"fraction": 0.5}, "get": True})
            assert math.isclose(res["get"]["open_fraction"], 0.5, abs_tol=0.02)
    warnings = [r.getMessage() for r in caplog.records if "deprecated" in r.getMessage()]
    assert len(warnings) == 2
    assert any("SetPercentOpen" in w for w in warnings) and any("GetPercentOpen" in w for w in warnings)


async def test_fault_blocks_grab(gripper):
    g, motor = gripper
    motor.status_code = 0xE
    with pytest.raises(MotorFault, match="overload"):
        await g.grab()
    await g.do_command({"clear_errors": True})
    assert motor.status_code == 0x1


async def test_gripper_shares_bus_with_arm_and_inherits_port(factory):
    arm = B601Arm.new(make_config("arm", port="/dev/fake7"), {})
    deps = {arm.get_resource_name("arm"): arm}
    g = B601Gripper.new(make_config("gripper", arm="arm"), deps)
    assert g.bus is arm.bus and g.bus.port == "/dev/fake7"
    assert len(factory.controllers) == 1
    reqs, _ = B601Gripper.validate_config(make_config("gripper", arm="arm"))
    assert reqs == ["arm"]
    await g.close()
    assert not factory.latest.closed  # arm still holds the bus
    await arm.close()
    assert factory.latest.closed
    assert SharedBus._instances == {}
