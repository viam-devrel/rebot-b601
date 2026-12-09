"""B601-RS (RobStride over CAN) behaviour. DM behaviour is covered by the other test files."""

import math

import pytest
from viam.proto.component.arm import JointPositions

from src.rebot_b601 import bus as bus_mod
from src.rebot_b601 import spatial
from src.rebot_b601.arm import ARM_CAN_IDS, B601Arm
from src.rebot_b601.bus import BusError, SharedBus, canonical_device
from src.rebot_b601.damiao import JointHealth, MotorFault
from src.rebot_b601.gripper import B601Gripper
from tests.conftest import FAST, make_config

RS = dict(FAST, variant="rs", port="can0")


def test_robstride_bus_registers_rs_models_on_host_id_fd(factory):
    bus = SharedBus.acquire("can0", vendor="robstride")
    for cid in range(1, 8):
        m = bus.motor(cid)
        assert m.vendor == "robstride"
        assert m.feedback_id == 0xFD
        assert m.model == ("rs-06" if cid <= 3 else "rs-00")
    bus.release()


def test_damiao_bus_is_unchanged(factory):
    bus = SharedBus.acquire("/dev/fake0")
    m = bus.motor(1)
    assert m.vendor == "damiao" and m.feedback_id == 0x11 and m.model == "4340P"
    bus.release()


def test_can_channel_opens_plain_controller_and_serial_opens_dm_bridge(monkeypatch):
    calls = []

    class StubController:
        def __init__(self, channel):
            calls.append(("can", channel))

        @classmethod
        def from_dm_serial(cls, serial_port, baud):
            calls.append(("serial", serial_port, baud))
            return cls.__new__(cls)

    monkeypatch.setattr(bus_mod, "Controller", StubController)
    bus_mod._open_controller("can0", 921600)
    bus_mod._open_controller("PCAN_USBBUS1", 921600)
    bus_mod._open_controller("/dev/ttyACM0", 921600)
    assert calls == [("can", "can0"), ("can", "PCAN_USBBUS1"), ("serial", "/dev/ttyACM0", 921600)]


def test_can_channel_is_its_own_cache_key():
    assert canonical_device("can0") == "can0"
    assert canonical_device("PCAN_USBBUS1") == "PCAN_USBBUS1"


def test_vendor_mismatch_on_shared_channel_is_an_error(factory):
    bus = SharedBus.acquire("can0", vendor="robstride")
    with pytest.raises(BusError, match="robstride"):
        SharedBus.acquire("can0", vendor="damiao")
    assert not bus.matches("can0", bus.baud, "damiao")
    assert bus.matches("can0", bus.baud, "robstride")
    bus.release()


def test_unknown_vendor_is_rejected(factory):
    # "can1" is not cached, so the constructor's guard fires, not the mismatch branch.
    with pytest.raises(BusError, match="unknown motor vendor"):
        SharedBus.acquire("can1", vendor="robstide")


def test_can_channel_acquires_share_one_controller(factory):
    a = SharedBus.acquire("can0", vendor="robstride")
    b = SharedBus.acquire("can0", vendor="robstride")
    assert a is b
    assert len(factory.controllers) == 1
    a.release()
    b.release()


def test_poll_feedback_falls_back_to_mechpos_when_nothing_streams(factory):
    bus = SharedBus.acquire("can0", vendor="robstride")
    for cid in range(1, 8):
        m = bus.motor(cid)
        m.stream_state = False
        m.pos = math.radians(10.0 * cid)
    states = bus.poll_feedback([1, 2, 3], retries=2, settle_s=0.0)
    assert [round(math.degrees(states[c].pos), 3) for c in (1, 2, 3)] == [10.0, 20.0, 30.0]
    assert states[1].status_code == 0 and states[1].vel == 0.0 and states[1].torq == 0.0
    assert isinstance(states[1], bus_mod.PositionOnlyState) and states[1].position_only
    assert JointHealth.from_state(1, states[1], "robstride").position_only
    bus.release()


def test_poll_feedback_leaves_none_when_param_read_fails_too(factory):
    bus = SharedBus.acquire("can0", vendor="robstride")
    m = bus.motor(1)
    m.stream_state = False

    def boom(param_id, timeout_ms=1000):
        raise bus_mod._CallError("param read timed out")

    m.robstride_get_param_f32 = boom
    assert bus.poll_feedback([1], retries=2, settle_s=0.0)[1] is None
    bus.release()


def test_damiao_bus_never_reads_robstride_params(factory):
    bus = SharedBus.acquire("/dev/fake0")
    m = bus.motor(1)
    m.stream_state = False
    assert bus.poll_feedback([1], retries=2, settle_s=0.0)[1] is None
    bus.release()


def test_in_loop_sample_never_pays_for_param_reads(factory):
    bus = SharedBus.acquire("can0", vendor="robstride")
    m = bus.motor(1)
    m.stream_state = False
    assert bus.poll_feedback([1], retries=1, settle_s=0.0)[1] is None
    assert m.param_reads == 0
    bus.release()


def test_streaming_robstride_state_is_used_without_param_reads(factory):
    bus = SharedBus.acquire("can0", vendor="robstride")
    m = bus.motor(1)
    m.robstride_set_active_report(True)
    m.pos = 0.5
    s = bus.poll_feedback([1], retries=2, settle_s=0.0)[1]
    assert s is not None and not getattr(s, "position_only", False) and s.pos == 0.5
    assert m.param_reads == 0
    bus.release()


def test_rs_variant_builds_a_robstride_arm_with_active_report(factory):
    arm = B601Arm.new(make_config("arm", **RS), {})
    ctrl = factory.latest
    assert ctrl.port == "can0" and arm.bus.vendor == "robstride"
    for cid in ARM_CAN_IDS:
        m = ctrl.motors[cid]
        assert m.vendor == "robstride" and m.enabled and m.active_report
        assert m.can_timeout_ms is None
    # streaming works, so the health report is real and no parameter reads were needed
    report = arm._health_report()
    assert all(report[j]["position_only"] is False for j in ("joint1", "joint6"))
    assert all(ctrl.motors[c].param_reads == 0 for c in ARM_CAN_IDS)
    assert arm.mit_kp == [50.0, 150.0, 150.0, 50.0, 50.0, 50.0]
    assert arm.mit_kd == [3.0, 10.0, 10.0, 5.0, 4.0, 4.0]
    assert arm.joint_limits == [
        (-160.0, 160.0),
        (-5.0, 179.0),
        (-5.0, 179.0),
        (-89.0, 89.0),
        (-89.0, 89.0),
        (-179.0, 179.0),
    ]
    assert arm.moving_vel_rad_s == math.inf  # RS status-frame velocity is not trusted


def test_dm_defaults_are_unchanged(factory):
    arm = B601Arm.new(make_config("arm", port="/dev/fake0"), {})
    assert arm.variant == "dm" and arm.bus.vendor == "damiao"
    assert arm.mit_kp == [45.0, 45.0, 45.0, 8.0, 9.0, 8.0]
    assert arm.joint_limits[1] == (-179.0, 1.0)
    assert arm.moving_vel_rad_s == 0.05
    assert not factory.latest.motors[1].active_report


def test_validate_config_rs_rules():
    with pytest.raises(ValueError, match="variant"):
        B601Arm.validate_config(make_config("a", variant="xx"))
    with pytest.raises(ValueError, match="port"):
        B601Arm.validate_config(make_config("a", variant="rs"))
    with pytest.raises(ValueError, match="can_timeout_ms"):
        B601Arm.validate_config(make_config("a", variant="rs", port="can0", can_timeout_ms=500))
    assert B601Arm.validate_config(make_config("a", variant="rs", port="can0")) == ([], [])


async def test_rs_positions_come_from_mechpos_when_nothing_streams(factory):
    arm = B601Arm.new(make_config("arm", **RS), {})
    for cid, m in factory.latest.motors.items():
        m.stream_state = False
        m.pos = math.radians(10.0 * cid)
    got = (await arm.get_joint_positions()).values
    assert [round(v, 3) for v in got] == [10.0, 20.0, 30.0, 40.0, 50.0, 60.0]
    assert arm._health_report()["joint1"]["position_only"] is True


async def test_position_only_states_do_not_drive_safety_checks(factory):
    """Without status frames the arm may still move, but the monitor must treat torque,
    temperature and fault as unknown rather than as zero."""
    arm = B601Arm.new(make_config("arm", **dict(RS, torque_limit_nm=1.0, temperature_limit_c=50.0)), {})
    ctrl = factory.latest
    for m in ctrl.motors.values():
        m.stream_state = False
        m.vel_cap = 100.0
    trip_counts = [2] * 6
    arm._monitor_tick(trip_counts)  # retries=1: no states at all, nothing touched
    assert trip_counts == [2] * 6
    arm._check_ready(arm._read_states())  # position-only states: no MotorFault, no OverTemperatureError
    await arm.move_to_joint_positions(JointPositions(values=[5, 5, 5, 0, 0, 0]))
    assert arm._health_report()["joint2"]["position_only"] is True


async def test_rs_fault_bits_block_a_move_with_a_readable_name(factory):
    arm = B601Arm.new(make_config("arm", **RS), {})
    factory.latest.motors[2].status_code = 0x1  # undervoltage
    with pytest.raises(MotorFault, match="joint2 .* undervoltage"):
        await arm.move_to_joint_positions(JointPositions(values=[0, 0, 0, 0, 0, 0]))
    report = arm._health_report()
    assert report["joint2"]["status"] == "undervoltage" and report["joint2"]["fault"]


async def test_rs_move_and_read_round_trip(factory):
    arm = B601Arm.new(make_config("arm", **RS), {})
    for m in factory.latest.motors.values():
        m.vel_cap = 100.0
    target = [10.0, 20.0, 30.0, 5.0, 5.0, 40.0]  # inside the RS limits (joints 2/3 are positive on RS)
    await arm.move_to_joint_positions(JointPositions(values=target))
    got = (await arm.get_joint_positions()).values
    assert all(math.isclose(a, b, abs_tol=1.0) for a, b in zip(got, target))
    assert not await arm.is_moving()


async def test_rs_rejects_dm_shaped_targets(factory):
    arm = B601Arm.new(make_config("arm", **RS), {})
    with pytest.raises(ValueError, match="outside the limits"):
        await arm.move_to_joint_positions(JointPositions(values=[0, -90, 0, 0, 0, 0]))


async def test_rs_positions_track_the_arm_with_torque_off(factory):
    """Bench 2026-09-18: stopped RobStride motors stop streaming and motorbridge serves the
    last frame, so with torque off the arm must read positions by parameter instead."""
    arm = B601Arm.new(make_config("arm", **RS), {})
    ctrl = factory.latest
    await arm.do_command({"torque": "disable"})
    for cid, m in ctrl.motors.items():
        m.pos = math.radians(10.0 * cid)  # moved by hand
    got = (await arm.get_joint_positions()).values
    assert [round(v, 3) for v in got] == [10.0, 20.0, 30.0, 40.0, 50.0, 60.0]
    assert arm._health_report()["joint1"]["position_only"] is True
    # torque back on: streaming resumes and is trusted again
    await arm.do_command({"torque": "enable"})
    ctrl.motors[1].pos = 0.0
    assert round((await arm.get_joint_positions()).values[0], 3) == 0.0
    assert arm._health_report()["joint1"]["position_only"] is False


async def test_rs_kinematics_carry_the_rs_joint_limits(factory):
    """viam-server checks MoveToJointPositions against the served URDF's limits. The DM
    URDF puts joints 2 and 3 in -180..0, so an RS arm serving it could not move them at all."""
    import xml.etree.ElementTree as ET

    def limits(data):
        root = ET.fromstring(data)
        return {
            j.get("name"): (float(j.find("limit").get("lower")), float(j.find("limit").get("upper")))
            for j in root.findall("joint")
            if j.get("type") == "revolute"
        }

    rs = B601Arm.new(make_config("arm", **RS), {})
    got = limits((await rs.get_kinematics())[1])
    assert got["joint2"] == (math.radians(-5.0), math.radians(179.0))
    assert got["joint1"] == (math.radians(-160.0), math.radians(160.0))
    dm = B601Arm.new(make_config("arm2", port="/dev/fake1"), {})
    # DM serves its soft limits too: the URDF caps joints 2 and 3 at exactly 0 and the arm rests
    # just above it (bench 2026-12-08: +0.84 / +0.40 deg), which left IK with no valid start state.
    assert limits((await dm.get_kinematics())[1])["joint2"] == (math.radians(-179.0), math.radians(1.0))


async def test_rs_limits_admit_a_slightly_negative_rest_pose(factory):
    """Bench 2026-09-18: the RS arm rests at about -1 deg on joints 2 and 3 (zero calibration is
    not exact), so a limit at -1.0 rejected the arm's own rest pose."""
    arm = B601Arm.new(make_config("arm", **RS), {})
    for m in factory.latest.motors.values():
        m.vel_cap = 100.0
    await arm.move_to_joint_positions(JointPositions(values=[0, -3, -3, 0, 0, 0]))


def test_switching_variant_on_the_same_port_reopens_the_bus(factory):
    arm = B601Arm.new(make_config("arm", **RS), {})
    first = arm.bus
    arm.reconfigure(make_config("arm", **dict(FAST, port="can0")), {})
    assert arm.bus is not first and arm.bus.vendor == "damiao"
    assert first.controller is None  # released


async def test_gripper_attaches_to_an_rs_arm(factory):
    """The RS guard is gone: an rs gripper shares the arm's CAN channel."""
    arm = B601Arm.new(make_config("arm", **RS), {})
    g = B601Gripper.new(make_config("gripper", variant="rs", port=RS["port"], open_position_deg=-120.0), {})
    assert g.bus is arm.bus


def test_dm_gripper_refuses_an_rs_bus(factory):
    """A gripper left at the default dm variant must not open a Damiao controller on a CAN channel."""
    B601Arm.new(make_config("arm", **RS), {})
    with pytest.raises(ValueError, match="robstride"):
        B601Gripper.new(make_config("gripper", port=RS["port"]), {})


def test_rs_attributes_still_override_the_defaults(factory):
    arm = B601Arm.new(make_config("arm", **dict(RS, mit_kp=[1, 2, 3, 4, 5, 6], joint_limits_deg=[[-10, 10]] * 6)), {})
    assert arm.mit_kp == [1.0, 2.0, 3.0, 4.0, 5.0, 6.0]
    assert arm.joint_limits == [(-10.0, 10.0)] * 6


def test_reconnect_reenables_active_report_on_rs(factory):
    arm = B601Arm.new(make_config("arm", **RS), {})
    for cid in ARM_CAN_IDS:
        factory.latest.motors[cid].active_report = False
    factory.persist(factory.latest)
    arm.bus.reconnect()
    assert all(factory.latest.motors[cid].active_report for cid in ARM_CAN_IDS)
    assert arm._torque_enabled


def test_monitor_tick_ignores_position_only_states_directly(factory, monkeypatch):
    arm = B601Arm.new(make_config("arm", **dict(RS, torque_limit_nm=1.0, temperature_limit_c=50.0)), {})
    monkeypatch.setattr(
        arm,
        "_read_states",
        lambda retries=1: {
            cid: bus_mod.PositionOnlyState(
                can_id=cid, arbitration_id=0xFD, status_code=0, pos=0.0, vel=0.0, torq=5.0, t_mos=99.0, t_rotor=0.0
            )
            for cid in ARM_CAN_IDS
        },
    )
    trip_counts = [2] * 6
    arm._monitor_tick(trip_counts)
    assert trip_counts == [2] * 6


async def test_rs_motors_stay_enabled_across_manual_mode(factory):
    # A RobStride drops to reset when its run mode changes, so enabling before the
    # mode switch left the arm limp in manual mode and dead after it (bench 2026-12-08).
    arm = B601Arm.new(make_config("arm", **RS), {})
    motors = [factory.latest.motors[c] for c in ARM_CAN_IDS]
    assert all(m.enabled for m in motors)
    await arm.set_manual_mode(True)
    assert all(m.enabled for m in motors), "limp in manual mode"
    await arm.set_manual_mode(False)
    assert all(m.enabled for m in motors), "disabled after manual mode"
    assert (await arm.do_command({"health": True}))["health"]["joint1"]["mode"] == "run"


async def test_rs_manual_mode_has_no_gravity_feedforward(factory):
    arm = B601Arm.new(make_config("arm", **dict(RS, gravity_scale=1.0)), {})
    assert arm.gravity_scale == 0.0
    assert arm.manual_torques([0.0] * 6) == [0.0] * 6
    dm = B601Arm.new(make_config("dm", **dict(FAST, gravity_scale=0.5)), {})
    assert dm.gravity_scale == 0.5


async def test_raw_state_on_rs_reports_health_dicts(factory):
    arm = B601Arm.new(make_config("arm", **RS), {})
    r = await arm.do_command({"raw_state": True})
    for name in ("joint1", "joint2", "joint3", "joint4", "joint5", "joint6"):
        assert r["raw_state"][name]["position_only"] is False
        assert r["raw_state"][name]["status"] == "ok"


async def test_rs_arm_serves_the_rs_model(factory):
    import xml.etree.ElementTree as ET

    rs = B601Arm.new(make_config("arm", **RS), {})
    dm = B601Arm.new(make_config("arm2", port="/dev/fake1"), {})
    assert rs.model is spatial.MODELS["rs"] and dm.model is spatial.MODELS["dm"]
    root = ET.fromstring((await rs.get_kinematics())[1])
    assert root.get("name") == "rebot_b601_rs"
    assert float(root.find("joint[@name='joint2']/limit").get("lower")) == pytest.approx(math.radians(-5.0))
    p_rs = await rs.get_end_position()
    p_dm = await dm.get_end_position()
    assert math.isclose(p_rs.x, 135.5, abs_tol=0.5) and math.isclose(p_rs.z, 217.7, abs_tol=0.5)
    assert not math.isclose(p_rs.x, p_dm.x, abs_tol=5.0)


async def test_rs_manual_torques_use_the_rs_model_but_stay_zero_until_enabled(factory):
    rs = B601Arm.new(make_config("arm", **RS), {})
    assert rs.gravity_scale == 0.0  # still forced off until the bench check (Task 8)
    assert rs.manual_torques([0] * 6) == [0.0] * 6
    rs.gravity_scale = 1.0  # the guard, not an empty model, is what zeroes the torques
    assert any(abs(t) > 0.1 for t in rs.manual_torques([0, 90, 0, 0, 0, 0]))


def test_dm_manual_torques_clamp_to_the_dm_efforts(factory):
    dm = B601Arm.new(make_config("arm", port="/dev/fake0", gravity_scale=1000.0), {})
    taus = dm.manual_torques([0] * 6)
    assert all(abs(t) <= e + 1e-9 for t, e in zip(taus, spatial.MODELS["dm"].effort_nm))
    assert any(abs(t) == e for t, e in zip(taus, spatial.MODELS["dm"].effort_nm) if e)  # the clamp bit


def test_missing_primitives_are_warned_about_once_at_configure(factory, caplog, monkeypatch, tmp_path):
    import logging

    # tmp_path holds no primitives.json, so this stands in for a variant whose assets are absent.
    monkeypatch.setattr(
        spatial, "MODELS", {**spatial.MODELS, "rs": spatial.Model("rs", spatial.RS_URDF_PATH, tmp_path, "gripper_end")}
    )
    with caplog.at_level(logging.WARNING, logger="src.rebot_b601.arm"):
        B601Arm.new(make_config("arm", **RS), {})
    assert sum(1 for r in caplog.records if "no collision primitives" in r.getMessage()) == 1
    caplog.clear()
    with caplog.at_level(logging.WARNING, logger="src.rebot_b601.arm"):
        B601Arm.new(make_config("arm2", port="/dev/fake1"), {})  # DM has assets
    assert not any("no collision primitives" in r.getMessage() for r in caplog.records)


async def test_rs_gravity_torques_command_reports_but_does_not_apply(factory):
    arm = B601Arm.new(make_config("arm", **RS), {})
    r = await arm.do_command({"gravity_torques": True})
    assert "unverified" in r["gravity_torques"]["note"]
    assert len(r["gravity_torques"]["torques_nm"]) == 6
    assert arm.gravity_scale == 0.0  # reported, never applied
    dm = B601Arm.new(make_config("arm2", **dict(FAST, port="/dev/fake1")), {})
    taus = (await dm.do_command({"gravity_torques": True}))["gravity_torques"]
    assert len(taus) == 6 and all(isinstance(t, float) for t in taus)


async def test_rs_geometries_follow_the_rs_model(factory):
    rs = B601Arm.new(make_config("arm", **RS), {})
    geos = await rs.get_geometries()
    assert [g.label for g in geos] == rs.model.arm_links
    assert geos[2].center.x < 0  # link2's box sits behind the base at the rest pose (upper arm points back)
    assert geos[2].box.dims_mm.x == pytest.approx(326.53, abs=0.1)  # the RS link2 box; DM's is ~321


def test_rs_gripper_needs_only_the_arm_name(factory):
    # Under viam-server the arm dependency is a gRPC client, but both run in this module process,
    # so the gripper finds the local arm by name and takes its channel and variant.
    arm = B601Arm.new(make_config("b601-arm", **RS), {})
    B601Gripper.validate_config(make_config("gripper", arm="b601-arm"))
    g = B601Gripper.new(make_config("gripper", arm="b601-arm", open_position_deg=-120.0), {})
    assert g.variant == "rs" and g.bus is arm.bus


def test_rs_gripper_without_port_or_a_local_arm_says_what_to_set(factory):
    with pytest.raises(ValueError, match="port"):
        B601Gripper.validate_config(make_config("gripper", variant="rs"))
    B601Gripper.validate_config(make_config("gripper", variant="rs", arm="elsewhere"))
    with pytest.raises(ValueError, match="'port'"):
        B601Gripper.new(make_config("gripper", variant="rs", arm="elsewhere"), {})
