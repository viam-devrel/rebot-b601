"""Moves that do not arrive must fail, not return as if they had (bench 2026-12-08: disabled
RS motors ignored every setpoint and the move only logged a settle timeout)."""

import asyncio
import math

import pytest
from viam.proto.component.arm import JointPositions

from src.rebot_b601.arm import MoveIncompleteError


async def test_a_joint_that_never_moves_fails_the_move(fast_arm):
    arm, ctrl = fast_arm
    ctrl.motors[1].stall_at = 0.0  # joint1 stuck where it is
    with pytest.raises(MoveIncompleteError, match="joint1"):
        await arm.move_to_joint_positions(JointPositions(values=[30, 0, 0, 0, 0, 0]))


async def test_falling_a_few_degrees_short_still_only_warns(fast_arm):
    # RS in pos_vel routinely stops ~3 deg short; that stays a warning.
    arm, ctrl = fast_arm
    ctrl.motors[1].stall_at = math.radians(27.0)
    await arm.move_to_joint_positions(JointPositions(values=[30, 0, 0, 0, 0, 0]))


async def test_a_streamed_move_that_never_arrives_fails(fast_arm):
    arm, ctrl = fast_arm
    ctrl.motors[1].stall_at = 0.0
    session = arm.start_streamed_move(None)
    session.feed([(0.0, [0, 0, 0, 0, 0, 0]), (0.1, [15, 0, 0, 0, 0, 0]), (0.2, [30, 0, 0, 0, 0, 0])])
    with pytest.raises(MoveIncompleteError, match="joint1"):
        await asyncio.to_thread(session.finish)


async def test_rs_motors_found_in_reset_are_re_enabled_before_a_move(factory, caplog):
    # Bench 2026-12-08: all six RS motors in reset while the module believed torque was on.
    from src.rebot_b601.arm import ARM_CAN_IDS, B601Arm
    from tests.conftest import FAST, make_config

    arm = B601Arm.new(make_config("arm", **dict(FAST, variant="rs", port="can0")), {})
    motors = [factory.latest.motors[c] for c in ARM_CAN_IDS]
    for m in motors:
        m.vel_cap = 100.0
        m.disable()  # what a run-mode change or a power blip leaves behind
    await arm.move_to_joint_positions(JointPositions(values=[10, 10, 10, 0, 0, 0]))
    assert all(m.enabled for m in motors)
    assert "reset" in caplog.text


async def test_rs_motors_that_stay_in_reset_refuse_the_move(factory):
    from src.rebot_b601.arm import ARM_CAN_IDS, B601Arm
    from tests.conftest import FAST, make_config

    arm = B601Arm.new(make_config("arm", **dict(FAST, variant="rs", port="can0")), {})
    stuck = factory.latest.motors[ARM_CAN_IDS[2]]
    stuck.disable()
    stuck.enable = lambda: None  # e.g. the motor lost power: it never comes back
    with pytest.raises(RuntimeError, match="joint3.*reset"):
        await arm.move_to_joint_positions(JointPositions(values=[10, 10, 10, 0, 0, 0]))


async def test_an_rs_motor_in_reset_with_a_fault_is_not_re_enabled(factory):
    # Bench 2026-12-09: joint2 dropped to reset reporting over-current + HALL encoder fault,
    # and the reset check re-enabled it without looking at the fault.
    from src.rebot_b601.arm import B601Arm
    from src.rebot_b601.damiao import MotorFault
    from tests.conftest import FAST, make_config

    arm = B601Arm.new(make_config("arm", **dict(FAST, variant="rs", port="can0")), {})
    m = factory.latest.motors[2]
    m.disable()
    m.status_code = 0x12  # over-current, HALL encoder fault
    m._frozen = m._state()
    with pytest.raises(MotorFault, match="joint2 .*HALL encoder fault"):
        await arm.move_to_joint_positions(JointPositions(values=[5, 0, 0, 0, 0, 0]))
    assert not m.enabled
