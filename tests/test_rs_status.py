"""RobStride status decoding: mode vs fault bits, across both motorbridge state layouts.

Frames are from a B601-RS bus (candump), all six joints enabled and healthy:
29-bit id 0x18 | mode/faults | motor id | host 0xFD.
"""

from dataclasses import dataclass

import pytest

from src.rebot_b601 import damiao
from src.rebot_b601.damiao import JointHealth

HEALTHY_RUN_FRAMES = [0x188001FD, 0x188002FD, 0x188003FD, 0x188004FD, 0x188005FD, 0x188006FD]


@dataclass
class StateV05:
    """motorbridge < 0.6: status_code is the RobStride fault bitfield, no fault_code."""

    status_code: int
    can_id: int = 1
    pos: float = 0.0
    vel: float = 0.0
    torq: float = 0.0
    t_mos: float = 29.0
    t_rotor: float = 0.0


@dataclass
class StateV06(StateV05):
    """motorbridge >= 0.6: status_code is the mode, fault_code the fault bitfield."""

    fault_code: int = 0


def state_from_frame(arbitration_id: int, layout):
    _, mode, faults, motor_id, _ = damiao.decode_robstride_status_id(arbitration_id)
    if layout is StateV06:
        return StateV06(status_code=mode, fault_code=faults, can_id=motor_id)
    return StateV05(status_code=faults, can_id=motor_id)


def test_decode_status_id_reads_mode_and_faults_from_their_own_bits():
    comm_type, mode, faults, motor_id, host_id = damiao.decode_robstride_status_id(0x188001FD)
    assert (comm_type, mode, faults, motor_id, host_id) == (0x18, 2, 0, 0x01, 0xFD)
    # Each documented fault bit lands on its flag and leaves the mode alone.
    for bit, name in damiao.ROBSTRIDE_FAULT_BITS.items():
        frame = 0x18800000 | (bit << 16) | 0x01FD
        _, mode, faults, _, _ = damiao.decode_robstride_status_id(frame)
        assert mode == 2 and faults == bit
        assert damiao.status_text(faults, "robstride") == name


@pytest.mark.parametrize("frame", HEALTHY_RUN_FRAMES)
@pytest.mark.parametrize("layout", [StateV05, StateV06])
def test_healthy_run_mode_frame_is_not_a_fault(frame, layout):
    h = JointHealth.from_state(frame >> 8 & 0xFF, state_from_frame(frame, layout), "robstride")
    assert not h.fault
    assert h.status == "ok" and h.status_code == 0
    assert h.mode == ("run" if layout is StateV06 else None)


def test_run_mode_in_status_code_is_not_read_as_over_current():
    # The bug: motorbridge >= 0.6 reports mode 2 (Run) in status_code, and 0x2 is the
    # over-current bit when status_code is taken as the fault bitfield.
    h = JointHealth.from_state(1, StateV06(status_code=2, fault_code=0), "robstride")
    assert not h.fault and h.status == "ok" and h.mode == "run"
    assert h.as_dict()["mode"] == "run"


def test_real_faults_still_block_in_both_layouts():
    over_current = 0x02
    for state in (StateV05(status_code=over_current), StateV06(status_code=2, fault_code=over_current)):
        h = JointHealth.from_state(1, state, "robstride")
        assert h.fault and h.status == "over-current" and h.status_code == over_current


def test_damiao_decoding_ignores_the_robstride_fields():
    h = JointHealth.from_state(1, StateV06(status_code=0x1, fault_code=0), "damiao")
    assert not h.fault and h.status == "enabled" and h.mode is None
    h = JointHealth.from_state(1, StateV06(status_code=0xA, fault_code=0xA), "damiao")
    assert h.fault and h.status == "over-current"
