import math

import pytest

from unitree_b1.relay import protocol as p


def test_command_round_trip() -> None:
    cmd = p.Command(seq=7, t_client=12.5, flags=p.CMD_MOTION, mode=p.MODE_WALK, gait=1, vx=0.4, vy=-0.1, wz=0.3)
    packet = cmd.pack()
    assert len(packet) == p.CMD_SIZE
    back = p.Command.unpack(packet)
    assert back.seq == 7 and back.mode == p.MODE_WALK and back.flags == p.CMD_MOTION
    assert back.vx == pytest.approx(0.4) and back.vy == pytest.approx(-0.1) and back.wz == pytest.approx(0.3)


def test_command_rejects_garbage() -> None:
    with pytest.raises(ValueError):
        p.Command.unpack(b"x" * p.CMD_SIZE)
    with pytest.raises(ValueError):
        p.Command.unpack(b"\x00" * 19)  # Jeff's old 19 byte joystick packet


def test_clamped_keeps_b1_limits() -> None:
    cmd = p.Command(mode=99, vx=5.0, vy=-3.0, wz=math.nan, body_height=1.0, roll=-2.0).clamped()
    assert cmd.mode == p.MODE_FORCE_STAND
    assert cmd.vx == p.VX_MAX and cmd.vy == -p.VY_MAX and cmd.wz == 0.0
    assert cmd.body_height == p.BODY_HEIGHT_MAX and cmd.roll == -p.ROLL_MAX
    assert p.Command(vx=-5.0).clamped().vx == p.VX_MIN


def test_state_round_trip_with_remote() -> None:
    remote = p.Remote(buttons=(1 << 2) | (1 << 8), lx=-0.25, ly=0.75, rx=0.1, ry=0.0, l2=0.0)
    state = p.State(
        seq=3, echo_seq=9, flags=p.ST_SDK_LINK | p.ST_SIMULATED, mode=p.MODE_WALK, position=(1.0, 2.0, 0.0),
        velocity=(0.3, 0.0, 0.1), quaternion=(1.0, 0.0, 0.0, 0.0), soc=81, current_ma=-4200,
        motor_temp=[40] * 12, motor_q=[0.1 * i for i in range(12)], remote_raw=remote.to_bytes(), timeouts=2,
    )  # fmt: skip
    packet = state.pack()
    assert len(packet) == p.STATE_SIZE
    back = p.State.unpack(packet)
    assert back.mode == p.MODE_WALK and back.soc == 81 and back.current_ma == -4200 and back.timeouts == 2
    assert back.position[:2] == pytest.approx((1.0, 2.0))
    assert back.motor_q[11] == pytest.approx(1.1)
    assert back.flag_names() == ["sdk_link", "simulated"]
    r = back.remote
    assert r.ly == pytest.approx(0.75) and r.lx == pytest.approx(-0.25)
    assert r.pressed() == ["start", "A"]
    assert r.is_active()


def test_state_pack_survives_out_of_range_values() -> None:
    state = p.State(motor_temp=[500] * 3, soc=300, foot_force=(99999, -99999), current_ma=10**12)
    back = p.State.unpack(state.pack())
    assert back.motor_temp[:3] == [127, 127, 127] and back.motor_temp[3] == 0
    assert back.soc == 255 and back.foot_force == (32767, -32768, 0, 0)
