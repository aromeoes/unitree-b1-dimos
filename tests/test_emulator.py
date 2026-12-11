"""The client link against the emulator over real UDP: the path DimOS uses in simulation."""

import math
import time

import pytest

from unitree_b1.link import B1Link
from unitree_b1.relay import protocol as p
from unitree_b1.sim.emulator import Emulator
from unitree_b1.sim.model import B1Model, Faults, Hand


def wait_for(predicate, timeout: float = 3.0) -> bool:  # type: ignore[no-untyped-def]
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if predicate():
            return True
        time.sleep(0.02)
    return False


def test_link_connects_and_reads_state() -> None:
    with Emulator() as emu, B1Link("127.0.0.1", emu.port) as link:
        assert wait_for(link.connected)
        state = link.state
        assert state is not None and "simulated" in state.flag_names() and "sdk_link" in state.flag_names()
        assert 0 < state.soc <= 100
        assert link.rtt_ms is not None and link.rtt_ms < 100


def test_walk_forward_moves_forward() -> None:
    with Emulator() as emu, B1Link("127.0.0.1", emu.port) as link:
        assert wait_for(link.connected)
        time.sleep(1.6)  # boot stand up
        link.walk(0.5, 0.0, 0.0)
        time.sleep(2.0)
        link.halt()
        time.sleep(0.5)
        snap = emu.snapshot()
        assert snap["x"] > 0.5 and abs(snap["y"]) < 0.05
        state = link.state
        assert state is not None and state.position[0] > 0.5  # the robot's own odometry agrees


def test_relay_holds_a_stop_when_the_client_dies() -> None:
    with Emulator() as emu:
        link = B1Link("127.0.0.1", emu.port).start()
        assert wait_for(link.connected)
        time.sleep(1.6)
        link.walk(0.5, 0.0, 0.0)
        time.sleep(1.0)
        link.stop(send_stop=False)  # the client vanishes mid walk (Wi-Fi drop, crash)
        time.sleep(1.0)
        x1 = emu.snapshot()["x"]
        time.sleep(1.0)
        assert emu.snapshot()["x"] - x1 < 0.01
        assert emu.core.timeouts == 1


def test_turning_left_is_positive_yaw() -> None:
    with Emulator() as emu, B1Link("127.0.0.1", emu.port) as link:
        assert wait_for(link.connected)
        time.sleep(1.6)
        link.walk(0.0, 0.0, 0.5)
        time.sleep(1.5)
        link.halt()
        assert emu.snapshot()["yaw"] > 0.3


def test_remote_flip_shows_in_received_remote() -> None:
    """The diagnosis: the hand pushes forward, the robot receives backward, and walks backward."""
    model = B1Model(faults=Faults(ly_flip_chance=1.0))
    with Emulator(model, monitor_only=True) as emu, B1Link("127.0.0.1", emu.port) as link:
        assert wait_for(link.connected)
        time.sleep(1.6)
        emu.set_hand(Hand(buttons=1 << 2))  # START: walk
        time.sleep(0.1)
        emu.set_hand(Hand(ly=0.6))  # the hand pushes forward
        time.sleep(1.5)
        state = link.state
        assert state is not None
        assert state.remote.ly < -0.5  # ... the robot received backward
        assert state.velocity[0] < -0.2 and emu.snapshot()["x"] < -0.1


def test_robot_side_reverse_shows_in_velocity_not_in_remote() -> None:
    model = B1Model(faults=Faults(reverse_chance=1.0))
    with Emulator(model, monitor_only=True) as emu, B1Link("127.0.0.1", emu.port) as link:
        assert wait_for(link.connected)
        time.sleep(1.6)
        emu.set_hand(Hand(buttons=1 << 2))
        time.sleep(0.1)
        emu.set_hand(Hand(ly=0.6))
        time.sleep(1.5)
        state = link.state
        assert state is not None
        assert state.remote.ly > 0.5  # the robot received forward
        assert state.velocity[0] < -0.2  # and walked backward


def test_remote_is_overridden_while_dimos_commands() -> None:
    """Modelled assumption (to check on the real B1): fresh SDK commands win over the remote."""
    with Emulator() as emu, B1Link("127.0.0.1", emu.port) as link:
        assert wait_for(link.connected)
        time.sleep(1.6)
        emu.set_hand(Hand(buttons=1 << 2))
        time.sleep(0.1)
        emu.set_hand(Hand(ly=0.6))
        time.sleep(1.0)
        assert abs(emu.snapshot()["x"]) < 0.02


def test_lateral_drift_shows_in_sideways_velocity() -> None:
    model = B1Model(faults=Faults(lateral_drift=0.2))
    with Emulator(model) as emu, B1Link("127.0.0.1", emu.port) as link:
        assert wait_for(link.connected)
        time.sleep(1.6)
        link.walk(0.5, 0.0, 0.0)
        time.sleep(2.0)
        snap = emu.snapshot()
        assert snap["y"] > 0.1 and link.state is not None and link.state.velocity[1] > 0.05


@pytest.mark.parametrize("loss", [0.2])
def test_link_survives_packet_loss(loss: float) -> None:
    with Emulator(loss=loss, latency_ms=30) as emu, B1Link("127.0.0.1", emu.port) as link:
        assert wait_for(link.connected)
        time.sleep(1.6)
        link.walk(0.4, 0.0, 0.0)
        time.sleep(2.0)
        link.halt()
        assert emu.snapshot()["x"] > 0.3
        assert emu.core.timeouts == 0  # 20 % loss at 50 Hz never leaves 150 ms of silence


def test_lie_down_and_stand_up() -> None:
    with Emulator() as emu, B1Link("127.0.0.1", emu.port) as link:
        assert wait_for(link.connected)
        time.sleep(1.6)
        assert emu.snapshot()["z"] > 0.5
        link.mode(p.MODE_STAND_DOWN)
        time.sleep(2.5)
        assert emu.snapshot()["z"] < 0.3
        link.mode(p.MODE_STAND_UP)
        time.sleep(2.5)
        assert emu.snapshot()["z"] > 0.5


def test_body_pose_in_force_stand() -> None:
    with Emulator() as emu, B1Link("127.0.0.1", emu.port) as link:
        assert wait_for(link.connected)
        time.sleep(1.6)
        link.pose(roll=0.2, pitch=-0.1, height=-0.1)
        time.sleep(1.0)
        snap = emu.snapshot()
        assert snap["roll"] == pytest.approx(0.2, abs=0.02) and snap["z"] == pytest.approx(0.48, abs=0.03)
        assert not math.isnan(snap["joints"][1])
