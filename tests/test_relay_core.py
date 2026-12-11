"""The relay's safety rules, with a fake clock and a recording backend."""

import socket

from unitree_b1.relay import protocol as p
from unitree_b1.relay.core import Backend, RelayCore


class Clock:
    def __init__(self) -> None:
        self.t = 100.0

    def __call__(self) -> float:
        return self.t


class Recorder(Backend):
    def __init__(self) -> None:
        self.sent: list[p.Command] = []

    def recv(self) -> p.State | None:
        return p.State(soc=50)

    def send(self, cmd: p.Command) -> None:
        self.sent.append(cmd)


def make(**kwargs):  # type: ignore[no-untyped-def]
    clock = Clock()
    backend = Recorder()
    core = RelayCore(backend, host="127.0.0.1", port=0, clock=clock, log=lambda line: None, **kwargs)
    client = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    client.settimeout(0.5)
    return core, backend, clock, client


def send(client: socket.socket, core: RelayCore, cmd: p.Command) -> None:
    client.sendto(cmd.pack(), ("127.0.0.1", core.address[1]))


def tick(core: RelayCore) -> None:
    for _ in range(20):  # let the loopback packet arrive
        before = core.last_cmd_time
        core.tick()
        if core.last_cmd_time != before:
            return


WALK = p.Command(flags=p.CMD_MOTION, mode=p.MODE_WALK, vx=1.0, vy=0.2, wz=0.7)


def test_nothing_is_sent_without_a_client() -> None:
    core, backend, clock, _ = make(allow_motion=True)
    for _ in range(10):
        core.tick()
        clock.t += 0.002
    assert backend.sent == []


def test_monitor_never_sends_even_with_a_client() -> None:
    core, backend, clock, client = make(monitor_only=True, allow_motion=True)
    send(client, core, WALK)
    tick(core)
    assert backend.sent == []
    data, _ = client.recvfrom(4096)
    assert p.State.unpack(data).flag_names() == ["sdk_link", "monitor_only"]


def test_motion_is_not_forwarded_unless_allowed() -> None:
    core, backend, clock, client = make(allow_motion=False)
    send(client, core, WALK)
    tick(core)
    assert backend.sent[-1].mode == p.MODE_IDLE and backend.sent[-1].vx == 0.0


def test_motion_is_capped() -> None:
    core, backend, clock, client = make(allow_motion=True, max_speed=0.5, max_yaw_speed=0.6)
    send(client, core, WALK)
    tick(core)
    out = backend.sent[-1]
    assert out.mode == p.MODE_WALK and out.vx == 0.5 and abs(out.vy - 0.2) < 1e-6 and out.wz == 0.6


def test_silence_after_control_holds_a_stop() -> None:
    core, backend, clock, client = make(allow_motion=True)
    send(client, core, WALK)
    tick(core)
    clock.t += 0.2  # quiet longer than cmd_timeout (0.15 s)
    core.tick()
    out = backend.sent[-1]
    assert out.flags & p.CMD_STOP and out.vx == 0.0 and out.mode == p.MODE_IDLE
    assert core.timeouts == 1
    clock.t += 5.0  # and keeps holding it
    core.tick()
    assert backend.sent[-1].flags & p.CMD_STOP and core.timeouts == 1


def test_silence_without_control_goes_quiet() -> None:
    core, backend, clock, client = make(allow_motion=True)
    send(client, core, p.Command(flags=p.CMD_PING))
    tick(core)
    count = len(backend.sent)
    clock.t += 0.5
    core.tick()
    assert len(backend.sent) == count


def test_stop_keeps_a_lying_robot_lying() -> None:
    core, backend, clock, client = make(allow_motion=True)
    send(client, core, p.Command(flags=p.CMD_MOTION, mode=p.MODE_STAND_DOWN))
    tick(core)
    clock.t += 0.2
    core.tick()
    assert backend.sent[-1].mode == p.MODE_STAND_DOWN


def test_second_client_is_ignored_while_the_first_is_alive() -> None:
    core, backend, clock, client = make(allow_motion=True)
    send(client, core, WALK)
    tick(core)
    other = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    send(other, core, p.Command(flags=p.CMD_MOTION, mode=p.MODE_WALK, vx=-0.3))
    for _ in range(5):
        core.tick()
    assert core.client == client.getsockname() or core.client[1] == client.getsockname()[1]
    assert backend.sent[-1].vx > 0
