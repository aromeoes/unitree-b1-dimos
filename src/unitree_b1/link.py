"""Client side of the B1 relay protocol: sends the current command at a fixed rate and keeps the newest state.

No DimOS here, so it can be tested and used from a script (the diagnostics recorder uses it too).
"""

from __future__ import annotations

from collections.abc import Callable
import dataclasses
import socket
import threading
import time

from unitree_b1.relay import protocol as p


class B1Link:
    def __init__(
        self,
        host: str,
        port: int = p.DEFAULT_PORT,
        rate: float = 50.0,
        on_state: Callable[[p.State], None] | None = None,
    ) -> None:
        self.address = (host, port)
        self.period = 1.0 / rate
        self.on_state = on_state
        self._lock = threading.Lock()
        self._cmd = p.Command(flags=p.CMD_PING)
        self._seq = 0
        self._state: p.State | None = None
        self._state_time = -1e9
        self._rtt_ms: float | None = None
        self._received = 0
        self._sent = 0
        self._stop = threading.Event()
        self._sock: socket.socket | None = None
        self._threads: list[threading.Thread] = []

    # -- lifecycle --------------------------------------------------------------------------------------------------

    def start(self) -> "B1Link":
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._sock.settimeout(0.1)
        self._stop.clear()
        self._threads = [
            threading.Thread(target=self._send_loop, name="b1-link-send", daemon=True),
            threading.Thread(target=self._recv_loop, name="b1-link-recv", daemon=True),
        ]
        for thread in self._threads:
            thread.start()
        return self

    def stop(self, send_stop: bool = True) -> None:
        if send_stop and self._sock is not None:
            for _ in range(5):  # a few stops, in case some are lost
                self._send(dataclasses.replace(self._current(), flags=p.CMD_STOP, vx=0.0, vy=0.0, wz=0.0))
                time.sleep(0.02)
        self._stop.set()
        for thread in self._threads:
            thread.join(timeout=1.0)
        if self._sock is not None:
            self._sock.close()
            self._sock = None

    def __enter__(self) -> "B1Link":
        return self.start()

    def __exit__(self, *exc: object) -> None:
        self.stop()

    # -- commands ---------------------------------------------------------------------------------------------------

    def set_command(self, cmd: p.Command) -> None:
        with self._lock:
            self._cmd = cmd

    def walk(self, vx: float, vy: float, wz: float, gait: int = p.GAIT_TROT) -> None:
        self.set_command(p.Command(flags=p.CMD_MOTION, mode=p.MODE_WALK, gait=gait, vx=vx, vy=vy, wz=wz))

    def mode(self, mode: int) -> None:
        self.set_command(p.Command(flags=p.CMD_MOTION, mode=mode))

    def pose(self, roll: float = 0.0, pitch: float = 0.0, yaw: float = 0.0, height: float = 0.0) -> None:
        self.set_command(
            p.Command(flags=p.CMD_MOTION, mode=p.MODE_FORCE_STAND, roll=roll, pitch=pitch, yaw=yaw, body_height=height)
        )

    def halt(self) -> None:
        """Stop moving, stay standing: what the relay also does when this client goes quiet."""
        self.set_command(p.Command(flags=p.CMD_STOP))

    def ping(self) -> None:
        self.set_command(p.Command(flags=p.CMD_PING))

    # -- state ------------------------------------------------------------------------------------------------------

    @property
    def state(self) -> p.State | None:
        with self._lock:
            return self._state

    def state_age(self) -> float:
        with self._lock:
            return time.monotonic() - self._state_time

    def connected(self, max_age: float = 0.5) -> bool:
        return self.state_age() < max_age

    @property
    def rtt_ms(self) -> float | None:
        with self._lock:
            return self._rtt_ms

    def counters(self) -> tuple[int, int]:
        with self._lock:
            return self._sent, self._received

    # -- internals --------------------------------------------------------------------------------------------------

    def _current(self) -> p.Command:
        with self._lock:
            return self._cmd

    def _send(self, cmd: p.Command) -> None:
        if self._sock is None:
            return
        with self._lock:
            self._seq += 1
            seq = self._seq
            self._sent += 1
        packet = dataclasses.replace(cmd, seq=seq, t_client=time.monotonic()).pack()
        try:
            self._sock.sendto(packet, self.address)
        except OSError:
            pass

    def _send_loop(self) -> None:
        next_tick = time.monotonic()
        while not self._stop.is_set():
            self._send(self._current())
            next_tick += self.period
            delay = next_tick - time.monotonic()
            if delay > 0:
                self._stop.wait(delay)
            else:
                next_tick = time.monotonic()

    def _recv_loop(self) -> None:
        while not self._stop.is_set():
            sock = self._sock
            if sock is None:
                return
            try:
                data, _ = sock.recvfrom(4096)
            except TimeoutError:
                continue
            except OSError:
                if self._stop.is_set():
                    return
                time.sleep(0.05)
                continue
            try:
                state = p.State.unpack(data)
            except ValueError:
                continue
            now = time.monotonic()
            with self._lock:
                self._state = state
                self._state_time = now
                self._received += 1
                if state.echo_t_client > 0:
                    self._rtt_ms = (now - state.echo_t_client) * 1000.0
            if self.on_state is not None:
                try:
                    self.on_state(state)
                except Exception:  # a bad callback must not kill the link
                    pass
