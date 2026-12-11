"""The relay's logic, shared by the real relay on the B1 and by the emulator.

Rules (the safety story in one place):

- Nothing is sent to the robot until a client is talking to the relay (``--monitor`` never sends anything).
- Client motion commands are forwarded only when the relay was started with ``allow_motion`` and the client sets
  ``CMD_MOTION``; everything is clamped to the B1's limits and to the relay's own speed caps.
- If the client goes quiet for ``cmd_timeout`` seconds after having had control, the relay holds a stop (zero
  velocity, standing) and keeps holding it: stop the relay to give the robot back to the remote.
- One client at a time: another address is ignored until the current one has been quiet for ``client_timeout``.

This file is copied onto the robot: Python 3.8, standard library only.
"""

from __future__ import annotations

import socket
import time
from typing import Callable, Optional, Tuple

try:  # copied next to protocol.py on the robot, imported as a package on the client side
    from . import protocol as p
except ImportError:  # pragma: no cover
    import protocol as p  # type: ignore[no-redef]


class Backend:
    """What the relay talks to: Unitree's SDK on the robot, or the simulated B1."""

    simulated = False

    def recv(self) -> Optional[p.State]:
        """The newest robot state, or None when nothing new arrived since the last call."""
        raise NotImplementedError

    def send(self, cmd: p.Command) -> None:
        """Send one HighCmd."""
        raise NotImplementedError


class RelayCore:
    def __init__(
        self,
        backend: Backend,
        host: str = "0.0.0.0",
        port: int = p.DEFAULT_PORT,
        allow_motion: bool = False,
        monitor_only: bool = False,
        max_speed: float = 0.5,
        max_yaw_speed: float = 0.6,
        cmd_timeout: float = 0.15,
        client_timeout: float = 2.0,
        state_rate: float = 50.0,
        clock: Callable[[], float] = time.monotonic,
        log: Callable[[str], None] = print,
    ) -> None:
        self.backend = backend
        self.allow_motion = allow_motion and not monitor_only
        self.monitor_only = monitor_only
        self.max_speed = max_speed
        self.max_yaw_speed = max_yaw_speed
        self.cmd_timeout = cmd_timeout
        self.client_timeout = client_timeout
        self.state_period = 1.0 / state_rate
        self.clock = clock
        self.log = log

        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind((host, port))
        self.sock.setblocking(False)
        self.address = self.sock.getsockname()

        self.client: Optional[Tuple[str, int]] = None
        self.last_cmd: Optional[p.Command] = None
        self.last_cmd_time = -1e9
        self.robot = p.State()
        self.last_robot_time = -1e9
        self.had_control = False
        self.holding_stop = False
        self.hold_mode = p.MODE_IDLE
        self.timeouts = 0
        self.state_seq = 0
        self.last_state_sent = -1e9
        self.sent: Optional[p.Command] = None  # the last HighCmd sent, for tests and logs
        self._sdk_count = 0
        self._cmd_count = 0
        self._rate_start = clock()
        self.sdk_rx_hz = 0
        self.cmd_rx_hz = 0

    # -- one step ---------------------------------------------------------------------------------------------------

    def tick(self) -> None:
        now = self.clock()
        self._read_clients(now)
        state = self.backend.recv()
        if state is not None:
            self.robot = state
            self.last_robot_time = now
            self._sdk_count += 1
        out = self._decide(now)
        if out is not None:
            self.backend.send(out)
        self.sent = out
        self._update_rates(now)
        if self.client is not None and now - self.last_state_sent >= self.state_period:
            self._send_state(now)

    def close(self) -> None:
        self.sock.close()

    # -- internals --------------------------------------------------------------------------------------------------

    def _client_alive(self, now: float) -> bool:
        return self.client is not None and now - self.last_cmd_time < self.client_timeout

    def _read_clients(self, now: float) -> None:
        while True:
            try:
                data, addr = self.sock.recvfrom(2048)
            except (BlockingIOError, InterruptedError):
                return
            except OSError:
                return
            try:
                cmd = p.Command.unpack(data)
            except ValueError:
                continue
            if self.client is not None and addr != self.client and self._client_alive(now):
                continue  # someone else has the robot
            if addr != self.client:
                self.log("client %s:%d connected" % addr)
            self.client = addr
            self.last_cmd = cmd
            self.last_cmd_time = now
            self._cmd_count += 1

    def _stop_command(self) -> p.Command:
        return p.Command(flags=p.CMD_STOP, mode=self.hold_mode)

    def _decide(self, now: float) -> Optional[p.Command]:
        if self.monitor_only or self.client is None:
            return None
        fresh = self.last_cmd is not None and now - self.last_cmd_time < self.cmd_timeout
        if not fresh:
            if not self.had_control:
                return None  # it never moved the robot: go quiet, as before the client came
            if not self.holding_stop:
                self.timeouts += 1
                self.log("client quiet for %.0f ms: holding a stop" % (self.cmd_timeout * 1000))
            self.holding_stop = True
            return self._stop_command()
        assert self.last_cmd is not None
        cmd = self.last_cmd
        self.holding_stop = False
        if cmd.flags & p.CMD_STOP:
            return self._stop_command()
        if cmd.flags & p.CMD_MOTION and self.allow_motion:
            out = cmd.clamped()
            out.vx = max(-self.max_speed, min(self.max_speed, out.vx))
            out.vy = max(-self.max_speed, min(self.max_speed, out.vy))
            out.wz = max(-self.max_yaw_speed, min(self.max_yaw_speed, out.wz))
            # A stop keeps a lying robot lying: only modes that end standing hold a stand.
            self.hold_mode = out.mode if out.mode in (p.MODE_STAND_DOWN, p.MODE_DAMPING) else p.MODE_IDLE
            self.had_control = True
            return out
        # Ping, or motion not allowed: keep the link (state) up with a neutral command.
        return self._stop_command() if self.had_control else p.Command(mode=p.MODE_IDLE)

    def _flags(self, now: float) -> int:
        flags = 0
        if now - self.last_robot_time < 0.5:
            flags |= p.ST_SDK_LINK
        fresh = self.last_cmd is not None and now - self.last_cmd_time < self.cmd_timeout
        if (
            fresh
            and self.allow_motion
            and self.last_cmd is not None
            and self.last_cmd.flags & p.CMD_MOTION
            and not self.last_cmd.flags & p.CMD_STOP
        ):
            flags |= p.ST_CONTROL
        if self.holding_stop:
            flags |= p.ST_TIMEOUT_STOP
        if self.allow_motion:
            flags |= p.ST_MOTION_ALLOWED
        if self.backend.simulated:
            flags |= p.ST_SIMULATED
        if self.monitor_only:
            flags |= p.ST_MONITOR_ONLY
        return flags

    def _send_state(self, now: float) -> None:
        assert self.client is not None
        state = self.robot
        self.state_seq += 1
        state.seq = self.state_seq
        state.echo_seq = self.last_cmd.seq if self.last_cmd else 0
        state.echo_t_client = self.last_cmd.t_client if self.last_cmd else 0.0
        state.t_relay = time.time()
        state.flags = self._flags(now)
        state.sdk_rx_hz = self.sdk_rx_hz
        state.cmd_rx_hz = self.cmd_rx_hz
        state.timeouts = self.timeouts
        try:
            self.sock.sendto(state.pack(), self.client)
        except OSError:
            pass
        self.last_state_sent = now

    def _update_rates(self, now: float) -> None:
        elapsed = now - self._rate_start
        if elapsed >= 1.0:
            self.sdk_rx_hz = int(round(self._sdk_count / elapsed))
            self.cmd_rx_hz = int(round(self._cmd_count / elapsed))
            self._sdk_count = 0
            self._cmd_count = 0
            self._rate_start = now


def run_forever(core: RelayCore, period: float = 0.002, status_every: float = 1.0) -> None:
    """Tick at 1/period Hz until Ctrl+C, printing one status line per ``status_every`` seconds."""
    next_tick = time.monotonic()
    next_status = next_tick + status_every
    try:
        while True:
            core.tick()
            now = time.monotonic()
            if now >= next_status:
                r = core.robot
                remote = r.remote
                core.log(
                    "sdk %3d Hz | cmd %3d Hz | mode %-10s | v %+.2f %+.2f %+.2f | soc %3d%% | remote ly %+.2f lx %+.2f "
                    "rx %+.2f%s | %s"
                    % (
                        core.sdk_rx_hz, core.cmd_rx_hz, p.MODE_NAMES.get(r.mode, str(r.mode)), r.velocity[0],
                        r.velocity[1], r.yaw_speed, r.soc, remote.ly, remote.lx, remote.rx,
                        (" [" + ",".join(remote.pressed()) + "]") if remote.buttons else "",
                        ",".join(p.State(flags=core._flags(now)).flag_names()) or "-",
                    )
                )  # fmt: skip
                next_status = now + status_every
            next_tick += period
            delay = next_tick - time.monotonic()
            if delay > 0:
                time.sleep(delay)
            else:
                next_tick = time.monotonic()
    except KeyboardInterrupt:
        core.log("stopping")
    finally:
        core.close()
