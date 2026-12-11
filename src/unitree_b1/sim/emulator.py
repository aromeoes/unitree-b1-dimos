"""B1 emulator: the relay's own logic (RelayCore) over the simulated B1, speaking the real protocol on UDP.

DimOS connects to it exactly as to the relay on the robot, so the simulation exercises the same client code, the same
safety rules (motion allowed or not, speed caps, the stop after a silence) and the same packets. Network faults
(loss, latency) can be added on the link.

    python -m unitree_b1.sim.emulator --allow-motion --port 9191
"""

from __future__ import annotations

import argparse
import collections
import random
import threading
import time
from typing import Any

from unitree_b1.relay import protocol as p
from unitree_b1.relay.core import Backend, RelayCore
from unitree_b1.sim.model import B1Model, Faults, Hand


class SimBackend(Backend):
    simulated = True

    def __init__(self, model: B1Model) -> None:
        self.model = model

    def recv(self) -> p.State | None:
        return self.model.state()

    def send(self, cmd: p.Command) -> None:
        self.model.command(cmd)


class LossySocket:
    """Wraps the relay's UDP socket: drops packets both ways and delays incoming commands."""

    def __init__(self, sock: Any, loss: float, latency_s: float, seed: int = 1) -> None:
        self.sock = sock
        self.loss = loss
        self.latency_s = latency_s
        self.rng = random.Random(seed)
        self.queue: collections.deque[tuple[float, bytes, Any]] = collections.deque()

    def recvfrom(self, size: int) -> tuple[bytes, Any]:
        while True:
            try:
                data, addr = self.sock.recvfrom(size)
            except (BlockingIOError, InterruptedError):
                break
            if self.rng.random() >= self.loss:
                self.queue.append((time.monotonic() + self.latency_s, data, addr))
        if self.queue and self.queue[0][0] <= time.monotonic():
            _, data, addr = self.queue.popleft()
            return data, addr
        raise BlockingIOError

    def sendto(self, data: bytes, addr: Any) -> int:
        if self.rng.random() < self.loss:
            return len(data)
        return self.sock.sendto(data, addr)

    def __getattr__(self, name: str) -> Any:
        return getattr(self.sock, name)


class Emulator:
    """Runs RelayCore + B1Model in a thread at ``rate`` Hz."""

    def __init__(
        self,
        model: B1Model | None = None,
        host: str = "127.0.0.1",
        port: int = 0,
        allow_motion: bool = True,
        monitor_only: bool = False,
        max_speed: float = 1.0,
        max_yaw_speed: float = p.WZ_MAX,
        loss: float = 0.0,
        latency_ms: float = 0.0,
        rate: float = 500.0,
        log: Any = None,
    ) -> None:
        self.model = model or B1Model()
        self.lock = threading.Lock()
        self.core = RelayCore(
            SimBackend(self.model),
            host=host,
            port=port,
            allow_motion=allow_motion,
            monitor_only=monitor_only,
            max_speed=max_speed,
            max_yaw_speed=max_yaw_speed,
            log=log or (lambda line: None),
        )
        if loss or latency_ms:
            self.core.sock = LossySocket(self.core.sock, loss, latency_ms / 1000.0)  # type: ignore[assignment]
        self.port = self.core.address[1]
        self.period = 1.0 / rate
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None

    def start(self) -> "Emulator":
        self._thread = threading.Thread(target=self._run, name="b1-emulator", daemon=True)
        self._thread.start()
        return self

    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
        self.core.close()

    def set_hand(self, hand: Hand) -> None:
        with self.lock:
            self.model.set_hand(hand)

    def set_faults(self, faults: Faults) -> None:
        with self.lock:
            self.model.faults = faults

    def snapshot(self) -> dict[str, Any]:
        """Ground truth for the renderer and tests."""
        with self.lock:
            x, y, z, roll, pitch, yaw = self.model.true_pose()
            return {
                "x": x, "y": y, "z": z, "roll": roll, "pitch": pitch, "yaw": yaw, "base_yaw": self.model.yaw,
                "odom": list(self.model.odom), "joints": list(self.model.joints), "mode": self.model.mode,
                "blocked": self.model.blocked, "soc": self.model.soc, "t": self.model.t,
            }  # fmt: skip

    def _run(self) -> None:
        next_tick = time.monotonic()
        while not self._stop.is_set():
            with self.lock:
                self.core.tick()
                self.model.step(self.period)
            next_tick += self.period
            delay = next_tick - time.monotonic()
            if delay > 0:
                time.sleep(delay)
            else:
                next_tick = time.monotonic()

    def __enter__(self) -> "Emulator":
        return self.start()

    def __exit__(self, *exc: object) -> None:
        self.stop()


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=p.DEFAULT_PORT)
    parser.add_argument("--allow-motion", action="store_true")
    parser.add_argument("--monitor", action="store_true", help="never send to the simulated robot (remote drives)")
    parser.add_argument("--max-speed", type=float, default=1.0)
    parser.add_argument("--loss", type=float, default=0.0, help="packet loss 0..1, both ways")
    parser.add_argument("--latency-ms", type=float, default=0.0, help="delay on incoming commands")
    parser.add_argument("--fault", action="append", default=[], help="name=value, e.g. ly_flip_chance=0.5")
    args = parser.parse_args()

    faults = Faults()
    for item in args.fault:
        name, value = item.split("=", 1)
        if not hasattr(faults, name):
            raise SystemExit(f"unknown fault {name!r}; known: {', '.join(Faults().__dict__)}")
        setattr(faults, name, float(value))
    emulator = Emulator(
        B1Model(faults=faults),
        host=args.host,
        port=args.port,
        allow_motion=args.allow_motion,
        monitor_only=args.monitor,
        max_speed=args.max_speed,
        loss=args.loss,
        latency_ms=args.latency_ms,
        log=lambda line: print(time.strftime("%H:%M:%S ") + line, flush=True),
    ).start()
    print(f"B1 emulator on udp {args.host}:{emulator.port} (motion {'allowed' if args.allow_motion else 'off'})")
    try:
        while True:
            time.sleep(1.0)
            s = emulator.snapshot()
            print(f"x {s['x']:+.2f} y {s['y']:+.2f} yaw {s['yaw']:+.2f} z {s['z']:.2f} mode {s['mode']}", flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        emulator.stop()


if __name__ == "__main__":
    main()
