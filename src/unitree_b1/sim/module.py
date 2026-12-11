"""B1SimWorld: the simulated B1 as a DimOS module.

It hosts the emulator (the relay's logic over the simulated B1, on UDP like the robot) and the MuJoCo world, and
publishes the head camera and a lidar. B1Connection connects to it exactly as to the real relay, so the simulation
runs the same control path, packets and safety rules as the robot.

The lidar is published in the robot's odometry frame (``world`` for DimOS), as the Go2 does: if odometry drifts
(fault injection), the map drifts the way it would on the robot.
"""

from __future__ import annotations

import json
import math
import threading
import time
from typing import Any

from reactivex.disposable import Disposable

from dimos.core.core import rpc
from dimos.core.module import Module, ModuleConfig
from dimos.core.stream import In, Out
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.msgs.std_msgs.String import String
from dimos.utils.logging_config import setup_logger

from unitree_b1.relay import protocol as p
from unitree_b1.sim import scene
from unitree_b1.sim.emulator import Emulator
from unitree_b1.sim.model import B1Model, Faults, Hand

logger = setup_logger()

WIDTH, HEIGHT = 640, 480
CAMERA_INFO = CameraInfo.from_fov(
    fov_deg=scene.CAMERA_FOVY, width=WIDTH, height=HEIGHT, axis="vertical", frame_id="camera_optical"
)


class B1SimConfig(ModuleConfig):
    host: str = "127.0.0.1"
    port: int = p.DEFAULT_PORT
    allow_motion: bool = True
    max_speed: float = 1.0
    start_x: float = -5.0
    start_y: float = 0.0
    start_yaw: float = 0.0
    camera_hz: float = 12.0
    lidar_hz: float = 10.0
    furniture: bool = True
    person: bool = True
    loss: float = 0.0
    latency_ms: float = 0.0
    faults: dict[str, float] = {}


def world_to_odom(points: Any, truth: dict[str, Any]) -> Any:
    """World points into the robot's odometry frame (equal to world until odometry drifts)."""
    import numpy as np

    tx, ty, tyaw = truth["x"], truth["y"], truth["base_yaw"]
    ox, oy, oyaw = truth["odom"]
    d = oyaw - tyaw
    c, s = math.cos(d), math.sin(d)
    rel = points[:, :2] - np.array([tx, ty])
    out = points.copy()
    out[:, 0] = c * rel[:, 0] - s * rel[:, 1] + ox
    out[:, 1] = s * rel[:, 0] + c * rel[:, 1] + oy
    return out


class B1SimWorld(Module):
    config: B1SimConfig

    sim_command: In[String]  # JSON: faults, the stock remote, the person, teleport

    color_image: Out[Image]
    camera_info: Out[CameraInfo]
    lidar: Out[PointCloud2]
    sim_state: Out[String]  # JSON at 5 Hz: ground truth, person, collisions

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._stop_event = threading.Event()
        self._thread: threading.Thread | None = None
        self._emulator: Emulator | None = None
        self._world: Any = None
        self._ready = threading.Event()

    @rpc
    def start(self) -> None:
        super().start()
        self.register_disposable(Disposable(self.sim_command.subscribe(self._on_command)))
        self._stop_event.clear()
        self._thread = threading.Thread(target=self._run, name="b1-sim", daemon=True)
        self._thread.start()
        if not self._ready.wait(timeout=60.0):
            logger.error("B1 simulation did not start in 60 s")

    @rpc
    def stop(self) -> None:
        self._stop_event.set()
        if self._thread is not None:
            self._thread.join(timeout=3.0)
        if self._emulator is not None:
            self._emulator.stop()
            self._emulator = None
        super().stop()

    # -- commands ---------------------------------------------------------------------------------------------------

    @rpc
    def set_faults(self, faults: dict[str, float]) -> str:
        current = Faults()
        for name, value in faults.items():
            if not hasattr(current, name):
                return f"Unknown fault {name!r}; known: {', '.join(Faults().__dict__)}"
            setattr(current, name, float(value))
        if self._emulator is not None:
            self._emulator.set_faults(current)
        return f"Faults: {current.__dict__ if current.any() else 'none'}"

    @rpc
    def set_remote(self, lx: float = 0.0, ly: float = 0.0, rx: float = 0.0, ry: float = 0.0, buttons: int = 0) -> str:
        """What the hand does with the simulated stock remote."""
        if self._emulator is not None:
            self._emulator.set_hand(Hand(lx=lx, ly=ly, rx=rx, ry=ry, buttons=buttons))
        return "ok"

    @rpc
    def set_monitor(self, on: bool = True) -> str:
        """Monitor only, as the real relay's --monitor: DimOS's commands are not sent, the stock remote drives."""
        if self._emulator is None:
            return "not running"
        core = self._emulator.core
        core.monitor_only = on
        core.allow_motion = self.config.allow_motion and not on
        return f"monitor only {'on' if on else 'off'}"

    def _on_command(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        action = data.get("action")
        if action == "faults":
            logger.info(self.set_faults(data.get("faults", {})))
        elif action == "remote":
            self.set_remote(float(data.get("lx", 0)), float(data.get("ly", 0)), float(data.get("rx", 0)),
                            float(data.get("ry", 0)), int(data.get("buttons", 0)))  # fmt: skip
        elif action == "monitor":
            logger.info(self.set_monitor(bool(data.get("on", True))))
        elif action == "person" and self._world is not None:
            self._world.person.enabled = bool(data.get("enabled", True))

    # -- the loop ---------------------------------------------------------------------------------------------------

    def _run(self) -> None:
        from unitree_b1.sim.world import SimWorld

        cfg = self.config
        try:
            world = SimWorld(WIDTH, HEIGHT, furniture=cfg.furniture)
            world.person.enabled = cfg.person
            faults = Faults(**{k: float(v) for k, v in cfg.faults.items()})
            model = B1Model(x=cfg.start_x, y=cfg.start_y, yaw=cfg.start_yaw, faults=faults, can_move=world.can_move)
            emulator = Emulator(model, host=cfg.host, port=cfg.port, allow_motion=cfg.allow_motion,
                                max_speed=cfg.max_speed, loss=cfg.loss, latency_ms=cfg.latency_ms,
                                rate=250.0).start()  # fmt: skip
        except Exception:
            logger.exception("B1 simulation failed to start")
            self._ready.set()
            return
        self._world, self._emulator = world, emulator
        logger.info("B1 simulation", relay=f"udp {cfg.host}:{emulator.port}", start=(cfg.start_x, cfg.start_y))
        self._ready.set()
        period = 1.0 / 30.0
        next_camera = next_lidar = next_state = time.monotonic()
        last = time.monotonic()
        try:
            while not self._stop_event.is_set():
                now = time.monotonic()
                truth = emulator.snapshot()
                world.update(now - last, truth)
                last = now
                if now >= next_camera:
                    next_camera = now + 1.0 / cfg.camera_hz
                    ts = time.time()
                    frame = world.render_camera()
                    self.color_image.publish(
                        Image.from_numpy(frame, format=ImageFormat.RGB, frame_id="camera_optical", ts=ts)
                    )
                    self.camera_info.publish(CAMERA_INFO.with_ts(ts))
                if now >= next_lidar:
                    next_lidar = now + 1.0 / cfg.lidar_hz
                    points = world_to_odom(world.lidar_scan(), truth)
                    self.lidar.publish(
                        PointCloud2.from_numpy(points.astype("float32"), frame_id="world", timestamp=time.time())
                    )
                if now >= next_state:
                    next_state = now + 0.2
                    person = world.person
                    self.sim_state.publish(String(json.dumps({
                        "truth": {k: truth[k] for k in ("x", "y", "z", "roll", "pitch", "yaw")},
                        "odom": truth["odom"], "blocked": truth["blocked"],
                        "person": {"x": person.x, "y": person.y, "yaw": person.yaw, "moving": person.moving,
                                   "enabled": person.enabled},
                        "faults": {k: v for k, v in emulator.model.faults.__dict__.items() if v},
                        "monitor": emulator.core.monitor_only,
                    })))  # fmt: skip
                delay = period - (time.monotonic() - now)
                if delay > 0:
                    self._stop_event.wait(delay)
        except Exception:
            logger.exception("B1 simulation loop failed")
        finally:
            world.close()
