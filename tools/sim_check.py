"""End to end check of a running B1 blueprint: drive it like the keyboard does, read back odometry, status, lidar,
camera, map and detections. Run it on the same zenoh bus as the blueprint.

    python tools/sim_check.py --scout 224.0.0.231:7491 --domain b1-sim [--steps drive,dance,lie,map,detect,follow]
"""

from __future__ import annotations

import argparse
import json
import math
import threading
import time
from typing import Any

from dimos.core.global_config import global_config


class Bus:
    def __init__(self) -> None:
        from dimos.core.transport_factory import make_transport

        self.make = make_transport
        self.latest: dict[str, Any] = {}
        self.counts: dict[str, int] = {}
        self.first: dict[str, float] = {}
        self.lock = threading.Lock()
        self.transports: list[Any] = []

    def watch(self, topic: str, msg_type: type) -> None:
        t = self.make(topic, msg_type)
        t.__enter__()

        def on(msg: Any) -> None:
            with self.lock:
                self.latest[topic] = msg
                self.counts[topic] = self.counts.get(topic, 0) + 1
                self.first.setdefault(topic, time.monotonic())

        t.subscribe(on)
        self.transports.append(t)

    def publisher(self, topic: str, msg_type: type) -> Any:
        t = self.make(topic, msg_type)
        t.__enter__()
        self.transports.append(t)
        return t

    def rate(self, topic: str) -> float:
        with self.lock:
            n, t0 = self.counts.get(topic, 0), self.first.get(topic)
        return 0.0 if not t0 or n < 2 else (n - 1) / max(1e-3, time.monotonic() - t0)

    def get(self, topic: str) -> Any:
        with self.lock:
            return self.latest.get(topic)


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--scout", default="224.0.0.231:7491")
    parser.add_argument("--domain", default="b1-sim")
    parser.add_argument("--steps", default="drive,dance,lie")
    args = parser.parse_args()
    global_config.update(zenoh_scout_addr=args.scout, zenoh_domain=args.domain)

    from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
    from dimos.msgs.geometry_msgs.Twist import Twist
    from dimos.msgs.geometry_msgs.Vector3 import Vector3
    from dimos.msgs.sensor_msgs.Image import Image
    from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
    from dimos.msgs.std_msgs.String import String

    bus = Bus()
    for topic, msg_type in (("/odom", PoseStamped), ("/b1_status", String), ("/lidar", PointCloud2),
                            ("/color_image", Image), ("/global_map", PointCloud2), ("/b1_detections", String),
                            ("/sim_state", String), ("/b1_follow", String), ("/cmd_vel", Twist)):  # fmt: skip
        bus.watch(topic, msg_type)
    tele = bus.publisher("/tele_cmd_vel", Twist)
    command = bus.publisher("/b1_command", String)
    bus.publisher("/sim_command", String)  # declared early: its first message is not lost

    def status() -> dict[str, Any]:
        msg = bus.get("/b1_status")
        return json.loads(msg.data) if msg is not None else {}

    def pose() -> tuple[float, float, float]:
        o = bus.get("/odom")
        if o is None:
            return math.nan, math.nan, math.nan
        return o.position.x, o.position.y, o.orientation.to_euler().yaw

    def drive(vx: float, vy: float, wz: float, seconds: float) -> None:
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            tele.broadcast(None, Twist(Vector3(vx, vy, 0.0), Vector3(0.0, 0.0, wz)))
            time.sleep(0.05)

    def send(action: dict[str, Any]) -> None:
        command.broadcast(None, String(json.dumps(action)))

    deadline = time.monotonic() + 30
    while not status().get("connected") and time.monotonic() < deadline:
        time.sleep(0.2)
    time.sleep(6.0)
    s = status()
    print(f"connected={s.get('connected')} simulated={s.get('simulated')} mode={s.get('mode')} soc={s.get('soc')} "
          f"rtt={s.get('rtt_ms')} relay={s.get('relay')}")  # fmt: skip
    print(
        "rates Hz: "
        + ", ".join(f"{t} {bus.rate(t):.1f}" for t in ("/odom", "/b1_status", "/lidar", "/color_image", "/sim_state"))
    )
    lidar = bus.get("/lidar")
    if lidar is not None:
        print(f"lidar points: {len(lidar.as_numpy()) if hasattr(lidar, 'as_numpy') else '?'}")
    img = bus.get("/color_image")
    if img is not None:
        print(f"camera: {img.data.shape}")

    steps = args.steps.split(",")
    if "drive" in steps:
        x0, y0, yaw0 = pose()
        drive(0.5, 0.0, 0.0, 3.0)
        time.sleep(0.6)
        x1, y1, yaw1 = pose()
        print(f"drive forward 0.5 m/s 3 s: dx={x1 - x0:+.2f} dy={y1 - y0:+.2f} (expect about +1.3, 0)")
        drive(0.0, 0.0, 0.5, 2.0)
        time.sleep(0.6)
        x2, y2, yaw2 = pose()
        print(f"turn left 0.5 rad/s 2 s: dyaw={math.degrees(yaw2 - yaw1):+.0f} deg (expect about +45)")
        drive(0.0, -0.2, 0.0, 2.0)
        time.sleep(0.6)
        x3, y3, _ = pose()
        side = -(x3 - x2) * math.sin(yaw2) + (y3 - y2) * math.cos(yaw2)
        print(f"sideways right 0.2 m/s 2 s: lateral={side:+.2f} m (expect about -0.35)")
        # deadman: one command then silence
        tele.broadcast(None, Twist(Vector3(0.5, 0.0, 0.0), Vector3(0.0, 0.0, 0.0)))
        xa, ya, _ = pose()
        time.sleep(2.0)
        xb, yb, _ = pose()
        print(
            f"deadman: one 0.5 m/s command then silence moved {math.hypot(xb - xa, yb - ya):.2f} m in 2 s (expect < 0.25)"
        )
    if "dance" in steps:
        send({"action": "dance", "name": "wiggle"})
        time.sleep(1.5)
        s = status()
        print(
            f"dance: dance={s.get('dance')} sent={s.get('sent', {}).get('mode')} rpy={[round(v, 2) for v in s.get('rpy', [])]}"
        )
        time.sleep(6.0)
        print(f"after dance: dance={status().get('dance')}")
    if "lie" in steps:
        send({"action": "lie_down"})
        time.sleep(3.0)
        s = status()
        print(f"lie down: mode={s.get('mode')} height={s.get('body_height', 0):.2f} lying={s.get('lying')}")
        x0, y0, _ = pose()
        drive(0.5, 0.0, 0.0, 1.5)
        x1, y1, _ = pose()
        print(f"drive while lying moved {math.hypot(x1 - x0, y1 - y0):.2f} m (expect 0)")
        send({"action": "stand_up"})
        time.sleep(3.0)
        s = status()
        print(f"stand up: mode={s.get('mode')} height={s.get('body_height', 0):.2f} lying={s.get('lying')}")
    if "map" in steps:
        drive(0.0, 0.0, 0.5, 6.0)
        time.sleep(3.0)
        m = bus.get("/global_map")
        print(f"global map: {'none' if m is None else len(m.as_numpy())} points, rate {bus.rate('/global_map'):.1f} Hz")
    if "detect" in steps:
        time.sleep(3.0)
        d = bus.get("/b1_detections")
        if d is None:
            print("detections: none")
        else:
            data = json.loads(d.data)
            print(
                f"detections ({data.get('infer_ms')} ms): "
                + ", ".join(f"{o['label']} {o['conf']:.2f}" for o in data["objects"])
            )
    if "follow" in steps:
        print(
            "follow: rpc through the app later; checking that people are seen:",
            [o["label"] for o in json.loads(bus.get("/b1_detections").data)["objects"]]
            if bus.get("/b1_detections")
            else None,
        )
    for t in bus.transports:
        try:
            t.__exit__(None, None, None)
        except Exception:
            pass


if __name__ == "__main__":
    main()
