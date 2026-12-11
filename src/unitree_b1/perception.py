"""Object detection and person following for the B1, local and key-free.

B1Perception runs a YOLO detector (Ultralytics, COCO classes) on the head camera a few times a second, on CUDA, the
Mac's GPU (MPS) or the CPU, tracks the boxes between frames, and publishes them as JSON for the app, the follower
and the agent ("what do you see?").

B1PersonFollow follows a person with the camera alone (visual servoing): it turns to keep the person centred and
walks to hold a distance estimated from the box height. It publishes on nav_cmd_vel, so MovementManager gives the
keyboard priority, and it stops when the keyboard or a stop takes over. It does not avoid obstacles: keep it slow.
"""

from __future__ import annotations

import json
import math
import threading
import time
from typing import Any

from reactivex.disposable import Disposable

from dimos.agents.annotation import skill
from dimos.core.core import rpc
from dimos.core.module import Module, ModuleConfig
from dimos.core.stream import In, Out
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.raw.std_msgs.Bool import Bool
from dimos.msgs.sensor_msgs.Image import Image
from dimos.msgs.std_msgs.String import String
from dimos.utils.logging_config import setup_logger

logger = setup_logger()

PERSON_HEIGHT = 1.7  # m, for the distance estimate


def pick_device() -> str:
    try:
        import torch

        if torch.cuda.is_available():
            return "cuda"
        if getattr(torch.backends, "mps", None) is not None and torch.backends.mps.is_available():
            return "mps"
    except Exception:
        pass
    return "cpu"


def _iou(a: list[float], b: list[float]) -> float:
    x0, y0 = max(a[0], b[0]), max(a[1], b[1])
    x1, y1 = min(a[2], b[2]), min(a[3], b[3])
    inter = max(0.0, x1 - x0) * max(0.0, y1 - y0)
    union = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter
    return inter / union if union > 0 else 0.0


class Tracker:
    """Greedy IoU matching that keeps ids across frames and holds a track for a few missed frames."""

    def __init__(self, max_missed: int = 4, min_iou: float = 0.25) -> None:
        self.tracks: dict[int, dict[str, Any]] = {}
        self.next_id = 1
        self.max_missed = max_missed
        self.min_iou = min_iou

    def update(self, detections: list[dict[str, Any]]) -> list[dict[str, Any]]:
        unmatched = set(self.tracks)
        for det in sorted(detections, key=lambda d: -d["conf"]):
            best, best_iou = None, self.min_iou
            for tid in unmatched:
                track = self.tracks[tid]
                if track["label"] != det["label"]:
                    continue
                iou = _iou(track["box"], det["box"])
                if iou > best_iou:
                    best, best_iou = tid, iou
            if best is None:
                best = self.next_id
                self.next_id += 1
            else:
                unmatched.discard(best)
            det["id"] = best
            det["missed"] = 0
            self.tracks[best] = det
        for tid in list(unmatched):
            self.tracks[tid]["missed"] += 1
            if self.tracks[tid]["missed"] > self.max_missed:
                del self.tracks[tid]
        return [t for t in self.tracks.values()]


COLOURS = {
    "red": (200, 40, 40), "blue": (40, 60, 180), "green": (40, 150, 60), "yellow": (220, 200, 40),
    "black": (25, 25, 25), "white": (230, 230, 230), "grey": (128, 128, 128), "gray": (128, 128, 128),
    "orange": (230, 120, 30), "purple": (120, 50, 150), "pink": (230, 120, 170), "brown": (110, 70, 40),
}  # fmt: skip


def shirt_colour(rgb: Any, box: list[float]) -> tuple[float, float, float]:
    """Mean colour of the upper body (the second fifth of the box from the top)."""
    import numpy as np

    h, w = rgb.shape[:2]
    x0, y0, x1, y1 = box
    ys = int((y0 + (y1 - y0) * 0.2) * h), int((y0 + (y1 - y0) * 0.4) * h)
    xs = int((x0 + (x1 - x0) * 0.3) * w), int((x0 + (x1 - x0) * 0.7) * w)
    patch = rgb[max(0, ys[0]) : max(ys[0] + 1, ys[1]), max(0, xs[0]) : max(xs[0] + 1, xs[1])]
    mean = np.asarray(patch).reshape(-1, 3).mean(axis=0) if patch.size else np.zeros(3)
    return float(mean[0]), float(mean[1]), float(mean[2])


def colour_match(description: str, rgb: tuple[float, float, float]) -> float:
    """0..1: how well a colour named in the description matches; 0.5 when it names none."""
    words = [w for w in description.lower().replace(",", " ").split() if w in COLOURS]
    if not words:
        return 0.5
    best = min(math.dist(rgb, COLOURS[w]) for w in words)
    return max(0.0, 1.0 - best / 250.0)


class B1PerceptionConfig(ModuleConfig):
    model: str = "yolo11s.pt"
    rate: float = 5.0
    conf: float = 0.35
    device: str | None = None


class B1Perception(Module):
    config: B1PerceptionConfig

    color_image: In[Image]
    b1_detections: Out[
        String
    ]  # JSON: {"ts", "objects": [{"id", "label", "conf", "box": [x0, y0, x1, y1] 0..1, "rgb"}]}

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._image: Image | None = None
        self._lock = threading.Lock()
        self._stop_event = threading.Event()
        self._thread: threading.Thread | None = None
        self._tracker = Tracker()
        self._latest: list[dict[str, Any]] = []
        self._fps = 0.0

    @rpc
    def start(self) -> None:
        super().start()
        self.register_disposable(Disposable(self.color_image.subscribe(self._on_image)))
        self._stop_event.clear()
        self._thread = threading.Thread(target=self._worker, name="b1-perception", daemon=True)
        self._thread.start()

    @rpc
    def stop(self) -> None:
        self._stop_event.set()
        if self._thread is not None:
            self._thread.join(timeout=3.0)
        super().stop()

    def _on_image(self, image: Image) -> None:
        with self._lock:
            self._image = image

    def _worker(self) -> None:
        from ultralytics import YOLO

        from dimos.perception.detection.detectors.ultralytics_utils import checkpoint_path

        device = self.config.device or pick_device()
        model = YOLO(str(checkpoint_path(self.config.model)), task="detect")
        logger.info("B1 perception", model=self.config.model, device=device)
        period = 1.0 / self.config.rate
        while not self._stop_event.is_set():
            started = time.monotonic()
            with self._lock:
                image, self._image = self._image, None
            if image is None:
                self._stop_event.wait(0.02)
                continue
            try:
                rgb = image.to_rgb().data
                h, w = rgb.shape[:2]
                result = model.predict(image.to_opencv(), conf=self.config.conf, device=device, verbose=False)[0]
                detections = []
                for box, cls, conf in zip(result.boxes.xyxy.tolist(), result.boxes.cls.tolist(),
                                          result.boxes.conf.tolist(), strict=True):  # fmt: skip
                    norm = [box[0] / w, box[1] / h, box[2] / w, box[3] / h]
                    det: dict[str, Any] = {"label": result.names[int(cls)], "conf": round(float(conf), 3), "box": norm}
                    if det["label"] == "person":
                        det["rgb"] = [round(v) for v in shirt_colour(rgb, norm)]
                    detections.append(det)
                tracks = self._tracker.update(detections)
                elapsed = time.monotonic() - started
                self._fps = 0.8 * self._fps + 0.2 * (1.0 / max(elapsed, 1e-3))
                objects = [{k: v for k, v in t.items()} for t in tracks]
                with self._lock:
                    self._latest = objects
                self.b1_detections.publish(String(json.dumps({"ts": image.ts, "objects": objects,
                                                              "infer_ms": round(elapsed * 1000)})))  # fmt: skip
            except Exception:
                logger.exception("B1 perception failed on a frame")
            self._stop_event.wait(max(0.0, period - (time.monotonic() - started)))

    @rpc
    def objects(self) -> list[dict[str, Any]]:
        with self._lock:
            return list(self._latest)

    @skill
    def what_do_you_see(self) -> str:
        """List the objects the B1's camera detects right now (object detector, COCO classes), left to right."""
        objects = [o for o in self.objects() if o.get("missed", 0) == 0]
        if not objects:
            return "I don't detect any known object in the camera right now."
        objects.sort(key=lambda o: (o["box"][0] + o["box"][2]) / 2)
        parts = []
        for o in objects:
            cx = (o["box"][0] + o["box"][2]) / 2
            where = "left" if cx < 0.38 else "right" if cx > 0.62 else "ahead"
            parts.append(f"{o['label']} ({where}, {o['conf']:.0%})")
        return "I see: " + ", ".join(parts) + "."


class B1PersonFollowConfig(ModuleConfig):
    distance: float = 2.5  # m to keep
    max_speed: float = 0.5
    max_yaw_speed: float = 0.6
    camera_vfov_deg: float = 78.0
    lost_timeout: float = 1.5
    search_timeout: float = 6.0


RECENT_S = 2.5  # how long ago a person may have been seen for follow() to take them


class B1PersonFollow(Module):
    config: B1PersonFollowConfig

    b1_detections: In[String]
    b1_command: In[String]  # from the app: {"action": "follow", "description": ...} / {"action": "stop_follow"}
    stop_movement: In[Bool]
    nav_cmd_vel: Out[Twist]
    b1_follow: Out[String]  # JSON status for the app

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._lock = threading.Lock()
        self._active = False
        self._description = ""
        self._target: int | None = None
        self._last_seen = 0.0
        self._last_cx = 0.5
        self._objects: list[dict[str, Any]] = []
        self._recent: tuple[float, list[dict[str, Any]]] | None = None  # the last frame that showed a person
        self._stop_event = threading.Event()
        self._thread: threading.Thread | None = None
        self._state = "idle"

    @rpc
    def start(self) -> None:
        super().start()
        self.register_disposable(Disposable(self.b1_detections.subscribe(self._on_detections)))
        self.register_disposable(Disposable(self.stop_movement.subscribe(lambda _: self.stop_following())))
        self.register_disposable(Disposable(self.b1_command.subscribe(self._on_command)))
        self._thread = threading.Thread(target=self._worker, name="b1-follow", daemon=True)
        self._thread.start()

    @rpc
    def stop(self) -> None:
        self._stop_event.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
        super().stop()

    def _on_command(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        action = data.get("action")
        if action == "follow":
            target = data.get("target")
            if target is not None:
                with self._lock:
                    chosen = next((o for o in self._objects if o.get("id") == target), None)
                    if chosen is not None:
                        self._target, self._description, self._active = int(target), "", True
                        self._last_seen, self._state = time.monotonic(), "following"
                        self._last_cx = (chosen["box"][0] + chosen["box"][2]) / 2
                        return
            logger.info(self.follow(str(data.get("description", ""))))
        elif action in ("stop_follow", "estop"):
            self.stop_following()

    def _on_detections(self, msg: String) -> None:
        try:
            objects = json.loads(msg.data).get("objects", [])
        except ValueError:
            return
        with self._lock:
            self._objects = [o for o in objects if o.get("label") == "person"]
            fresh = [o for o in self._objects if o.get("missed", 0) == 0]
            if fresh:
                self._recent = (time.monotonic(), fresh)

    def _choose(self, people: list[dict[str, Any]]) -> dict[str, Any] | None:
        fresh = [o for o in people if o.get("missed", 0) == 0]
        if not fresh:
            return None

        def score(o: dict[str, Any]) -> float:
            size = o["box"][3] - o["box"][1]
            centre = 1.0 - abs((o["box"][0] + o["box"][2]) / 2 - 0.5)
            colour = colour_match(self._description, tuple(o.get("rgb", (0, 0, 0))))  # type: ignore[arg-type]
            return size + 0.3 * centre + 2.0 * (colour - 0.5) + 0.5 * o["conf"]

        return max(fresh, key=score)

    @rpc
    def follow(self, description: str = "") -> str:
        with self._lock:
            target = self._choose(self._objects)
            # a person who just left the picture (the agent takes a moment to answer): start from the last sighting
            if target is None and self._recent is not None and time.monotonic() - self._recent[0] < RECENT_S:
                target = self._choose(self._recent[1])
            if target is None:
                return "I don't see a person right now. Turn the robot towards them and ask again."
            self._target = target["id"]
            self._last_cx = (target["box"][0] + target["box"][2]) / 2  # where to look if they are out of view
            self._description = description
            self._active = True
            self._last_seen = time.monotonic()
            self._state = "following"
        logger.info("B1 follow", target=self._target, description=description)
        return f"Following the person (track {self._target}). Say stop to end."

    @rpc
    def stop_following(self) -> str:
        with self._lock:
            was = self._active
            self._active = False
            self._target = None
            self._state = "idle"
        if was:
            self.nav_cmd_vel.publish(Twist(Vector3(0.0, 0.0, 0.0), Vector3(0.0, 0.0, 0.0)))
        return "Stopped following."

    @skill
    def follow_person(self, description: str = "") -> str:
        """Follow a person with the B1, keeping about 2.5 m away. It picks the person most in view; a colour in the
        description ("the person in the red shirt") helps choose. Non blocking: it keeps following until
        stop_following is called, the keyboard takes over, or the person is lost for several seconds.

        Args:
            description: optional, e.g. "person in the red shirt"
        """
        return self.follow(description)

    @skill
    def stop_following_person(self) -> str:
        """Stop following the person."""
        return self.stop_following()

    def _command(self, now: float) -> tuple[float, float] | None:
        cfg = self.config
        with self._lock:
            if not self._active:
                return None
            people = self._objects
            target = next((o for o in people if o.get("id") == self._target and o.get("missed", 0) == 0), None)
            if target is None:
                # the tracker may have given the person a new id: take the best candidate near the last position
                near = [o for o in people if o.get("missed", 0) == 0
                        and abs((o["box"][0] + o["box"][2]) / 2 - self._last_cx) < 0.25]  # fmt: skip
                target = self._choose(near) if near else None
                if target is not None:
                    self._target = target["id"]
            if target is not None:
                self._last_seen = now
                self._last_cx = (target["box"][0] + target["box"][2]) / 2
                self._state = "following"
            else:
                lost = now - self._last_seen
                if lost > cfg.search_timeout:
                    self._active = False
                    self._state = "lost"
                    return 0.0, 0.0
                if lost > cfg.lost_timeout:
                    self._state = "searching"
                    return 0.0, (0.35 if self._last_cx < 0.5 else -0.35)
                return 0.0, 0.0
        x0, y0, x1, y1 = target["box"]
        cx = (x0 + x1) / 2
        wz = max(-cfg.max_yaw_speed, min(cfg.max_yaw_speed, -1.8 * (cx - 0.5)))
        cut = y0 < 0.02 or y1 > 0.98  # head or feet out of the frame: close
        height = max(1e-3, y1 - y0)
        distance = PERSON_HEIGHT / (height * 2 * math.tan(math.radians(cfg.camera_vfov_deg) / 2))
        if cut:
            distance = min(distance, cfg.distance - 0.3)
        error = distance - cfg.distance
        vx = 0.0 if error < 0.2 else min(cfg.max_speed, 0.6 * error)
        if abs(cx - 0.5) > 0.3:
            vx *= 0.3  # turn first
        return vx, wz

    def _worker(self) -> None:
        last_status = 0.0
        was_active = False
        while not self._stop_event.is_set():
            now = time.monotonic()
            command = self._command(now)
            if command is not None:
                vx, wz = command
                self.nav_cmd_vel.publish(Twist(Vector3(vx, 0.0, 0.0), Vector3(0.0, 0.0, wz)))
                was_active = True
            elif was_active:
                was_active = False
            if now - last_status > 0.2:
                last_status = now
                with self._lock:
                    status = {"state": self._state, "target": self._target, "description": self._description}
                self.b1_follow.publish(String(json.dumps(status)))
            self._stop_event.wait(0.1)
