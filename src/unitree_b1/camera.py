"""UrlCamera: any video source OpenCV can open (an RTSP / HTTP / UDP stream, a GStreamer pipeline, a device
index) as a DimOS camera.

The B1's head cameras are wired to its own computers (Unitree's camera SDK runs there), not to the laptop: to see
them in DimOS, stream one from the robot (for example with GStreamer over UDP) and give that URL here. Until a
stream is set up, the real blueprints run without a camera and perception simply waits.
"""

from __future__ import annotations

import threading
import time
from typing import Any

from dimos.core.core import rpc
from dimos.core.module import Module, ModuleConfig
from dimos.core.stream import Out
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat
from dimos.utils.logging_config import setup_logger

logger = setup_logger()


class UrlCameraConfig(ModuleConfig):
    camera_url: str = ""  # empty: no camera
    camera_info: CameraInfo | None = None
    fps: float = 15.0
    width: int = 640


class UrlCamera(Module):
    config: UrlCameraConfig

    color_image: Out[Image]
    camera_info: Out[CameraInfo]

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._stop_event = threading.Event()
        self._thread: threading.Thread | None = None

    @rpc
    def start(self) -> None:
        super().start()
        if not self.config.camera_url:
            logger.info("UrlCamera: no camera_url set, no camera")
            return
        self._thread = threading.Thread(target=self._worker, name="url-camera", daemon=True)
        self._thread.start()

    @rpc
    def stop(self) -> None:
        self._stop_event.set()
        if self._thread is not None:
            self._thread.join(timeout=3.0)
        super().stop()

    def _worker(self) -> None:
        import cv2

        url: Any = int(self.config.camera_url) if self.config.camera_url.isdigit() else self.config.camera_url
        while not self._stop_event.is_set():
            cap = cv2.VideoCapture(url)
            if not cap.isOpened():
                logger.warning("UrlCamera: cannot open the stream, retrying", url=self.config.camera_url)
                self._stop_event.wait(3.0)
                continue
            period = 1.0 / self.config.fps
            last = 0.0
            while not self._stop_event.is_set():
                ok, frame = cap.read()
                if not ok:
                    break
                now = time.monotonic()
                if now - last < period:
                    continue
                last = now
                h, w = frame.shape[:2]
                if w > self.config.width:
                    frame = cv2.resize(frame, (self.config.width, int(h * self.config.width / w)))
                ts = time.time()
                self.color_image.publish(
                    Image.from_numpy(frame, format=ImageFormat.BGR, frame_id="camera_optical", ts=ts)
                )
                if self.config.camera_info is not None:
                    self.camera_info.publish(self.config.camera_info.with_ts(ts))
            cap.release()
