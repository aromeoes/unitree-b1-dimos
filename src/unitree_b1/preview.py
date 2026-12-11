"""B1Preview: the head camera as JPEG for the app.

A raw 640 x 480 frame is 0.9 MB; Desktop's zenoh gateway hands topics to the page as they are, so the page draws
`color_image_jpeg` (sensor_msgs.CompressedImage, about 40 KB) instead. The raw stream stays for perception.
"""

from __future__ import annotations

import time
from typing import Any

from reactivex.disposable import Disposable

from dimos.core.core import rpc
from dimos.core.module import Module, ModuleConfig
from dimos.core.stream import In, Out
from dimos.msgs.sensor_msgs.CompressedImage import CompressedImage
from dimos.msgs.sensor_msgs.Image import Image


class B1PreviewConfig(ModuleConfig):
    max_hz: float = 12.0
    quality: int = 70


class B1Preview(Module):
    config: B1PreviewConfig

    color_image: In[Image]
    color_image_jpeg: Out[CompressedImage]

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._last = 0.0

    @rpc
    def start(self) -> None:
        super().start()
        self.register_disposable(Disposable(self.color_image.subscribe(self._on_image)))

    def _on_image(self, image: Image) -> None:
        now = time.monotonic()
        if now - self._last < 1.0 / self.config.max_hz:
            return
        self._last = now
        self.color_image_jpeg.publish(CompressedImage.from_image(image, "jpeg", quality=self.config.quality))
