"""Render the simulated world for a look: top view, a chase view of the B1, the head camera, the lidar and the
occupancy grid, as PNGs in the given folder.

    python tools/render_world.py /tmp/out [x y yaw_degrees]
"""

from __future__ import annotations

import math
import os

os.environ.setdefault("MUJOCO_GL", "egl")
from pathlib import Path
import sys
import time

import mujoco
import numpy as np
from PIL import Image

from unitree_b1.sim.model import B1Model
from unitree_b1.sim.world import SimWorld


def main() -> None:
    out = Path(sys.argv[1])
    out.mkdir(parents=True, exist_ok=True)
    x, y, yaw = (float(v) for v in sys.argv[2:5]) if len(sys.argv) >= 5 else (-5.0, 0.0, 0.0)
    t = time.time()
    world = SimWorld()
    print(f"world built in {time.time() - t:.1f} s: {world.model.ngeom} geoms, grid {world.grid.shape}, "
          f"{world.grid.mean() * 100:.0f} % blocked")  # fmt: skip
    model = B1Model(x=x, y=y, yaw=math.radians(yaw))
    for _ in range(200):
        model.step(0.01)
    sx, sy, sz, roll, pitch, syaw = model.true_pose()
    world.update(0.0, {"x": sx, "y": sy, "z": sz, "roll": roll, "pitch": pitch, "yaw": syaw, "joints": model.joints})
    print("robot can stand there:", world.can_move(sx, sy, syaw))

    t = time.time()
    frame = world.render_camera()
    print(f"camera frame {frame.shape} in {time.time() - t:.2f} s")
    Image.fromarray(frame).save(out / "camera.png")
    t = time.time()
    t = time.time()
    for _ in range(10):
        points = world.lidar_scan()
    print(f"lidar: {len(points)} points, {(time.time() - t) / 10 * 1000:.1f} ms per scan")

    renderer = mujoco.Renderer(world.model, 900, 1260)
    cam = mujoco.MjvCamera()
    for name, lookat, dist, elev, az in (
        ("top", (0, 0, 0), 17.0, -89.9, 90.0),
        ("chase", (sx, sy, 0.4), 3.2, -18, math.degrees(syaw) + 200),
    ):
        cam.lookat[:] = lookat
        cam.distance, cam.elevation, cam.azimuth = dist, elev, az
        Image.fromarray(world.render_view(renderer, cam)).save(out / f"{name}.png")

    # lidar and occupancy, top down
    scale = 60
    img = np.full((int(11 * scale), int(15 * scale), 3), 255, dtype=np.uint8)
    gi, gj = np.nonzero(world.grid)
    gx = world.grid_origin[0] + (gi + 0.5) * 0.05
    gy = world.grid_origin[1] + (gj + 0.5) * 0.05
    for px, py, color in ((gx, gy, (200, 200, 200)), (points[:, 0], points[:, 1], (220, 30, 30))):
        u = ((px + 7.5) * scale).astype(int)
        v = ((5.5 - py) * scale).astype(int)
        ok = (u >= 0) & (u < img.shape[1]) & (v >= 0) & (v < img.shape[0])
        img[v[ok], u[ok]] = color
    Image.fromarray(img).save(out / "lidar_grid.png")
    world.close()


if __name__ == "__main__":
    main()
