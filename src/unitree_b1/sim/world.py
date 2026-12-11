"""The MuJoCo side of the simulation: draws the B1 where B1Model says it is, walks the person, renders the head
camera, casts the lidar, and answers "can the body go there?" from an occupancy grid of the room.

Kinematic only (mj_kinematics): nothing here pushes the robot; collisions are the occupancy grid's job.
"""

from __future__ import annotations

import math
import os
import sys
import threading

if sys.platform.startswith("linux"):
    os.environ.setdefault("MUJOCO_GL", "egl")

import mujoco
import numpy as np

from unitree_b1.sim import scene
from unitree_b1.sim.model import LEGS

BODY_HALF_LENGTH = 0.6  # B1 footprint with the legs, plus a margin
BODY_HALF_WIDTH = 0.3
GRID_RES = 0.05
PERSON_RADIUS = 0.3
PERSON_SPEED = 0.75


def _yaw_quat(yaw: float) -> np.ndarray:
    return np.array([math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)])


def _rpy_quat(roll: float, pitch: float, yaw: float) -> np.ndarray:
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return np.array([cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
                     cr * cp * sy - sr * sp * cy])  # fmt: skip


class Person:
    """Walks PERSON_ROUTE in a loop, waits when the robot is in the way (and after WAIT_S walks round it, past
    its side), pauses now and then."""

    WAIT_S = 4.0

    def __init__(self, route: list[tuple[float, float]], speed: float = PERSON_SPEED) -> None:
        self.route = route
        self.speed = speed
        self.target = 1
        self.x, self.y = route[0]
        self.yaw = 0.0
        self.phase = 0.0
        self.moving = False
        self.pause = 0.0
        self.waited = 0.0
        self.detour: tuple[float, float] | None = None
        self.enabled = True

    def step(self, dt: float, robot_xy: tuple[float, float]) -> None:
        self.moving = False
        if not self.enabled:
            return
        if self.pause > 0:
            self.pause -= dt
            return
        tx, ty = self.detour or self.route[self.target]
        dx, dy = tx - self.x, ty - self.y
        dist = math.hypot(dx, dy)
        if dist < 0.1 and self.detour is not None:
            self.detour = None
            return
        if dist < 0.1:
            self.target = (self.target + 1) % len(self.route)
            if self.target % 3 == 0:
                self.pause = 2.0
            return
        heading = math.atan2(dy, dx)
        dyaw = math.atan2(math.sin(heading - self.yaw), math.cos(heading - self.yaw))
        self.yaw += max(-3.0 * dt, min(3.0 * dt, dyaw))
        ahead = (self.x + 0.8 * math.cos(self.yaw), self.y + 0.8 * math.sin(self.yaw))
        clearance = 0.55 if self.detour is not None else 0.9  # walking round it on purpose: closer is fine
        if math.hypot(ahead[0] - robot_xy[0], ahead[1] - robot_xy[1]) < clearance:
            self.waited += dt  # the robot is in the way: wait, then walk round it
            if self.waited > self.WAIT_S:
                self.waited = 0.0
                self.detour = self._side_of(robot_xy)
            return
        self.waited = 0.0
        if abs(dyaw) < 0.6:
            step = min(dist, self.speed * dt)
            self.x += step * math.cos(self.yaw)
            self.y += step * math.sin(self.yaw)
            self.phase += 2 * math.pi * 0.9 * dt
            self.moving = True

    def _side_of(self, robot_xy: tuple[float, float]) -> tuple[float, float]:
        """A point 1.5 m beside the robot, across the way to it, on the side nearer where the person is going."""
        rx, ry = robot_xy
        ax, ay = rx - self.x, ry - self.y
        norm = math.hypot(ax, ay) or 1.0
        px, py = -ay / norm * 1.5, ax / norm * 1.5
        tx, ty = self.route[self.target]
        sides = [(rx + px, ry + py), (rx - px, ry - py)]
        return min(sides, key=lambda p: math.hypot(p[0] - tx, p[1] - ty))


class SimWorld:
    def __init__(self, width: int = 640, height: int = 480, furniture: bool = True) -> None:
        self.model = mujoco.MjModel.from_xml_string(scene.build_xml(with_furniture=furniture))
        self.data = mujoco.MjData(self.model)
        self.width, self.height = width, height
        m = self.model

        def joint_qpos(name: str) -> int:
            return int(m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, name)])

        self._b1_root = joint_qpos("b1_root")
        self._b1_joints = [joint_qpos(f"{leg}_{part}_joint") for leg in LEGS for part in ("hip", "thigh", "calf")]
        self._person_root = joint_qpos("person_root")
        self._person_joints = {name: joint_qpos(f"person_{name}") for name in
                               ("l_hip", "r_hip", "l_knee", "r_knee", "l_shoulder", "r_shoulder")}  # fmt: skip
        self.camera_id = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_CAMERA, "head_camera")
        self.lidar_site = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, "lidar_site")
        self.person_body = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "person")
        self.person = Person(scene.PERSON_ROUTE)
        self._lock = threading.Lock()
        self._renderer: mujoco.Renderer | None = None
        self._lidar_dirs = self._mid360_directions()
        # the occupancy grid is the room alone: robot and person out of the way while it is computed
        self.set_robot(100.0, 100.0, 0.58, 0.0, 0.0, 0.0, [0.0, 0.7, -1.4] * 4)
        self.data.qpos[self._person_root : self._person_root + 3] = (100.0, 100.0, 0.0)
        mujoco.mj_kinematics(m, self.data)
        self.grid, self.grid_origin = self._occupancy()
        self.set_robot(-5.0, 0.0, 0.58, 0.0, 0.0, 0.0, [0.0, 0.7, -1.4] * 4)
        self._write_person()
        mujoco.mj_kinematics(m, self.data)

    # -- state ------------------------------------------------------------------------------------------------------

    def set_robot(
        self, x: float, y: float, z: float, roll: float, pitch: float, yaw: float, joints: list[float]
    ) -> None:
        q = self.data.qpos
        q[self._b1_root : self._b1_root + 3] = (x, y, z)
        q[self._b1_root + 3 : self._b1_root + 7] = _rpy_quat(roll, pitch, yaw)
        for adr, value in zip(self._b1_joints, joints, strict=False):
            q[adr] = value

    def _write_person(self) -> None:
        p, q = self.person, self.data.qpos
        q[self._person_root : self._person_root + 3] = (p.x, p.y, 0.0)
        q[self._person_root + 3 : self._person_root + 7] = _yaw_quat(p.yaw)
        # standing still is a relaxed mid stride stance, not a stiff pose: it reads better as a person
        phase, amplitude = (p.phase, 0.45) if p.moving else (1.0, 0.22)
        swing = amplitude * math.sin(phase)
        bend = 0.5 * max(0.0, math.sin(phase + math.pi / 2))
        bend_other = 0.5 * max(0.0, -math.sin(phase + math.pi / 2))
        j = self._person_joints
        q[j["l_hip"]], q[j["r_hip"]] = -swing, swing
        q[j["l_knee"]], q[j["r_knee"]] = bend, bend_other
        q[j["l_shoulder"]], q[j["r_shoulder"]] = swing * 0.8, -swing * 0.8

    def update(self, dt: float, robot: dict) -> None:  # type: ignore[type-arg]
        """Move the person and draw the robot at the given ground truth snapshot (Emulator.snapshot())."""
        with self._lock:
            self.person.step(dt, (robot["x"], robot["y"]))
            self._write_person()
            self.set_robot(robot["x"], robot["y"], robot["z"], robot["roll"], robot["pitch"], robot["yaw"],
                           robot["joints"])  # fmt: skip
            mujoco.mj_kinematics(self.model, self.data)
            mujoco.mj_camlight(self.model, self.data)

    # -- sensors ----------------------------------------------------------------------------------------------------

    def render_camera(self) -> np.ndarray:
        """RGB, height x width x 3, from the head camera. Call from one thread only (the GL context lives there)."""
        if self._renderer is None:
            self._renderer = mujoco.Renderer(self.model, self.height, self.width)
        with self._lock:
            self._renderer.update_scene(self.data, camera=self.camera_id)
        return self._renderer.render().copy()

    def render_view(self, renderer: mujoco.Renderer, camera: mujoco.MjvCamera) -> np.ndarray:
        with self._lock:
            renderer.update_scene(self.data, camera=camera)
        return renderer.render().copy()

    @staticmethod
    def _mid360_directions(azimuths: int = 360, elevations: int = 20) -> np.ndarray:
        """A Livox Mid-360-like pattern: 360 degrees around, -7 to +52 degrees up (local frame)."""
        az = np.linspace(-math.pi, math.pi, azimuths, endpoint=False)
        el = np.radians(np.linspace(-7.0, 52.0, elevations))
        a, e = np.meshgrid(az, el)
        return np.stack([np.cos(e) * np.cos(a), np.cos(e) * np.sin(a), np.sin(e)], axis=-1).reshape(-1, 3)

    def lidar_scan(self, max_range: float = 12.0, noise: float = 0.01) -> np.ndarray:
        """World-frame points (N x 3) seen by the lidar on the robot's back."""
        with self._lock:
            origin = self.data.site_xpos[self.lidar_site].copy()
            rot = self.data.site_xmat[self.lidar_site].reshape(3, 3).copy()
            # random rotation about z each scan so the map fills in, like the Mid-360's non repeating pattern
            jitter = np.random.uniform(0, 2 * math.pi / 360)
            c, s = math.cos(jitter), math.sin(jitter)
            rz = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
            dirs = (self._lidar_dirs @ rz.T) @ rot.T
            n = len(dirs)
            geomid = np.zeros(n, dtype=np.int32)
            dist = np.zeros(n, dtype=np.float64)
            geomgroup = np.array([1, 0, 0, 0, 0, 0], dtype=np.uint8)  # group 0 only: room, furniture, person
            mujoco.mj_multiRay(self.model, self.data, origin, dirs.reshape(-1), geomgroup, 1, -1, geomid, dist,
                               None, n, max_range)  # fmt: skip
        hit = (geomid >= 0) & (dist > 0.1) & (dist < max_range)
        d = dist[hit] + np.random.normal(0.0, noise, hit.sum())
        return origin + dirs[hit] * d[:, None]

    # -- occupancy --------------------------------------------------------------------------------------------------

    def _occupancy(self) -> tuple[np.ndarray, tuple[float, float]]:
        """Cells with anything higher than 5 cm (seen from above): walls, furniture, table tops the B1 cannot pass under."""
        x0, y0 = -scene.ROOM_X / 2 - 0.5, -scene.ROOM_Y / 2 - 0.5
        nx = int((scene.ROOM_X + 1.0) / GRID_RES)
        ny = int((scene.ROOM_Y + 1.0) / GRID_RES)
        grid = np.zeros((nx, ny), dtype=bool)
        geomgroup = np.array([1, 0, 0, 0, 0, 0], dtype=np.uint8)
        floor = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_GEOM, "floor")
        geomid = np.zeros(1, dtype=np.int32)
        down = np.array([0.0, 0.0, -1.0])
        for i in range(nx):
            for j in range(ny):
                pnt = np.array([x0 + (i + 0.5) * GRID_RES, y0 + (j + 0.5) * GRID_RES, 3.0])
                d = mujoco.mj_ray(self.model, self.data, pnt, down, geomgroup, 1, -1, geomid)
                grid[i, j] = d >= 0 and 3.0 - d > 0.05 and geomid[0] != floor
        return grid, (x0, y0)

    def blocked(self, x: float, y: float) -> bool:
        i = int((x - self.grid_origin[0]) / GRID_RES)
        j = int((y - self.grid_origin[1]) / GRID_RES)
        if i < 0 or j < 0 or i >= self.grid.shape[0] or j >= self.grid.shape[1]:
            return True
        return bool(self.grid[i, j])

    def can_move(self, x: float, y: float, yaw: float) -> bool:
        """False when the B1's footprint at (x, y, yaw) overlaps furniture, a wall or the person."""
        c, s = math.cos(yaw), math.sin(yaw)
        for u in np.linspace(-BODY_HALF_LENGTH, BODY_HALF_LENGTH, 9):
            for v in (-BODY_HALF_WIDTH, 0.0, BODY_HALF_WIDTH):
                if self.blocked(x + u * c - v * s, y + u * s + v * c):
                    return False
        p = self.person
        dx, dy = p.x - x, p.y - y
        lu, lv = dx * c + dy * s, -dx * s + dy * c
        if abs(lu) < BODY_HALF_LENGTH + PERSON_RADIUS and abs(lv) < BODY_HALF_WIDTH + PERSON_RADIUS:
            return False
        return True

    def close(self) -> None:
        if self._renderer is not None:
            try:
                self._renderer.close()
            except Exception:
                pass
            self._renderer = None
