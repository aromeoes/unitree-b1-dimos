"""A simulated Unitree B1 at the level DimOS sees it: high level modes, velocities, body pose, odometry, IMU, battery,
motor temperatures, the stock remote. No physics: the body follows the command with the B1's limits, a first order
lag and acceleration limits; the legs are animated (trot) for the 3D view and the joint readings.

Faults can be injected to rehearse the diagnosis of the real robot's symptom ("forward on the remote sometimes walks
backwards, or drifts sideways"): remote side faults change what the robot *receives* from the remote, robot side
faults change how it *executes* a correct command. The diagnostics page has to tell the two apart.

Assumptions about the real B1 that the simulation makes, to check on the robot:
- with SDK commands arriving (fresh, < 0.1 s), the SDK has priority over the remote;
- the stock remote: START toggles stand / walk, L2 + A toggles lie down / stand up, left stick = forward and sideways,
  right stick x = turn.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import math
import random
from typing import Callable

from unitree_b1.relay import protocol as p

# Leg geometry from Unitree's URDF (unitree_ros/robots/b1_description)
HIP_X = 0.3455
HIP_Y = 0.072
THIGH_OFFSET_Y = 0.12675
THIGH = 0.35
CALF = 0.35
FOOT_RADIUS = 0.04
LYING_HEIGHT = 0.24
DAMPED_HEIGHT = 0.22
LEGS = ("FR", "FL", "RR", "RL")  # Unitree's motor order: hip, thigh, calf per leg
_LEG_SIGN = {"FR": (1, -1), "FL": (1, 1), "RR": (-1, -1), "RL": (-1, 1)}
_TROT_PAIR = {"FR": 0.0, "RL": 0.0, "FL": math.pi, "RR": math.pi}

# Remote (stock) mapping, as modelled
REMOTE_VX = 1.0
REMOTE_VY = p.VY_MAX
REMOTE_WZ = p.WZ_MAX
BTN = {name: 1 << i for i, name in enumerate(p.REMOTE_BUTTONS)}


@dataclass
class Faults:
    """Injected faults. Remote side: what the robot receives differs from what the hand does. Robot side: the robot
    receives the right thing and executes something else."""

    stick_offset_ly: float = 0.0  # remote: left stick y reads this much more than the hand
    stick_offset_lx: float = 0.0  # remote: left stick x
    stick_offset_rx: float = 0.0  # remote: right stick x
    ly_flip_chance: float = 0.0  # remote: chance per stick press that forward arrives as backward
    reverse_chance: float = 0.0  # robot: chance per walk start that it walks the opposite way to what it received
    lateral_drift: float = 0.0  # robot: sideways m/s per forward m/s
    yaw_drift: float = 0.0  # robot: rad/s per forward m/s
    odom_scale_error: float = 0.0  # robot's own odometry: distance error (0.05 = 5 % long)
    odom_yaw_drift: float = 0.0  # robot's own odometry: rad/s of yaw drift

    def any(self) -> bool:
        return any(v != 0.0 for v in self.__dict__.values())


@dataclass
class Hand:
    """What the person does with the stock remote."""

    lx: float = 0.0
    ly: float = 0.0
    rx: float = 0.0
    ry: float = 0.0
    buttons: int = 0


def _approach(value: float, target: float, rate: float, dt: float) -> float:
    step = rate * dt
    return value + max(-step, min(step, target - value))


def _wrap(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def leg_ik(fx: float, fz: float) -> tuple[float, float]:
    """Thigh and calf angles that put the foot at (fx, fz) from the thigh joint (fz < 0), knee pointing back."""
    d = min(math.hypot(fx, fz), THIGH + CALF - 1e-4)
    d = max(d, 0.08)
    half = math.acos(min(1.0, d / (2 * THIGH)))  # thigh == calf
    phi = math.atan2(-fx, -fz)
    return phi + half, -2 * half


def quat_from_rpy(roll: float, pitch: float, yaw: float) -> tuple[float, float, float, float]:
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    )


@dataclass
class B1Model:
    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0
    faults: Faults = field(default_factory=Faults)
    seed: int = 0
    soc: float = 87.0
    # can_move(x, y, yaw) -> False when the body would hit something (set by the MuJoCo world)
    can_move: Callable[[float, float, float], bool] | None = None

    def __post_init__(self) -> None:
        self.rng = random.Random(self.seed)
        self.t = 0.0
        self.mode = p.MODE_IDLE
        self.gait = p.GAIT_IDLE
        self.lying = True  # a B1 powers on lying down; the stock boot stands it up
        self.transition = 0.0  # seconds left in a stand up / lie down
        self.height = LYING_HEIGHT
        self.target_height = p.NOMINAL_BODY_HEIGHT
        self.roll = self.pitch = self.body_yaw = 0.0
        self.vx = self.vy = self.wz = 0.0  # executed, body frame
        self.odom = [0.0, 0.0, 0.0]  # robot's own odometry x, y, yaw (starts at 0, drifts)
        self.phase = 0.0
        self.joints = [0.0] * 12
        self.motor_temp = [33.0] * 12
        self.hand = Hand()
        self.remote_mode_walk = False
        self.sdk_cmd: p.Command | None = None
        self.sdk_cmd_time = -1e9
        self._press_flip = False
        self._was_pressing = False
        self._reverse = False
        self._was_walking = False
        self._last_buttons = 0
        self.blocked = False
        self._stand_up(1.5)  # boot: stand up
        self._update_legs(0.0)

    # -- inputs -----------------------------------------------------------------------------------------------------

    def command(self, cmd: p.Command) -> None:
        """A HighCmd from the SDK (the relay)."""
        self.sdk_cmd = cmd.clamped()
        self.sdk_cmd_time = self.t

    def set_hand(self, hand: Hand) -> None:
        self.hand = hand

    # -- what the robot receives from the remote --------------------------------------------------------------------

    def received_remote(self) -> p.Remote:
        f = self.faults
        pressing = abs(self.hand.ly) > 0.1
        if pressing and not self._was_pressing:
            self._press_flip = self.rng.random() < f.ly_flip_chance
        self._was_pressing = pressing
        ly = self.hand.ly * (-1.0 if self._press_flip and pressing else 1.0) + f.stick_offset_ly
        return p.Remote(
            buttons=self.hand.buttons,
            lx=max(-1.0, min(1.0, self.hand.lx + f.stick_offset_lx)),
            rx=max(-1.0, min(1.0, self.hand.rx + f.stick_offset_rx)),
            ry=max(-1.0, min(1.0, self.hand.ry)),
            ly=max(-1.0, min(1.0, ly)),
            head=b"\x55\x51",
        )

    # -- simulation step --------------------------------------------------------------------------------------------

    def _stand_up(self, seconds: float) -> None:
        self.lying = False
        self.transition = seconds
        self.target_height = p.NOMINAL_BODY_HEIGHT

    def _lie_down(self, seconds: float, height: float = LYING_HEIGHT) -> None:
        self.lying = True
        self.transition = seconds
        self.target_height = height

    def step(self, dt: float) -> None:
        self.t += dt
        remote = self.received_remote()
        self._last_remote = remote
        sdk = self.sdk_cmd if self.t - self.sdk_cmd_time < 0.1 else None

        # What the robot is asked to do
        target_v = (0.0, 0.0, 0.0)
        pose = (0.0, 0.0, 0.0, 0.0)  # roll, pitch, yaw, height delta
        if sdk is not None:
            mode = sdk.mode
            if mode == p.MODE_WALK:
                target_v = (sdk.vx, sdk.vy, sdk.wz)
            elif mode == p.MODE_FORCE_STAND:
                pose = (sdk.roll, sdk.pitch, sdk.yaw, sdk.body_height)
            self.gait = sdk.gait if mode == p.MODE_WALK else p.GAIT_IDLE
            self.remote_mode_walk = False
        else:
            mode = self._remote_mode(remote)
            if mode == p.MODE_WALK:
                target_v = (remote.ly * REMOTE_VX, -remote.lx * REMOTE_VY, -remote.rx * REMOTE_WZ)
                self.gait = p.GAIT_TROT
            else:
                self.gait = p.GAIT_IDLE
        self._apply_mode(mode)

        # Robot side faults: it walks the other way, or crooked
        f = self.faults
        walking = (
            self.mode == p.MODE_WALK
            and not self.lying
            and self.transition <= 0
            and (abs(target_v[0]) > 0.05 or abs(target_v[1]) > 0.05 or abs(target_v[2]) > 0.05)
        )
        if walking and not self._was_walking:
            self._reverse = self.rng.random() < f.reverse_chance
        self._was_walking = walking
        if not walking:
            target_v = (0.0, 0.0, 0.0)
        tvx, tvy, twz = target_v
        if self._reverse:
            tvx = -tvx
        tvx = max(p.VX_MIN, min(p.VX_MAX, tvx))
        tvy = max(-p.VY_MAX, min(p.VY_MAX, tvy)) + f.lateral_drift * tvx
        twz = max(-p.WZ_MAX, min(p.WZ_MAX, twz)) + f.yaw_drift * tvx

        # First order response with acceleration limits
        tau = 0.25
        self.vx = _approach(self.vx, self.vx + (tvx - self.vx) * min(1.0, dt / tau), 1.2, dt)
        self.vy = _approach(self.vy, self.vy + (tvy - self.vy) * min(1.0, dt / tau), 0.8, dt)
        self.wz = _approach(self.wz, self.wz + (twz - self.wz) * min(1.0, dt / tau), 2.0, dt)

        # Body pose (force stand) and height
        r_t, p_t, y_t, h_t = pose
        self.roll = _approach(self.roll, r_t, 1.0, dt)
        self.pitch = _approach(self.pitch, p_t, 1.0, dt)
        self.body_yaw = _approach(self.body_yaw, y_t, 1.5, dt)
        height_target = self.target_height + (h_t if not self.lying else 0.0)
        speed = 0.25 if self.transition > 0 else 0.4
        self.height = _approach(self.height, height_target, speed, dt)
        self.transition = max(0.0, self.transition - dt)

        # Move the body (world frame), unless something is in the way
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        nx = self.x + (self.vx * c - self.vy * s) * dt
        ny = self.y + (self.vx * s + self.vy * c) * dt
        nyaw = _wrap(self.yaw + self.wz * dt)
        # Only a robot that is clear now is stopped: one already touching something (the person walked into it,
        # a corner) may always move, so it can step away instead of being stuck for good.
        if self.can_move is not None and not self.can_move(nx, ny, nyaw) and self.can_move(self.x, self.y, self.yaw):
            self.blocked = True
            self.vx = self.vy = 0.0
            if self.can_move(self.x, self.y, nyaw):
                self.yaw = nyaw
        else:
            self.blocked = False
            self.x, self.y, self.yaw = nx, ny, nyaw

        # The robot's own odometry (drifts)
        oyaw = self.odom[2]
        k = 1.0 + f.odom_scale_error
        self.odom[0] += k * (self.vx * math.cos(oyaw) - self.vy * math.sin(oyaw)) * dt
        self.odom[1] += k * (self.vx * math.sin(oyaw) + self.vy * math.cos(oyaw)) * dt
        self.odom[2] = _wrap(oyaw + (self.wz + f.odom_yaw_drift) * dt)

        # Battery and motors
        effort = abs(self.vx) + abs(self.vy) + 0.3 * abs(self.wz)
        drain = (0.004 if not self.lying else 0.0015) + 0.006 * effort  # % per second
        self.soc = max(0.0, self.soc - drain * dt)
        for i in range(12):
            target_temp = 33.0 + (8.0 if not self.lying else 0.0) + 14.0 * effort * (1.3 if i % 3 == 2 else 1.0)
            self.motor_temp[i] += (target_temp - self.motor_temp[i]) * min(1.0, dt / 120.0)
        self._update_legs(dt)

    def _remote_mode(self, remote: p.Remote) -> int:
        pressed = remote.buttons & ~self._last_buttons
        self._last_buttons = remote.buttons
        if pressed & BTN["start"] and not self.lying:
            self.remote_mode_walk = not self.remote_mode_walk
        if pressed & BTN["A"] and remote.buttons & BTN["L2"]:
            return p.MODE_STAND_UP if self.lying else p.MODE_STAND_DOWN
        if self.lying:
            return p.MODE_STAND_DOWN
        return p.MODE_WALK if self.remote_mode_walk else p.MODE_IDLE

    def _apply_mode(self, mode: int) -> None:
        if mode == p.MODE_STAND_DOWN and not self.lying:
            self._lie_down(1.5)
        elif mode == p.MODE_DAMPING and self.height > DAMPED_HEIGHT + 0.01:
            self._lie_down(0.8, DAMPED_HEIGHT)
        elif mode in (p.MODE_STAND_UP, p.MODE_RECOVERY) and self.lying:
            self._stand_up(1.5 if mode == p.MODE_STAND_UP else 2.5)
        elif mode in (p.MODE_IDLE, p.MODE_FORCE_STAND, p.MODE_WALK) and self.lying:
            mode = p.MODE_STAND_DOWN  # standing modes do not stand a lying robot up (to check on the real B1)
        self.mode = mode

    def _update_legs(self, dt: float) -> None:
        moving = abs(self.vx) > 0.02 or abs(self.vy) > 0.02 or abs(self.wz) > 0.05
        if moving:
            self.phase = (self.phase + 2 * math.pi * 2.0 * dt) % (2 * math.pi)
        h = max(0.1, self.height - FOOT_RADIUS)
        for leg_index, leg in enumerate(LEGS):
            sx, sy = _LEG_SIGN[leg]
            hx, hy = sx * HIP_X, sy * (HIP_Y + THIGH_OFFSET_Y)
            # foot velocity of this leg relative to the ground: body velocity plus turning
            lvx = self.vx - self.wz * hy
            lvy = self.vy + self.wz * hx
            leg_phase = (self.phase + _TROT_PAIR[leg]) % (2 * math.pi) if moving else 0.0
            stride = 0.5 / 2.0  # half a cycle at 2 Hz
            fx = -lvx * stride * 0.5 * math.cos(leg_phase) if moving else 0.0
            fy = -lvy * stride * 0.5 * math.cos(leg_phase) if moving else 0.0
            lift = 0.08 * max(0.0, math.sin(leg_phase)) if moving else 0.0
            # body pitch / roll move the hips up and down
            dz = -hx * math.sin(self.pitch) + hy * math.sin(self.roll)
            leg_h = max(0.12, h + dz - lift)
            hip = math.atan2(fy, leg_h)
            thigh, calf = leg_ik(fx, -leg_h / max(0.5, math.cos(hip)))
            self.joints[3 * leg_index : 3 * leg_index + 3] = [hip, thigh, calf]

    # -- outputs ----------------------------------------------------------------------------------------------------

    def true_pose(self) -> tuple[float, float, float, float, float, float]:
        """Ground truth x, y, z (trunk centre), roll, pitch, yaw (world)."""
        return self.x, self.y, self.height, self.roll, self.pitch, _wrap(self.yaw + self.body_yaw)

    def state(self) -> p.State:
        remote = getattr(self, "_last_remote", None) or self.received_remote()
        ox, oy, oyaw = self.odom
        quat = quat_from_rpy(self.roll, self.pitch, _wrap(oyaw + self.body_yaw))
        noise = self.rng.gauss
        load = 0.0 if self.lying else 155.0  # N per foot, about 63 kg on four feet
        forces = []
        for i, leg in enumerate(LEGS):
            swing = self._was_walking and math.sin((self.phase + _TROT_PAIR[leg]) % (2 * math.pi)) > 0
            forces.append(int(0 if swing else load + noise(0, 3)))
        return p.State(
            mode=self.mode,
            gait=self.gait,
            position=(ox, oy, 0.0),
            velocity=(self.vx, self.vy, self.wz),
            yaw_speed=self.wz,
            body_height=self.height,
            foot_raise=0.08 if self.gait else 0.0,
            quaternion=quat,
            gyro=(noise(0, 0.01), noise(0, 0.01), self.wz + noise(0, 0.01)),
            accel=(noise(0, 0.05), noise(0, 0.05), 9.81 + noise(0, 0.05)),
            rpy=(self.roll, self.pitch, _wrap(oyaw + self.body_yaw)),
            imu_temp=38,
            foot_force=tuple(forces),
            soc=int(round(self.soc)),
            bms_status=1,
            current_ma=-int(3000 + 9000 * (abs(self.vx) + abs(self.vy))),
            cycle=41,
            cell_min_mv=int(3600 + 6 * self.soc),
            cell_max_mv=int(3615 + 6 * self.soc),
            bms_temp_max=31,
            motor_temp=[int(round(t)) for t in self.motor_temp],
            motor_q=list(self.joints),
            motor_tau=[0.0] * 12,
            remote_raw=remote.to_bytes(),
        )
