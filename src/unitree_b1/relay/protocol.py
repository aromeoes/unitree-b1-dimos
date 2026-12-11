"""Wire protocol between DimOS (the client) and the B1 relay (the server).

The relay runs on the B1's own Linux computer next to Unitree's legacy SDK (unitree_legged_sdk v3.8.3, branch B1).
It turns client commands into ``HighCmd`` and sends ``HighState`` back, so the client never needs Unitree's SDK
(which has no macOS build). The emulator speaks the same protocol, so the simulation runs the same client code.

Plain UDP, little endian, fixed size packets. Version 2 (Jeff's removed relay was a 19 byte "virtual joystick"
packet on port 9090; this one uses another magic and port so the two can never be confused).

This file is copied onto the robot: it must stay Python 3.8 compatible and use only the standard library.
"""

from __future__ import annotations

import math
import struct
from dataclasses import dataclass, field
from typing import Dict, List, Tuple

DEFAULT_PORT = 9191
CMD_MAGIC = b"B1C2"
STATE_MAGIC = b"B1S2"

# HighCmd.mode values of the B1 firmware (unitree_legged_sdk B1 comm.h)
MODE_IDLE = 0  # idle, default stand
MODE_FORCE_STAND = 1  # stand still, body pose from body_height + roll/pitch/yaw
MODE_WALK = 2  # velocity walking (vx, vy, wz)
MODE_STAND_DOWN = 5  # lie down
MODE_STAND_UP = 6  # stand up from lying
MODE_DAMPING = 7  # motors damped: the robot sinks to the ground
MODE_RECOVERY = 9  # recovery stand (after a fall)
MODE_NAMES: Dict[int, str] = {
    MODE_IDLE: "idle",
    MODE_FORCE_STAND: "stand",
    MODE_WALK: "walk",
    MODE_STAND_DOWN: "stand down",
    MODE_STAND_UP: "stand up",
    MODE_DAMPING: "damping",
    MODE_RECOVERY: "recovery",
}
VALID_MODES = tuple(MODE_NAMES)

# HighCmd.gaitType
GAIT_IDLE = 0
GAIT_TROT = 1
GAIT_TROT_RUNNING = 2
GAIT_CLIMB_STAIR = 3
GAIT_TROT_OBSTACLE = 4

# Limits from comm.h (B1). The relay clamps to these whatever the client sends.
VX_MIN, VX_MAX = -0.8, 1.2  # m/s, forward
VY_MAX = 0.25  # m/s, sideways
WZ_MAX = 0.75  # rad/s, turning
BODY_HEIGHT_MAX = 0.16  # m, delta from the default 0.58 m
ROLL_MAX = 0.3  # rad, force stand only
PITCH_MAX = 0.3
YAW_MAX = 0.6
FOOT_RAISE_MIN, FOOT_RAISE_MAX = -0.1, 0.15  # m, delta
NOMINAL_BODY_HEIGHT = 0.58  # m

# Command flags
CMD_MOTION = 1  # the client wants control: forward mode, velocities and pose
CMD_STOP = 2  # stop now: zero velocity, stand still (not damping)
CMD_PING = 4  # keep the link up and get state, no control

# State flags (relay status)
ST_SDK_LINK = 1  # HighState arrives from the motion controller
ST_CONTROL = 2  # the client's commands are being forwarded right now
ST_TIMEOUT_STOP = 4  # the client went quiet: the relay is holding a stop
ST_MOTION_ALLOWED = 8  # the relay was started with --allow-motion
ST_SIMULATED = 16  # this is the emulator, not a robot
ST_MONITOR_ONLY = 32  # the relay never sends HighCmd (listen only)

STATE_FLAG_NAMES = {
    ST_SDK_LINK: "sdk_link",
    ST_CONTROL: "control",
    ST_TIMEOUT_STOP: "timeout_stop",
    ST_MOTION_ALLOWED: "motion_allowed",
    ST_SIMULATED: "simulated",
    ST_MONITOR_ONLY: "monitor_only",
}

_CMD_STRUCT = struct.Struct("<4sIdHBBBBffffffff")
CMD_SIZE = _CMD_STRUCT.size

# magic, seq, echo_seq, echo_t_client, t_relay, flags, mode, gait, 2 reserved,
# position[3], velocity[3], yaw_speed, body_height, foot_raise, quaternion[4] (w, x, y, z), gyro[3], accel[3], rpy[3],
# imu_temp, foot_force[4], soc, bms_status, current_ma, cycle, cell_min_mv, cell_max_mv, bms_temp_max,
# motor_temp[12], motor_q[12], motor_tau[12], wireless_remote[40], sdk_rx_hz, cmd_rx_hz, timeouts
_STATE_STRUCT = struct.Struct("<4sIIddHBBBB3f3ffff4f3f3f3fb4hBBiHHHb12b12f12f40sHHI")
STATE_SIZE = _STATE_STRUCT.size

# Unitree's xRockerBtnDataStruct (joystick.h): head[2], 16 button bits, lx, rx, ry, L2, ly, 16 idle bytes
_REMOTE_STRUCT = struct.Struct("<2sHfffff16s")
REMOTE_SIZE = 40
REMOTE_BUTTONS = (
    "R1", "L1", "start", "select", "R2", "L2", "F1", "F2",
    "A", "B", "X", "Y", "up", "right", "down", "left",
)  # fmt: skip


def _clamp(value: float, low: float, high: float) -> float:
    if not math.isfinite(value):
        return 0.0
    return max(low, min(high, value))


@dataclass
class Command:
    """What the client asks for. Units: m, m/s, rad, rad/s (body frame, x forward, y left, z up)."""

    seq: int = 0
    t_client: float = 0.0
    flags: int = CMD_PING
    mode: int = MODE_IDLE
    gait: int = GAIT_TROT
    speed_level: int = 0
    vx: float = 0.0
    vy: float = 0.0
    wz: float = 0.0
    body_height: float = 0.0
    roll: float = 0.0
    pitch: float = 0.0
    yaw: float = 0.0
    foot_raise: float = 0.0

    def pack(self) -> bytes:
        return _CMD_STRUCT.pack(
            CMD_MAGIC, self.seq & 0xFFFFFFFF, self.t_client, self.flags & 0xFFFF, self.mode & 0xFF,
            self.gait & 0xFF, self.speed_level & 0xFF, 0, self.vx, self.vy, self.wz, self.body_height, self.roll,
            self.pitch, self.yaw, self.foot_raise,
        )  # fmt: skip

    @classmethod
    def unpack(cls, data: bytes) -> "Command":
        if len(data) != CMD_SIZE:
            raise ValueError("command packet has %d bytes, expected %d" % (len(data), CMD_SIZE))
        fields = _CMD_STRUCT.unpack(data)
        if fields[0] != CMD_MAGIC:
            raise ValueError("bad command magic %r" % (fields[0],))
        (_, seq, t_client, flags, mode, gait, speed_level, _, vx, vy, wz, body_height, roll, pitch, yaw,
         foot_raise) = fields  # fmt: skip
        return cls(seq, t_client, flags, mode, gait, speed_level, vx, vy, wz, body_height, roll, pitch, yaw,
                   foot_raise)  # fmt: skip

    def clamped(self) -> "Command":
        """The same command inside the B1's limits; unknown modes become a stand, non-finite numbers zero."""
        mode = self.mode if self.mode in VALID_MODES else MODE_FORCE_STAND
        return Command(
            seq=self.seq,
            t_client=self.t_client,
            flags=self.flags,
            mode=mode,
            gait=self.gait if 0 <= self.gait <= GAIT_TROT_OBSTACLE else GAIT_TROT,
            speed_level=self.speed_level if 0 <= self.speed_level <= 2 else 0,
            vx=_clamp(self.vx, VX_MIN, VX_MAX),
            vy=_clamp(self.vy, -VY_MAX, VY_MAX),
            wz=_clamp(self.wz, -WZ_MAX, WZ_MAX),
            body_height=_clamp(self.body_height, -BODY_HEIGHT_MAX, BODY_HEIGHT_MAX),
            roll=_clamp(self.roll, -ROLL_MAX, ROLL_MAX),
            pitch=_clamp(self.pitch, -PITCH_MAX, PITCH_MAX),
            yaw=_clamp(self.yaw, -YAW_MAX, YAW_MAX),
            foot_raise=_clamp(self.foot_raise, FOOT_RAISE_MIN, FOOT_RAISE_MAX),
        )


@dataclass
class Remote:
    """The stock remote as the robot received it (HighState.wirelessRemote)."""

    buttons: int = 0
    lx: float = 0.0  # left stick, right = +
    rx: float = 0.0  # right stick, right = +
    ry: float = 0.0  # right stick, up = +
    l2: float = 0.0
    ly: float = 0.0  # left stick, up = +
    head: bytes = b"\x00\x00"

    @classmethod
    def from_bytes(cls, raw: bytes) -> "Remote":
        raw = bytes(raw[:REMOTE_SIZE]).ljust(REMOTE_SIZE, b"\0")
        head, buttons, lx, rx, ry, l2, ly, _ = _REMOTE_STRUCT.unpack(raw)
        return cls(buttons, lx, rx, ry, l2, ly, head)

    def to_bytes(self) -> bytes:
        return _REMOTE_STRUCT.pack(
            self.head, self.buttons & 0xFFFF, self.lx, self.rx, self.ry, self.l2, self.ly, b"\0" * 16
        )

    def pressed(self) -> List[str]:
        return [name for bit, name in enumerate(REMOTE_BUTTONS) if self.buttons >> bit & 1]

    def is_active(self, deadzone: float = 0.05) -> bool:
        return self.buttons != 0 or any(abs(v) > deadzone for v in (self.lx, self.rx, self.ry, self.ly))


@dataclass
class State:
    """HighState as the relay passes it on, plus the relay's own status."""

    seq: int = 0
    echo_seq: int = 0
    echo_t_client: float = 0.0
    t_relay: float = 0.0
    flags: int = 0
    mode: int = MODE_IDLE
    gait: int = GAIT_IDLE
    position: Tuple[float, float, float] = (0.0, 0.0, 0.0)  # own odometry, inertial frame, drifts
    velocity: Tuple[float, float, float] = (0.0, 0.0, 0.0)  # body frame
    yaw_speed: float = 0.0
    body_height: float = NOMINAL_BODY_HEIGHT
    foot_raise: float = 0.0
    quaternion: Tuple[float, float, float, float] = (1.0, 0.0, 0.0, 0.0)  # w, x, y, z
    gyro: Tuple[float, float, float] = (0.0, 0.0, 0.0)
    accel: Tuple[float, float, float] = (0.0, 0.0, 9.81)
    rpy: Tuple[float, float, float] = (0.0, 0.0, 0.0)
    imu_temp: int = 0
    foot_force: Tuple[int, int, int, int] = (0, 0, 0, 0)
    soc: int = 0
    bms_status: int = 0
    current_ma: int = 0
    cycle: int = 0
    cell_min_mv: int = 0
    cell_max_mv: int = 0
    bms_temp_max: int = 0
    motor_temp: List[int] = field(default_factory=lambda: [0] * 12)
    motor_q: List[float] = field(default_factory=lambda: [0.0] * 12)
    motor_tau: List[float] = field(default_factory=lambda: [0.0] * 12)
    remote_raw: bytes = b"\0" * REMOTE_SIZE
    sdk_rx_hz: int = 0
    cmd_rx_hz: int = 0
    timeouts: int = 0

    @property
    def remote(self) -> Remote:
        return Remote.from_bytes(self.remote_raw)

    def flag_names(self) -> List[str]:
        return [name for bit, name in STATE_FLAG_NAMES.items() if self.flags & bit]

    def pack(self) -> bytes:
        return _STATE_STRUCT.pack(
            STATE_MAGIC, self.seq & 0xFFFFFFFF, self.echo_seq & 0xFFFFFFFF, self.echo_t_client, self.t_relay,
            self.flags & 0xFFFF, self.mode & 0xFF, self.gait & 0xFF, 0, 0,
            *_n(self.position, 3), *_n(self.velocity, 3), self.yaw_speed, self.body_height, self.foot_raise,
            *_n(self.quaternion, 4), *_n(self.gyro, 3), *_n(self.accel, 3), *_n(self.rpy, 3), _i8(self.imu_temp),
            *[_i16(f) for f in _n(self.foot_force, 4)],
            _u8(self.soc), _u8(self.bms_status), _i32(self.current_ma), _u16(self.cycle), _u16(self.cell_min_mv),
            _u16(self.cell_max_mv), _i8(self.bms_temp_max),
            *[_i8(t) for t in _n(self.motor_temp, 12)], *_n(self.motor_q, 12), *_n(self.motor_tau, 12),
            bytes(self.remote_raw[:REMOTE_SIZE]).ljust(REMOTE_SIZE, b"\0"),
            _u16(self.sdk_rx_hz), _u16(self.cmd_rx_hz), self.timeouts & 0xFFFFFFFF,
        )  # fmt: skip

    @classmethod
    def unpack(cls, data: bytes) -> "State":
        if len(data) != STATE_SIZE:
            raise ValueError("state packet has %d bytes, expected %d" % (len(data), STATE_SIZE))
        f = _STATE_STRUCT.unpack(data)
        if f[0] != STATE_MAGIC:
            raise ValueError("bad state magic %r" % (f[0],))
        it = iter(f[10:])

        def take(n: int) -> tuple:  # type: ignore[type-arg]
            return tuple(next(it) for _ in range(n))

        position, velocity = take(3), take(3)
        yaw_speed, body_height, foot_raise = take(3)
        quaternion, gyro, accel, rpy = take(4), take(3), take(3), take(3)
        (imu_temp,) = take(1)
        foot_force = take(4)
        soc, bms_status, current_ma, cycle, cell_min, cell_max, bms_temp = take(7)
        motor_temp, motor_q, motor_tau = list(take(12)), list(take(12)), list(take(12))
        (remote_raw,) = take(1)
        sdk_rx_hz, cmd_rx_hz, timeouts = take(3)
        return cls(
            seq=f[1], echo_seq=f[2], echo_t_client=f[3], t_relay=f[4], flags=f[5], mode=f[6], gait=f[7],
            position=position, velocity=velocity, yaw_speed=yaw_speed, body_height=body_height,
            foot_raise=foot_raise, quaternion=quaternion, gyro=gyro, accel=accel, rpy=rpy, imu_temp=imu_temp,
            foot_force=foot_force, soc=soc, bms_status=bms_status, current_ma=current_ma, cycle=cycle,
            cell_min_mv=cell_min, cell_max_mv=cell_max, bms_temp_max=bms_temp, motor_temp=motor_temp,
            motor_q=motor_q, motor_tau=motor_tau, remote_raw=remote_raw, sdk_rx_hz=sdk_rx_hz,
            cmd_rx_hz=cmd_rx_hz, timeouts=timeouts,
        )  # fmt: skip


def _n(values, n: int) -> list:  # type: ignore[no-untyped-def,type-arg]
    """Exactly n numbers: cut or pad with zeros."""
    values = list(values)[:n]
    return values + [0] * (n - len(values))


def _i8(v: float) -> int:
    return max(-128, min(127, int(v)))


def _u8(v: float) -> int:
    return max(0, min(255, int(v)))


def _i16(v: float) -> int:
    return max(-32768, min(32767, int(v)))


def _u16(v: float) -> int:
    return max(0, min(65535, int(v)))


def _i32(v: float) -> int:
    return max(-(2**31), min(2**31 - 1, int(v)))
