"""Dances for the B1, made of body poses and turns in place.

The B1's high level controller has no dance or flip moves (Go2 has them as sport commands): its modes are stand,
walk, lie down, stand up, damping and recovery, plus a body pose (roll, pitch, yaw, height) while standing (mode 1)
and velocities while walking (mode 2). Every move here stays in that envelope and well inside the limits, with a
smooth start and end (0.6 s) so the body never jumps.
"""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass
import math

from unitree_b1.relay import protocol as p

RAMP = 0.6  # seconds to fade in and out


@dataclass(frozen=True)
class Dance:
    name: str
    title: str
    seconds: float
    description: str
    pose: Callable[[float], tuple[int, float, float, float, float, float, float, float]]
    # pose(t) -> (mode, roll, pitch, yaw, height, vx, vy, wz)


def _envelope(t: float, seconds: float) -> float:
    if t <= 0 or t >= seconds:
        return 0.0
    rise = min(1.0, t / RAMP)
    fall = min(1.0, (seconds - t) / RAMP)
    s = min(rise, fall)
    return s * s * (3 - 2 * s)  # smoothstep


def _sin(t: float, hz: float) -> float:
    return math.sin(2 * math.pi * hz * t)


def _cos(t: float, hz: float) -> float:
    return math.cos(2 * math.pi * hz * t)


def _stand(roll: float = 0.0, pitch: float = 0.0, yaw: float = 0.0, height: float = 0.0):  # type: ignore[no-untyped-def]
    return (p.MODE_FORCE_STAND, roll, pitch, yaw, height, 0.0, 0.0, 0.0)


def _wiggle(t: float) -> tuple:  # type: ignore[type-arg]
    e = _envelope(t, 6.0)
    return _stand(roll=0.2 * e * _sin(t, 1.0))


def _nod(t: float) -> tuple:  # type: ignore[type-arg]
    e = _envelope(t, 4.0)
    return _stand(pitch=0.2 * e * _sin(t, 1.2))


def _look_around(t: float) -> tuple:  # type: ignore[type-arg]
    e = _envelope(t, 8.0)
    return _stand(yaw=0.45 * e * _sin(t, 0.25), pitch=-0.05 * e)


def _squat(t: float) -> tuple:  # type: ignore[type-arg]
    e = _envelope(t, 6.0)
    return _stand(height=e * (-0.04 + 0.07 * _sin(t, 0.7)))


def _circle(t: float) -> tuple:  # type: ignore[type-arg]
    e = _envelope(t, 8.0)
    return _stand(roll=0.18 * e * _sin(t, 0.5), pitch=0.15 * e * _cos(t, 0.5))


def _twist(t: float) -> tuple:  # type: ignore[type-arg]
    e = _envelope(t, 6.0)
    return _stand(yaw=0.35 * e * _sin(t, 0.8), roll=0.12 * e * _sin(t, 1.6))


def _spin(t: float) -> tuple:  # type: ignore[type-arg]
    e = _envelope(t, 11.0)
    return (p.MODE_WALK, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.6 * e)


_PARTY = (("wiggle", 4.0), ("nod", 3.0), ("twist", 4.0), ("squat", 4.0), ("circle", 5.0))


def _party(t: float) -> tuple:  # type: ignore[type-arg]
    start = 0.0
    for name, seconds in _PARTY:
        if t < start + seconds:
            local = t - start
            pose = DANCES[name].pose(local * DANCES[name].seconds / seconds)
            return pose
        start += seconds
    return _stand()


DANCES: dict[str, Dance] = {
    d.name: d
    for d in (
        Dance("wiggle", "Wiggle", 6.0, "Rolls the body side to side.", _wiggle),
        Dance("nod", "Nod", 4.0, "Nods the body forward and back.", _nod),
        Dance("look_around", "Look around", 8.0, "Turns the body slowly left and right, standing.", _look_around),
        Dance("squat", "Squat", 6.0, "Bends the legs down and up.", _squat),
        Dance("circle", "Circle", 8.0, "Circles the body (roll and pitch together).", _circle),
        Dance("twist", "Twist", 6.0, "Twists the body (yaw) with a quick roll.", _twist),
        Dance("spin", "Spin", 11.0, "Walks a full turn in place (needs 1.5 m clear all around).", _spin),
        Dance("party", "Party", sum(s for _, s in _PARTY), "Wiggle, nod, twist, squat and circle in a row.", _party),
    )
}


def dance_command(name: str, t: float) -> p.Command | None:
    """The command for dance ``name`` at ``t`` seconds from its start, None once it is over."""
    dance = DANCES[name]
    if t >= dance.seconds:
        return None
    mode, roll, pitch, yaw, height, vx, vy, wz = dance.pose(max(0.0, t))
    gait = p.GAIT_TROT if mode == p.MODE_WALK else p.GAIT_IDLE
    return p.Command(
        flags=p.CMD_MOTION, mode=mode, gait=gait, roll=roll, pitch=pitch, yaw=yaw, body_height=height,
        vx=vx, vy=vy, wz=wz,
    ).clamped()  # fmt: skip
