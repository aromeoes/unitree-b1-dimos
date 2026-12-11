"""The sim's walking person: waits for a robot in the way, then goes round it."""

from __future__ import annotations

import pytest

pytest.importorskip("mujoco")

from unitree_b1.sim.world import Person  # noqa: E402

ROUTE = [(0.0, 0.0), (5.0, 0.0), (5.0, 5.0)]


def walk(person: Person, robot: tuple[float, float], seconds: float, dt: float = 0.05) -> None:
    for _ in range(int(seconds / dt)):
        person.step(dt, robot)


def test_walks_towards_the_next_point() -> None:
    person = Person(ROUTE)
    walk(person, (50.0, 50.0), 2.0)
    assert person.x > 0.5 and abs(person.y) < 0.05


def test_waits_for_a_robot_in_the_way() -> None:
    person = Person(ROUTE)
    walk(person, (1.0, 0.0), 2.0)
    assert person.x < 0.2  # it stopped short of the robot
    assert person.target == 1


def test_goes_round_a_robot_that_stays() -> None:
    person = Person(ROUTE)
    walk(person, (1.0, 0.0), Person.WAIT_S + 1.0)
    assert person.detour is not None and abs(person.detour[1]) > 1.0  # beside the robot, not through it
    walk(person, (1.0, 0.0), 12.0)
    assert person.x > 2.0  # walked past the robot
    assert person.target in (1, 2)  # and carried on along the route
