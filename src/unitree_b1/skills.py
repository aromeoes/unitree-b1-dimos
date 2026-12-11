"""The B1's navigation skills for the agent: move_to (world or relative), wait, current time.

The same as the Go2's UnitreeSkillContainer without its sport commands (the B1's moves are on B1Connection).
"""

from __future__ import annotations

import datetime
import math
import time

from dimos.agents.annotation import skill
from dimos.core.core import rpc
from dimos.core.module import Module
from dimos.core.stream import In
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.tf2_msgs.TFMessage import TFMessage
from dimos.navigation.base import NavigationState
from dimos.navigation.go2.replanning_a_star.spec import NavigationInterfaceSpec

_POSE_TIMEOUT = 5.0


def goal_pose(current: PoseStamped, x: float, y: float, degrees: float | None, relative: bool) -> PoseStamped:
    euler = current.orientation.to_euler()
    if relative:
        position = current.position + current.orientation.rotate_vector(Vector3(x, y, 0))
        yaw = euler.yaw + math.radians(degrees or 0.0)
    else:
        position = Vector3(x, y, current.position.z)
        yaw = euler.yaw if degrees is None else math.radians(degrees)
    orientation = Quaternion.from_euler(Vector3(euler.roll, euler.pitch, yaw))
    return PoseStamped(position=position, orientation=orientation, frame_id="world")


def pose_text(pose: PoseStamped) -> str:
    yaw = math.degrees(pose.orientation.to_euler().yaw)
    return f"x={pose.position.x:.2f} y={pose.position.y:.2f} heading={yaw:.0f}deg"


class B1NavigationSkills(Module):
    _navigation: NavigationInterfaceSpec

    tf: In[TFMessage]

    @rpc
    def start(self) -> None:
        super().start()
        self.tfbuffer  # noqa: B018  subscribe before the first skill call

    @skill
    def move_to(self, x: float = 0.0, y: float = 0.0, degrees: float | None = None, relative: bool = False) -> str:
        """Walk the B1 to a position (the planner avoids obstacles) and wait until it arrives or gives up.

        By default x, y are world coordinates in meters (the map's frame). degrees is the heading to face on arrival.
        With relative=True, x is forward and y is left from where the robot stands, and degrees is a turn.

            move_to(x=2, relative=True)               # 2 m forward
            move_to(degrees=90, relative=True)        # turn left 90 degrees in place
            move_to(x=3.2, y=-0.5)                    # go to world (3.2, -0.5)
        """
        x, y = float(x), float(y)
        degrees = None if degrees is None else float(degrees)
        tf = self.tfbuffer.get("world", "base_link", forward_tolerance=_POSE_TIMEOUT)
        if tf is None:
            return "Failed to get the position of the robot."
        goal = goal_pose(tf.to_pose(), x, y, degrees, relative)
        self._navigation.set_goal(goal)
        outcome = self._wait_for_goal()
        tf = self.tfbuffer.get("world", "base_link")
        now = "unknown" if tf is None else pose_text(tf.to_pose())
        return f"{outcome}. Robot is at {now}; goal was {pose_text(goal)}."

    def _wait_for_goal(self, timeout: float = 120.0, settle: float = 2.0) -> str:
        time.sleep(1.0)
        deadline = time.monotonic() + timeout
        idle_since: float | None = None
        while time.monotonic() < deadline:
            if self._navigation.is_goal_reached():
                return "Navigation goal reached"
            if self._navigation.get_state() == NavigationState.FOLLOWING_PATH:
                idle_since = None
            elif idle_since is None:
                idle_since = time.monotonic()
            elif time.monotonic() - idle_since > settle:
                reason = self._navigation.get_goal_cancel_reason()
                if reason is not None:
                    outcome = "cancelled" if self._navigation.is_goal_cancelled() else "failed"
                    return f"Navigation {outcome}: {reason}"
                return "Navigation was cancelled or failed"
            time.sleep(0.1)
        return "Navigation timed out"

    @skill
    def wait(self, seconds: float) -> str:
        """Wait for a number of seconds."""
        time.sleep(float(seconds))
        return f"Waited {seconds} s."

    @skill
    def current_time(self) -> str:
        """The current date and time."""
        return str(datetime.datetime.now())
