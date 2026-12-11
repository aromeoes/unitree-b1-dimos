"""Blueprints for the Unitree B1, simulated and real.

| name                   | what runs                                                                                     |
|------------------------|-----------------------------------------------------------------------------------------------|
| sim_basic              | simulated B1 (MuJoCo world + emulator), B1Connection, MovementManager: drive it                |
| sim                    | sim_basic + voxel map with loop closure, costmap, planner, explorer, YOLO, person following   |
| sim_agentic            | sim + the agent (OpenAI) with the B1's skills and MCP: talk to it with humancli or the app    |
| real_basic             | the real B1 through the relay on the robot: drive, dances, status, diagnostics                |
| real                   | real_basic + YOLO and person following on a camera stream (set camera_url)                     |
| real_agentic           | real + the agent                                                                               |

The real blueprints read the relay's address from ``--robot-ip`` (default 192.168.12.1, the computer that makes the B1's Wi-Fi).
Mapping on the real robot needs a lidar (the stock B1 has none); see the project's notes.
"""

from __future__ import annotations

from typing import Any

from dimos.agents.agent import Agent
from dimos.agents.mcp.mcp_server import McpServer
from dimos.core.coordination.blueprints import autoconnect
from dimos.core.global_config import global_config
from dimos.mapping.costmapper import CostMapper
from dimos.navigation.experimental.frontier_exploration.wavefront_frontier_goal_selector import (
    WavefrontFrontierExplorer,
)
from dimos.navigation.go2.loop_closure.module import PGOVoxelMapper
from dimos.navigation.go2.replanning_a_star.module import ReplanningAStarPlanner
from dimos.navigation.movement_manager.movement_manager import MovementManager
from dimos.visualization.vis_module import vis_module

from unitree_b1.camera import UrlCamera
from unitree_b1.chat import B1Chat
from unitree_b1.connection import B1Connection
from unitree_b1.perception import B1Perception, B1PersonFollow
from unitree_b1.preview import B1Preview
from unitree_b1.sim.module import CAMERA_INFO, B1SimWorld
from unitree_b1.skills import B1NavigationSkills

B1_GLOBALS: dict[str, Any] = {
    "robot_model": "unitree_b1",
    "robot_width": 0.6,  # 0.5 m body plus a margin
    "robot_rotation_diameter": 1.3,  # 1.1 m long
    "n_workers": 8,
    # Zenoh shared memory needs 64 MB of locked memory; below that (8 MB is a common default) camera frames, clouds
    # and maps silently never leave their worker, so the app sees none. Copies cost little at these rates.
    "zenoh_shm": False,
}

SYSTEM_PROMPT = """You are the assistant of a Unitree B1, a 50 kg industrial quadruped robot (1.1 m long, 0.6 m
tall), running DimOS. You talk with its operator. Answer briefly.

Safety: the B1 is heavy and strong. Move only when asked. The operator is watching the robot and has an E-STOP, so
a clear request ("do the nod dance", "follow me", "lie down") is the go-ahead: do it at once, without asking them to
confirm. Ask back only when the request is unclear (which person, where to). If the operator says stop, call b1_stop
at once. If the camera shows a person close to the robot, warn before a dance or a spin.

What you can do:
- Walk: move_to (map coordinates, or relative=True for "2 m forward"); begin_exploration / end_exploration to map
  the place on its own.
- Body: b1_stand_up, b1_lie_down, b1_body_pose (look up/down, lean), b1_dance (wiggle, nod, look_around, squat,
  circle, twist, spin, party). The B1 has no flips or acrobatics.
- See: what_do_you_see lists the objects the camera detects (people, chairs, plants, screens...).
- Follow: follow_person (optionally "the person in the red shirt"), stop_following_person.

The B1 needs about 1.5 m of free space around it to turn or dance.
"""


def _vis() -> Any:
    return vis_module(viewer_backend=global_config.viewer, rerun_config={"tf_axes": 0.5})


# -- simulation -----------------------------------------------------------------------------------------------------

sim_basic = autoconnect(
    _vis(),
    B1SimWorld.blueprint(),
    B1Connection.blueprint(host="127.0.0.1"),
    MovementManager.blueprint(),
    B1Preview.blueprint(),
).global_config(**B1_GLOBALS)

_mapping = autoconnect(
    PGOVoxelMapper.blueprint(emit_every=5),
    CostMapper.blueprint(),
    ReplanningAStarPlanner.blueprint(),
    WavefrontFrontierExplorer.blueprint(),
)

_perception = autoconnect(
    B1Perception.blueprint(),
    B1PersonFollow.blueprint(camera_vfov_deg=78.0),
)

sim = autoconnect(sim_basic, _mapping, _perception).global_config(**B1_GLOBALS)

_agent = autoconnect(
    McpServer.blueprint(),
    Agent.blueprint(system_prompt=SYSTEM_PROMPT),
    # DimOS's NavigationSkillContainer (go to named places) needs SpatialMemory (CLIP embeddings): left out for now
    B1NavigationSkills.blueprint(),
    B1Chat.blueprint(),
)

sim_agentic = autoconnect(sim, _agent).global_config(**B1_GLOBALS)

# -- the real robot: B1Connection finds the relay at --robot-ip, else 192.168.12.1 ------------------------------------

real_basic = autoconnect(
    _vis(),
    B1Connection.blueprint(),
    MovementManager.blueprint(),
).global_config(**B1_GLOBALS)

real = autoconnect(
    real_basic,
    UrlCamera.blueprint(camera_info=CAMERA_INFO),
    B1Preview.blueprint(),
    B1Perception.blueprint(),
    B1PersonFollow.blueprint(),
).global_config(**B1_GLOBALS)

real_agentic = autoconnect(real, _agent).global_config(**B1_GLOBALS)
