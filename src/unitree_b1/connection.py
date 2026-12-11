"""B1Connection: the Unitree B1 as a DimOS module.

It talks to the B1 relay (on the robot) or to the emulator (simulation) with the same UDP protocol, and publishes
what GO2Connection publishes (odom, odometry, tf, joint_state), so the Go2 stack (voxel map, planner, movement
manager, perception, agent skills) works on top of it unchanged. Camera and lidar come from separate modules: the
simulated world in simulation; on the real robot, whatever sensors are fitted (the stock B1 has no lidar).

Control, in priority order, at 50 Hz:

1. ``emergency_stop``: zero velocity, standing, until the next explicit command;
2. a mode change (stand up, lie down, damping, recovery), held for its duration;
3. a dance (body poses, see dances.py);
4. ``cmd_vel`` (teleop and the planner, through MovementManager): walk while it is fresh; 0.3 s without it stops
   the robot (deadman), so a frozen browser or planner cannot leave it walking;
5. otherwise stand still (force stand, neutral pose), or only listen (ping) while DimOS has never had control.
"""

from __future__ import annotations

import json
import math
import threading
import time
from typing import Any

from reactivex.disposable import Disposable

from dimos.agents.annotation import skill
from dimos.core.core import rpc
from dimos.core.module import Module, ModuleConfig
from dimos.core.stream import In, Out
from dimos.msgs.geometry_msgs.Pose import Pose
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.nav_msgs.Odometry import Odometry
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.raw.std_msgs.Bool import Bool
from dimos.msgs.std_msgs.String import String
from dimos.msgs.tf2_msgs.TFMessage import TFMessage
from dimos.utils.logging_config import setup_logger

from unitree_b1.dances import DANCES, dance_command
from unitree_b1.link import B1Link
from unitree_b1.relay import protocol as p

logger = setup_logger()

JOINT_NAMES = [f"{leg}_{part}_joint" for leg in ("FR", "FL", "RR", "RL") for part in ("hip", "thigh", "calf")]

# Head camera (head_camera_1 in Unitree's URDF), from the trunk centre.
CAMERA_XYZ = (0.48883, 0.0, 0.0255)

ESTOPPED = "E-STOP is on: the operator must press RELEASE in the app first."

MODE_ACTIONS = {
    "stand_up": (p.MODE_STAND_UP, 2.5),
    "lie_down": (p.MODE_STAND_DOWN, 2.5),
    "damping": (p.MODE_DAMPING, 1.5),
    "recovery": (p.MODE_RECOVERY, 3.0),
}


class B1ConnectionConfig(ModuleConfig):
    host: str | None = None  # the relay on the robot, or the emulator; None: --robot-ip, else default_host
    default_host: str = "192.168.12.1"  # the computer that makes the B1's Wi-Fi, where the relay runs
    port: int = p.DEFAULT_PORT
    rate: float = 50.0
    max_speed: float = 0.5  # m/s, forward, back and sideways (the relay has its own cap too)
    max_yaw_speed: float = 0.6  # rad/s
    cmd_vel_timeout: float = 0.3  # deadman
    status_rate: float = 10.0
    odom_frame_id: str = "world"
    publish_tf: bool = True


class B1Connection(Module):
    config: B1ConnectionConfig

    cmd_vel: In[Twist]
    b1_command: In[String]  # JSON actions from the app: {"action": "dance", "name": "wiggle"}, ...

    odom: Out[PoseStamped]
    odometry: Out[Odometry]
    tf: Out[TFMessage]
    joint_state: Out[JointState]
    b1_status: Out[String]  # JSON, status_rate Hz: what the app shows
    stop_movement: Out[Bool]  # on E-STOP: the planner and the person follower drop their goal

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._lock = threading.RLock()
        self._link: B1Link | None = None
        self._stop_event = threading.Event()
        self._thread: threading.Thread | None = None
        self._twist: Twist | None = None
        self._twist_time = -1e9
        self._has_control = False
        self._estopped = False
        self._action: tuple[str, int, float] | None = None  # name, mode, until
        self._dance: tuple[str, float] | None = None  # name, start
        self._pose = (0.0, 0.0, 0.0, 0.0)  # roll, pitch, yaw, height, held while standing
        self._lying = False
        self._walk_until = 0.0
        self._last_state_seq = -1
        self._last_status = 0.0
        self._events: list[str] = []
        self._last_cmd = p.Command()

    # -- lifecycle --------------------------------------------------------------------------------------------------

    @rpc
    def start(self) -> None:
        super().start()
        self._host = self.config.host or self.config.g.robot_ip or self.config.default_host
        self._link = B1Link(self._host, self.config.port, rate=self.config.rate).start()
        self.register_disposable(Disposable(self.cmd_vel.subscribe(self._on_cmd_vel)))
        self.register_disposable(Disposable(self.b1_command.subscribe(self._on_b1_command)))
        self._stop_event.clear()
        self._thread = threading.Thread(target=self._worker, name="b1-connection", daemon=True)
        self._thread.start()
        logger.info("B1 connection", host=self._host, port=self.config.port)

    @rpc
    def stop(self) -> None:
        self._stop_event.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
        if self._link is not None:
            self._link.stop(send_stop=self._has_control)
            self._link = None
        super().stop()

    # -- inputs -----------------------------------------------------------------------------------------------------

    def _on_cmd_vel(self, twist: Twist) -> None:
        values = (twist.linear.x, twist.linear.y, twist.angular.z)
        if not all(math.isfinite(v) for v in values):
            return
        with self._lock:
            if self._estopped:
                return  # E-STOP holds until release(): no driver (keyboard, follower, planner) undoes it
            moving = any(abs(v) > 1e-3 for v in values)
            if moving and self._dance is not None:
                self._event("dance stopped: driving")
                self._dance = None
            if moving:
                self._has_control = True
            self._twist = twist
            self._twist_time = time.monotonic()

    def _on_b1_command(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
            action = data.get("action", "")
        except (ValueError, AttributeError):
            logger.warning("bad b1_command", data=getattr(msg, "data", None))
            return
        if action == "dance":
            self.dance(str(data.get("name", "")))
        elif action == "stop_dance":
            self.stop_dance()
        elif action in MODE_ACTIONS:
            self.mode_action(action)
        elif action == "stand":
            self.stand()
        elif action == "pose":
            self.body_pose(
                float(data.get("roll", 0.0)), float(data.get("pitch", 0.0)), float(data.get("yaw", 0.0)),
                float(data.get("height", 0.0)),
            )  # fmt: skip
        elif action == "estop":
            self.emergency_stop()
        elif action == "release":
            self.release()
        elif action in ("follow", "stop_follow"):
            pass  # B1PersonFollow's
        elif action == "speed":
            self.set_speed_limits(float(data.get("max_speed", self.config.max_speed)),
                                  float(data.get("max_yaw_speed", self.config.max_yaw_speed)))  # fmt: skip
        else:
            logger.warning("unknown b1_command", action=action)

    # -- actions (rpc) ----------------------------------------------------------------------------------------------

    @rpc
    def emergency_stop(self) -> str:
        """Stop now: zero velocity, standing (or lying, if it was), dance, goal and following cancelled. It holds
        until release(): nothing else (driving, dances, standing up) undoes it; lying down and damping still work."""
        with self._lock:
            self._estopped = True
            self._dance = None
            self._action = None
            self._twist = None
            self._has_control = True
        self.stop_movement.publish(Bool(True))
        self._event("emergency stop")
        return "Stopped. The robot holds still until the operator presses RELEASE in the app."

    @rpc
    def release(self) -> str:
        """Give the robot back: DimOS stops commanding it (the relay keeps the link up). Use the remote after this."""
        with self._lock:
            self._has_control = False
            self._estopped = False
            self._dance = None
            self._action = None
            self._twist = None
        self._event("released control")
        return "Released."

    @rpc
    def mode_action(self, name: str) -> str:
        if name not in MODE_ACTIONS:
            return f"Unknown action {name!r}; known: {', '.join(MODE_ACTIONS)}"
        mode, seconds = MODE_ACTIONS[name]
        with self._lock:
            if self._estopped and mode not in (p.MODE_STAND_DOWN, p.MODE_DAMPING):
                return ESTOPPED
            self._dance = None
            self._twist = None
            self._has_control = True
            self._action = (name, mode, time.monotonic() + seconds)
            if mode in (p.MODE_STAND_DOWN, p.MODE_DAMPING):
                self._lying = True
            elif mode in (p.MODE_STAND_UP, p.MODE_RECOVERY):
                self._lying = False
            self._pose = (0.0, 0.0, 0.0, 0.0)
        self._event(name.replace("_", " "))
        return f"{name.replace('_', ' ').capitalize()} started."

    @rpc
    def stand(self) -> str:
        """Stand still with a neutral body pose."""
        with self._lock:
            if self._lying:
                return "The robot is lying down: stand up first."
            if self._estopped:
                return ESTOPPED
            self._dance = None
            self._has_control = True
            self._pose = (0.0, 0.0, 0.0, 0.0)
        return "Standing."

    @rpc
    def body_pose(self, roll: float = 0.0, pitch: float = 0.0, yaw: float = 0.0, height: float = 0.0) -> str:
        with self._lock:
            if self._lying:
                return "The robot is lying down: stand up first."
            if self._estopped:
                return ESTOPPED
            self._dance = None
            self._has_control = True
            self._pose = (
                max(-p.ROLL_MAX, min(p.ROLL_MAX, roll)), max(-p.PITCH_MAX, min(p.PITCH_MAX, pitch)),
                max(-p.YAW_MAX, min(p.YAW_MAX, yaw)), max(-p.BODY_HEIGHT_MAX, min(p.BODY_HEIGHT_MAX, height)),
            )  # fmt: skip
        return "Body pose set."

    @rpc
    def dance(self, name: str) -> str:
        if name not in DANCES:
            return f"Unknown dance {name!r}; known: {', '.join(DANCES)}"
        with self._lock:
            if self._lying:
                return "The robot is lying down: stand up first."
            if self._estopped:
                return ESTOPPED
            self._twist = None
            self._has_control = True
            self._dance = (name, time.monotonic())
        self._event(f"dance {name}")
        return f"Dancing {DANCES[name].title} ({DANCES[name].seconds:.0f} s)."

    @rpc
    def stop_dance(self) -> str:
        with self._lock:
            self._dance = None
        return "Dance stopped."

    @rpc
    def set_speed_limits(self, max_speed: float, max_yaw_speed: float) -> str:
        self.config.max_speed = max(0.05, min(1.0, max_speed))
        self.config.max_yaw_speed = max(0.1, min(p.WZ_MAX, max_yaw_speed))
        return f"Speed limits {self.config.max_speed:.2f} m/s, {self.config.max_yaw_speed:.2f} rad/s."

    @rpc
    def status(self) -> dict[str, Any]:
        return self._status_dict()

    # -- skills (the agent) -----------------------------------------------------------------------------------------

    @skill
    def b1_dance(self, name: str) -> str:
        """Make the Unitree B1 dance in place. It needs about 1.5 m of free space around it.

        Args:
            name: one of wiggle, nod, look_around, squat, circle, twist, spin, party
        """
        result = self.dance(name)
        if result.startswith("Dancing"):
            time.sleep(DANCES[name].seconds)
            return f"Finished the {DANCES[name].title} dance."
        return result

    @skill
    def b1_stand_up(self) -> str:
        """Make the B1 stand up from lying down."""
        return self.mode_action("stand_up")

    @skill
    def b1_lie_down(self) -> str:
        """Make the B1 lie down (sit) on the ground. Movement commands are ignored until it stands up again."""
        return self.mode_action("lie_down")

    @skill
    def b1_body_pose(self, roll_deg: float = 0.0, pitch_deg: float = 0.0, yaw_deg: float = 0.0) -> str:
        """Tilt the B1's body while standing in place (look up/down, lean, turn the body). Max 17 degrees roll and
        pitch, 34 degrees yaw. All zeros returns to neutral.
        """
        return self.body_pose(math.radians(roll_deg), math.radians(pitch_deg), math.radians(yaw_deg))

    @skill
    def b1_stop(self) -> str:
        """Stop the B1 immediately (it stays where it is)."""
        return self.emergency_stop()

    # -- control loop -----------------------------------------------------------------------------------------------

    def _event(self, text: str) -> None:
        with self._lock:
            self._events.append(f"{time.strftime('%H:%M:%S')} {text}")
            del self._events[:-20]
        logger.info("B1", what=text)

    def _decide(self, now: float) -> p.Command | None:
        """The command to send now, or None to only listen."""
        with self._lock:
            if not self._has_control:
                return None
            if self._estopped:
                mode = p.MODE_STAND_DOWN if self._lying else p.MODE_FORCE_STAND
                return p.Command(flags=p.CMD_MOTION, mode=mode)
            if self._action is not None:
                name, mode, until = self._action
                if now < until:
                    return p.Command(flags=p.CMD_MOTION, mode=mode)
                self._action = None
            if self._lying:
                return p.Command(flags=p.CMD_MOTION, mode=p.MODE_STAND_DOWN)
            if self._dance is not None:
                name, start = self._dance
                cmd = dance_command(name, now - start)
                if cmd is not None:
                    return cmd
                self._dance = None
                self._event(f"dance {name} done")
            twist = self._twist
            fresh = twist is not None and now - self._twist_time < self.config.cmd_vel_timeout
            if fresh:
                assert twist is not None
                vx = max(-self.config.max_speed, min(self.config.max_speed, twist.linear.x))
                vy = max(-self.config.max_speed, min(self.config.max_speed, twist.linear.y))
                wz = max(-self.config.max_yaw_speed, min(self.config.max_yaw_speed, twist.angular.z))
                if abs(vx) > 1e-3 or abs(vy) > 1e-3 or abs(wz) > 1e-3:
                    self._walk_until = now + 1.0
                    return p.Command(flags=p.CMD_MOTION, mode=p.MODE_WALK, gait=p.GAIT_TROT, vx=vx, vy=vy, wz=wz)
            if now < self._walk_until:  # settle: walk mode at zero for a second before standing
                return p.Command(flags=p.CMD_MOTION, mode=p.MODE_WALK, gait=p.GAIT_TROT)
            roll, pitch, yaw, height = self._pose
            return p.Command(
                flags=p.CMD_MOTION, mode=p.MODE_FORCE_STAND, roll=roll, pitch=pitch, yaw=yaw, body_height=height
            )

    def _worker(self) -> None:
        period = 1.0 / self.config.rate
        next_tick = time.monotonic()
        while not self._stop_event.is_set():
            try:
                self._tick(period)
            except Exception:
                logger.exception(
                    "B1 control loop error"
                )  # keep looping: a dead loop would leave the relay holding a stop
            next_tick += period
            delay = next_tick - time.monotonic()
            if delay > 0:
                self._stop_event.wait(delay)
            else:
                next_tick = time.monotonic()

    def _tick(self, period: float) -> None:
        now = time.monotonic()
        link = self._link
        if link is None:
            return
        cmd = self._decide(now)
        if cmd is None:
            link.ping()
        else:
            link.set_command(cmd)
        self._last_cmd = cmd or p.Command(flags=p.CMD_PING)
        state = link.state
        if state is not None and state.seq != self._last_state_seq:
            self._last_state_seq = state.seq
            self._publish_state(state)
        if now - self._last_status >= 1.0 / self.config.status_rate:
            self._last_status = now
            self.b1_status.publish(String(json.dumps(self._status_dict())))

    def _publish_state(self, state: p.State) -> None:
        ts = time.time()
        w, x, y, z = state.quaternion
        if not all(math.isfinite(v) for v in (w, x, y, z)) or (w, x, y, z) == (0.0, 0.0, 0.0, 0.0):
            return
        with self._lock:
            if state.mode in (p.MODE_STAND_DOWN, p.MODE_DAMPING) and self._action is None and not self._has_control:
                self._lying = True
        orientation = Quaternion(x, y, z, w)
        position = Vector3(state.position[0], state.position[1], state.body_height)
        frame = self.config.odom_frame_id
        pose = PoseStamped(ts=ts, frame_id=frame, position=position, orientation=orientation)
        twist = Twist(Vector3(state.velocity[0], state.velocity[1], 0.0), Vector3(0.0, 0.0, state.yaw_speed))
        self.odometry.publish(
            Odometry(ts=ts, frame_id=frame, child_frame_id="base_link", pose=Pose(position, orientation), twist=twist)
        )
        self.joint_state.publish(
            JointState(ts=ts, frame_id="base_link", name=list(JOINT_NAMES), position=list(state.motor_q[:12]),
                       effort=list(state.motor_tau[:12]))
        )  # fmt: skip
        if self.config.publish_tf:
            self.tf.publish(
                TFMessage(
                    Transform.from_pose("base_link", pose),
                    Transform(
                        translation=Vector3(*CAMERA_XYZ),
                        rotation=Quaternion(0.0, 0.0, 0.0, 1.0),
                        frame_id="base_link",
                        child_frame_id="camera_link",
                        ts=ts,
                    ),
                    Transform(
                        translation=Vector3(0.0, 0.0, 0.0),
                        rotation=Quaternion(-0.5, 0.5, -0.5, 0.5),
                        frame_id="camera_link",
                        child_frame_id="camera_optical",
                        ts=ts,
                    ),
                )  # fmt: skip
            )
        self.odom.publish(pose)

    def _status_dict(self) -> dict[str, Any]:
        link = self._link
        state = link.state if link is not None else None
        connected = link is not None and link.connected()
        with self._lock:
            dance = self._dance
            action = self._action
            out: dict[str, Any] = {
                "connected": connected,
                "host": getattr(self, "_host", self.config.host),
                "port": self.config.port,
                "has_control": self._has_control,
                "estopped": self._estopped,
                "lying": self._lying,
                "dance": dance[0] if dance else None,
                "dance_progress": (
                    min(1.0, (time.monotonic() - dance[1]) / DANCES[dance[0]].seconds) if dance else None
                ),
                "action": action[0] if action else None,
                "max_speed": self.config.max_speed,
                "max_yaw_speed": self.config.max_yaw_speed,
                "sent": {
                    "mode": p.MODE_NAMES.get(self._last_cmd.mode, str(self._last_cmd.mode)),
                    "flags": self._last_cmd.flags,
                    "vx": self._last_cmd.vx,
                    "vy": self._last_cmd.vy,
                    "wz": self._last_cmd.wz,
                },  # fmt: skip
                "events": list(self._events),
            }
        if link is not None:
            out["rtt_ms"] = link.rtt_ms
            out["packets"] = dict(zip(("sent", "received"), link.counters(), strict=True))
        if state is not None:
            remote = state.remote
            out.update(
                {
                    "flags": state.flag_names(),
                    "simulated": bool(state.flags & p.ST_SIMULATED),
                    "mode": p.MODE_NAMES.get(state.mode, str(state.mode)),
                    "mode_id": state.mode,
                    "gait": state.gait,
                    "position": list(state.position),
                    "velocity": [state.velocity[0], state.velocity[1], state.yaw_speed],
                    "body_height": state.body_height,
                    "rpy": list(state.rpy),
                    "soc": state.soc,
                    "current_ma": state.current_ma,
                    "cell_mv": [state.cell_min_mv, state.cell_max_mv],
                    "bms_temp": state.bms_temp_max,
                    "imu_temp": state.imu_temp,
                    "motor_temp": list(state.motor_temp),
                    "foot_force": list(state.foot_force),
                    "remote": {
                        "lx": remote.lx,
                        "ly": remote.ly,
                        "rx": remote.rx,
                        "ry": remote.ry,
                        "l2": remote.l2,
                        "buttons": remote.pressed(),
                        "active": remote.is_active(),
                    },  # fmt: skip
                    "relay": {"sdk_hz": state.sdk_rx_hz, "cmd_hz": state.cmd_rx_hz, "timeouts": state.timeouts},
                }
            )
        return out
