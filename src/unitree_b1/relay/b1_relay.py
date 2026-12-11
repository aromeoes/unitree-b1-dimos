#!/usr/bin/env python3
"""B1 relay: runs on the B1's own Linux computer and bridges DimOS to Unitree's high level SDK.

Copy this folder (b1_relay.py, core.py, protocol.py) to the robot and run it with the robot's Python 3.8 and
Unitree's ``robot_interface`` binding (unitree_legged_sdk v3.8.3, branch B1, ``lib/python/arm64`` or ``amd64``).

    python3 b1_relay.py --monitor                 # listen only: never sends anything to the robot
    python3 b1_relay.py                           # keeps the link up with neutral commands, no motion
    python3 b1_relay.py --allow-motion            # forwards DimOS's motion commands (capped at 0.5 m/s)

Stop it with Ctrl+C. Read the checklist before the first run: the robot standing on flat ground, nobody near it, the
remote in someone's hand.
"""

from __future__ import annotations

import argparse
import glob
import os
import sys
import time
from typing import Optional

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import protocol as p  # noqa: E402
from core import Backend, RelayCore, run_forever  # noqa: E402

HIGHLEVEL = 0xEE


def _find_sdk(explicit: Optional[str]) -> str:
    candidates = [explicit] if explicit else []
    home = os.path.expanduser("~")
    for pattern in (
        "unitree_legged_sdk*/lib/python/arm64",
        "unitree_legged_sdk*/lib/python/amd64",
        "*/unitree_legged_sdk*/lib/python/arm64",
        "*/unitree_legged_sdk*/lib/python/amd64",
        "Unitree/sdk/unitree_legged_sdk*/lib/python/arm64",
        "Unitree/sdk/unitree_legged_sdk*/lib/python/amd64",
    ):
        candidates.extend(sorted(glob.glob(os.path.join(home, pattern))))
    for path in candidates:
        if path and glob.glob(os.path.join(path, "robot_interface*.so")):
            return path
    raise SystemExit(
        "Cannot find Unitree's robot_interface binding. Pass --sdk-lib /path/to/unitree_legged_sdk/lib/python/arm64 "
        "(B1 branch, v3.8.3)."
    )


class SdkBackend(Backend):
    """Unitree's legacy SDK, high level, as the old DimOS relay and Unitree's example_walk use it."""

    def __init__(self, sdk, sdk_ip: str, sdk_port: int, local_port: int) -> None:  # type: ignore[no-untyped-def]
        self.sdk = sdk
        self.udp = sdk.UDP(HIGHLEVEL, local_port, sdk_ip, sdk_port)
        self.cmd = sdk.HighCmd()
        self.state = sdk.HighState()
        self.udp.InitCmdData(self.cmd)
        self._last_signature = None

    def recv(self) -> Optional[p.State]:
        self.udp.Recv()
        self.udp.GetRecv(self.state)
        s = self.state
        # The binding does not say whether a packet arrived: raw IMU samples change every message.
        signature = (
            tuple(s.imu.gyroscope),
            tuple(s.imu.accelerometer),
            tuple(s.imu.quaternion),
            tuple(s.wirelessRemote),
        )
        if signature == self._last_signature or not any(signature[2]):
            return None
        self._last_signature = signature
        cells = [v for v in list(s.bms.cell_vol) if v > 0]
        temps = [t for t in list(s.bms.BQ_NTC) + list(s.bms.MCU_NTC)]
        return p.State(
            mode=s.mode,
            gait=s.gaitType,
            position=tuple(s.position),
            velocity=tuple(s.velocity),
            yaw_speed=s.yawSpeed,
            body_height=s.bodyHeight,
            foot_raise=s.footRaiseHeight,
            quaternion=tuple(s.imu.quaternion),
            gyro=tuple(s.imu.gyroscope),
            accel=tuple(s.imu.accelerometer),
            rpy=tuple(s.imu.rpy),
            imu_temp=s.imu.temperature,
            foot_force=tuple(s.footForce),
            soc=s.bms.SOC,
            bms_status=s.bms.bms_status,
            current_ma=s.bms.current,
            cycle=s.bms.cycle,
            cell_min_mv=min(cells) if cells else 0,
            cell_max_mv=max(cells) if cells else 0,
            bms_temp_max=max(temps) if temps else 0,
            motor_temp=[s.motorState[i].temperature for i in range(12)],
            motor_q=[s.motorState[i].q for i in range(12)],
            motor_tau=[s.motorState[i].tauEst for i in range(12)],
            remote_raw=bytes(bytearray(int(b) & 0xFF for b in s.wirelessRemote)),
        )

    def send(self, cmd: p.Command) -> None:
        c = self.cmd
        c.mode = cmd.mode
        c.gaitType = cmd.gait
        c.speedLevel = cmd.speed_level
        c.footRaiseHeight = cmd.foot_raise
        c.bodyHeight = cmd.body_height
        c.euler = [cmd.roll, cmd.pitch, cmd.yaw]
        c.velocity = [cmd.vx, cmd.vy]
        c.yawSpeed = cmd.wz
        c.reserve = 0
        self.udp.SetSend(c)
        self.udp.Send()


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--port", type=int, default=p.DEFAULT_PORT, help="UDP port DimOS talks to")
    parser.add_argument("--monitor", action="store_true", help="never send anything to the robot")
    parser.add_argument("--allow-motion", action="store_true", help="forward DimOS's motion commands")
    parser.add_argument("--max-speed", type=float, default=0.5, help="m/s cap, forward / back / sideways")
    parser.add_argument("--max-yaw-speed", type=float, default=0.6, help="rad/s cap")
    parser.add_argument("--sdk-ip", default="192.168.123.220", help="B1 high level controller")
    parser.add_argument("--sdk-port", type=int, default=8082)
    parser.add_argument("--local-port", type=int, default=8080)
    parser.add_argument("--sdk-lib", default=None, help="folder with robot_interface*.so")
    args = parser.parse_args()

    sys.path.insert(0, _find_sdk(args.sdk_lib))
    import robot_interface as sdk  # type: ignore[import-not-found]  # noqa: E402

    backend = SdkBackend(sdk, args.sdk_ip, args.sdk_port, args.local_port)
    core = RelayCore(
        backend,
        port=args.port,
        allow_motion=args.allow_motion,
        monitor_only=args.monitor,
        max_speed=args.max_speed,
        max_yaw_speed=args.max_yaw_speed,
        log=lambda line: print(time.strftime("%H:%M:%S ") + line, flush=True),
    )
    mode = "MONITOR (never sends)" if args.monitor else ("MOTION ALLOWED" if args.allow_motion else "no motion")
    print("B1 relay on udp %s:%d, %s, robot %s:%d" % (core.address[0], core.address[1], mode, args.sdk_ip,
                                                      args.sdk_port), flush=True)  # fmt: skip
    run_forever(core)


if __name__ == "__main__":
    main()
