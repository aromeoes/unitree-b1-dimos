# Unitree B1 for DimOS

A DimOS Desktop app and the DimOS code behind it for a Unitree B1: drive it with WASD, watch its camera with object
detection and its 3D map, make it follow a person, run moves ("dances") made from its body-pose commands, chat with
an agent that controls it, and find out whether a misbehaving stock remote or the robot itself is at fault. Every
feature runs in a MuJoCo simulation of the B1 first.

![The app driving the simulated B1](docs/media/app-simulation.png)

The person who drives the robot: start with [docs/checklist.md](docs/checklist.md).

Install in DimOS Desktop: `dimos-desktop install --name unitree-b1 https://github.com/aromeoes/unitree-b1-dimos`, then
`tools/fetch_dim_app.sh` in the app's folder: it fetches [dim-app](https://github.com/jeff-hykin/dim-app), the page's
Desktop SDK, which is not in this repo because it is not licensed for redistribution.

## What is in it

| Part | Where | What it does |
|---|---|---|
| App | `dimos.yaml`, `icon.svg`, `frontend/` | static Desktop app in Tulipulation's look: start / stop the robot software, camera, 3D map, keyboard drive with a deadman, posture, body pose, dances, E-STOP, agent chat, perception list, follow, click to go, remote check |
| Connection | `src/unitree_b1/connection.py`, `link.py` | `B1Connection`: cmd_vel and app commands to the relay at 50 Hz, robot state back (odometry, joints, battery, the remote's raw bytes); E-STOP latches until RELEASE |
| Relay | `src/unitree_b1/relay/` | runs on the B1's own computer, between DimOS and Unitree's legacy SDK (high level); `--monitor` never sends anything to the robot, motion only with `--allow-motion`, 0.5 m/s cap, holds a stop when DimOS goes quiet |
| Simulation | `src/unitree_b1/sim/` | the relay's logic over a simulated B1 (`emulator.py`, with injectable faults and packet loss), a MuJoCo office with the B1's meshes, head camera, Mid-360 lidar and a walking person |
| Perception, follow | `perception.py`, `preview.py`, `camera.py` | YOLO with tracking, person follower, JPEG preview for the page, any OpenCV video source as camera |
| Agent | `skills.py`, `chat.py`, `blueprints.py` | B1 skills for DimOS's agent, the chat stream the page shows |
| Moves | `dances.py` | wiggle, nod, look around, squat, circle, twist, spin, party: the B1 SDK has no dances, so these are body-pose sequences |
| Blueprints | `blueprints.py` (entry points in `pyproject.toml`) | `unitree-b1.sim-basic`, `sim`, `sim-agentic`, `real-basic`, `real`, `real-agentic` |

## Try it on this machine

DimOS is the checkout next to the app (`../dimos`, with this package installed editable in its `.venv`); dim-app is
fetched once with `tools/fetch_dim_app.sh`.

```sh
desktop/run.sh start     # a private Desktop on http://127.0.0.1:5605 (own home and zenoh hub); /apps/unitree-b1/
desktop/run.sh stop      # stops it and its own robot run, nothing else
../dimos/.venv/bin/python -m pytest tests                       # unit tests
../dimos/.venv/bin/python tools/app_check.py --steps load,start,camera,map,drive,deadman,dance,goal,estop,posture,follow,remote,stop
../dimos/.venv/bin/python tools/app_check.py --mode real --host 127.0.0.1 --steps load,start,drive,stop   # REAL blueprint against
../dimos/.venv/bin/python -m unitree_b1.sim.emulator --allow-motion --loss 0.05 --latency-ms 40          # this emulator
```

`tools/app_check.py` drives the page in headless Chromium the way a person would (keys, clicks) and checks the
result against the simulator's ground truth. `--fault flip|offset|reverse|drift` picks the remote check's fault.

## Status (2026-12-11)

Verified in simulation through the page: start and stop through Desktop, camera with detections (5 to 6 fps), map and
lidar, WASD (0.75 m in 2.5 s at 0.3 m/s, 58 degrees in 2 s), deadman (driving page killed mid-key: stopped within
1.5 s), dances, lie down and stand up, E-STOP while following (nothing moves until RELEASE), follow person, click to
go, remote check verdicts for all four injected faults, agent chat (answers, dances and follows on request). The REAL
blueprint was run through the page against the emulator with 5 % packet loss and 40 ms latency.

Not done yet: anything on the real B1, anything on a Mac.

![The remote check after recording five forward pushes](docs/media/remote-check.png)

## Known limits

| Limit | Why | Way out |
|---|---|---|
| Someone who walks past stays in the map as an obstacle, so a goal can be refused | `PGOVoxelMapper` keeps every point (the same stack as DimOS's `unitree_go2` blueprint) | DimOS's `RayTracingVoxelMap` clears moving things, but it is a Rust module built with nix: untried on a Mac |
| The real B1 has no camera, map, follow or click to go in the app | no camera stream address and no lidar on the friend's B1 yet | set the camera URL in Robot settings once its stream is known; a lidar for the map |
| The remote check may get no data in listen-only mode | Unitree's high-level controller may answer only when it receives commands | the relay prints `sdk N Hz` and the page says "Relay up, no data from the robot"; the checklist says what to do |
| The agent needs the OpenAI key in DimOS's environment | Desktop does not pass its own environment to the DimOS gateway | `OPENAI_API_KEY` in the `.env` of the DimOS checkout (DimOS's CLI reads it; not yet tried from the page) |
| The agent on the real robot needs internet | the B1's Wi-Fi has none | a second connection on the Mac (USB tethering) |
