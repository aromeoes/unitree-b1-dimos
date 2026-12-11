# Working on the Unitree B1 app

Read `README.md` first: what the parts are and how to run them. This file is how to change them.

## Layout

| Path | What | Change it when |
|---|---|---|
| `frontend/index.html` | the page: layout and CSS (Tulipulation's Paper look, no external fonts) | anything visible |
| `frontend/app.js` | page logic: run state, subscriptions, drive, E-STOP, dances, chat, remote check verdicts; `window.b1App` is a read-only hook for checks | behaviour of the page |
| `frontend/bus.js` | zenoh topics through dim-app: `subscribe`, `send`, deadman `publisher`, `prepare` (declare publishers before their first message) | a new topic |
| `frontend/map3d.js` | three.js map: clouds, robot from the OBJ meshes and joint states, path, goal, click to go | the 3D view |
| `frontend/vendor/` | three.js r170 (MIT, in git) and dim-app 0.26.0 (not in git: `tools/fetch_dim_app.sh` fetches it) | never by hand; a new dim-app version: the script's default tag |
| `dimos.yaml` | the app's contract with Desktop: every gateway call and zenoh key it uses | the page calls something new |
| `src/unitree_b1/` | the DimOS side (modules, blueprints, relay, simulation) | see README's table |
| `tests/` | unit tests (`tests/app/browser.py` is the CDP driver the page check uses) | any logic change |
| `tools/app_check.py` | the page check, step by step against the simulator's ground truth | a new feature in the page |
| `desktop/` | a private Desktop and zenoh hub for testing on a shared machine | rarely |
| `docs/checklist.md` | what the person with the robot does, step by step | a label, a step or a default changes |

## How to try a change

- Page: Desktop serves `frontend/` straight from the folder: reload the page.
- DimOS modules: restart the run (Stop, Start in the page, or `dimos run unitree-b1.sim` in a terminal).
- Then `../dimos/.venv/bin/python -m pytest tests`, `ruff check` and `ruff format` (line length 120), and the page
  check steps that cover the change. Look at the screenshots it writes (`--shots`).

## Rules

- Nothing moves the robot without a person's action: command topics are published only from a control the person
  holds or clicks, the drive publisher has the gateway's deadman, and the relay holds a stop when DimOS goes quiet.
- E-STOP latches: once on, only RELEASE (`B1Connection.release`) clears it. Driving, dances, poses and standing up
  are refused while it holds; lying down and damping still work. Keep it that way.
- Each mode has its own zenoh domain (`b1-sim`, `b1-real`); `zenoh_shm` is off (`B1_GLOBALS`) because shared memory
  needs more locked memory than these machines allow.
- The relay runs on the robot with its Python 3.8 and Unitree's `robot_interface` binding: keep `relay/` free of
  DimOS imports and of syntax newer than 3.8.
- Default relay address is `192.168.12.1`, the computer that makes the B1's Wi-Fi.
- When a label, a step or a default in the page changes, change `docs/checklist.md` too.
- The repo is public (github.com/aromeoes/unitree-b1-dimos): no keys, no private addresses or names, no pictures
  of people, nothing that is not ours to share (dim-app stays out of git).
- Docs and labels in English, no em dashes.
