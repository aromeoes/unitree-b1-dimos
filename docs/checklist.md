# Unitree B1 with DimOS: checklist

Go through the parts in order and tick each step. Each part says what you should see. If you see something
else, stop there, take a screenshot and send it to the owner with the step number.

Parts 1 to 3 need no robot. Parts 4 and 5 are with the robot, standing on flat floor, the stock remote in your
hand all the time.

## Part 0. What you need

| What | Why |
|---|---|
| A Mac with Apple Silicon (M1 or newer) and macOS 15 or newer | DimOS does not install on Intel Macs or on macOS 14 |
| Internet on the Mac for Part 1 | the install downloads a few GB; the B1's Wi-Fi has no internet |
| 3 m x 3 m of clear, flat floor, and nobody within 2 m of the robot | for Parts 4 and 5 |
| The B1 charged, the name of its Wi-Fi (`Unitree_B1-` and a number) and its password (default `00000000`) | the Mac talks to the robot over it |
| An OpenAI API key (optional) | only for the agent chat |

The box on the robot's back (the Unitree "User Extension Dock") is not needed for any of this. Leave it as it is.

## Part 1. Install (once, on the Mac, with internet)

Not tried on a Mac yet: do this part with the owner on a call.

- [ ] 1. Install DimOS Desktop: open Terminal and run
  `curl -fsSL https://raw.githubusercontent.com/jeff-hykin/dimos-desktop-mirror/main/install.sh | bash`.
  The installer opens in the browser. Wait until it says DimOS is installed.
- [ ] 2. Install the B1 app: `dimos-desktop install --name unitree-b1 https://github.com/aromeoes/unitree-b1-dimos`.
  Then fetch the library its page needs: `~/.dimos/apps/unitree-b1/tools/fetch_dim_app.sh`. It prints
  `dim-app v0.26.0 in ... (31 files)`. Run it again after each update of the app.
- [ ] 3. Give DimOS the B1's robot code (with the owner): install this app's Python package into the DimOS that
  Desktop uses, `uv pip install --python <DimOS folder>/.venv/bin/python -e ~/.dimos/apps/unitree-b1`.
- [ ] 4. Optional, for the agent: put your OpenAI key in a file named `.env` in the DimOS folder, one line:
  `OPENAI_API_KEY=sk-...`. Keep this file to yourself.
- [ ] 5. Open Desktop (`dimos-desktop open`) and then the **Unitree B1** app.
  You see the app with SIMULATION selected and a **Start** button.

## Part 2. Rehearse in the simulator (no robot, about 20 minutes)

The simulator is a B1 in an office with desks, chairs and one person walking around. It behaves like the real
robot as far as the app can tell, so everything you learn here works the same in Part 5.

| # | Do | You should see |
|---|---|---|
| 1 | SIMULATION, press **Start** | in about 10 s the band says "B1 stand"; the camera shows the office; the 3D map fills in |
| 2 | Click once on the page, then hold **W** for 2 s and let go | the robot walks about half a metre and stops when you let go |
| 3 | Try **S** (back), **A** / **D** (turn), **Q** / **E** (sideways), **Space** (stop) | each moves as labelled, only while held |
| 4 | Dances tab, **Wiggle**, Start | the body rolls side to side for 6 s and the card shows progress |
| 5 | **Lie down**, then hold **W** | it lies down; W does nothing and the page tells you to stand up first. Then **Stand up** |
| 6 | Hold **W** and press **E-STOP** (or **Escape**) | it stops at once; the band turns red; W does nothing until you press **RELEASE** |
| 7 | Turn with A or D until the camera puts a box on the person; click **Follow** next to "person" in Perception | the robot follows the person; **Stop following** ends it |
| 8 | **Go to a point**, then click on mapped floor in the 3D map | the robot walks there. If it says "No way to get there", pick another spot |
| 9 | Agent (if you did Part 1 step 4): Robot settings, tick **chat with the robot (OpenAI)**, Stop, Start. Ask "What do you see?", then "Do the nod dance" | it answers with what the camera sees, then nods |
| 10 | Press **Stop** | the band says the robot is stopped |

## Part 3. Rehearse the remote check (no robot, 5 minutes)

This is how we find out why the B1 sometimes walks backwards or sideways with the stock remote. The app records
what the remote sends and what the robot does, and says which of the two is at fault. Here the simulator plays
the remote and a broken remote or robot, so you can see what each verdict looks like.

| # | Do | You should see |
|---|---|---|
| 1 | SIMULATION, Start. **Remote check** tab. Press **Monitor only: the remote drives** | the band says MONITOR ONLY: the app cannot move the robot, only the remote can |
| 2 | Pick the fault **Remote: forward sometimes arrives as backward**. Press **Remote START** | the simulated robot is ready to walk |
| 3 | **Record 20 s**. Drag the left stick pad straight up for 2 s and let go, 5 times | the verdict says PROBLEM, Remote: some forward pushes arrived as backward |
| 4 | Pick **Robot: walks the wrong way sometimes** and record again the same way | PROBLEM, Robot: it received forward and walked backward |
| 5 | Pick **Healthy B1**, press **Monitor only** again to turn it off, Stop | back to normal |

## Part 4. The robot, listening only (it will not move from the Mac)

With the owner on a call the first time. The robot needs a small program, the relay, on its own computer. The
relay passes messages between the app and Unitree's software on the robot.

- [ ] 1. B1 on, standing on flat floor. Join the Mac to the robot's Wi-Fi (`Unitree_B1-` and a number).
- [ ] 2. In Terminal: `ping 192.168.12.1`. You should get replies. Ctrl+C to stop.
- [ ] 3. Log in to the robot: `ssh unitree@192.168.12.1` (password `123`). Run these and send the owner what they
  print: `hostname -I`, `ping -c 2 192.168.123.220`, `find ~ -name 'robot_interface*.so'`, `python3 --version`.
  Then `exit`.
- [ ] 4. Copy the relay to the robot (from the Mac):
  `scp -r ~/.dimos/apps/unitree-b1/src/unitree_b1/relay unitree@192.168.12.1:b1_relay`.
  If step 3 found no `robot_interface`, the owner will help you build it first.
- [ ] 5. On the robot (`ssh` again): `cd b1_relay && python3 b1_relay.py --monitor`. It prints one line a second
  starting with `sdk`. Leave it running.
  - `sdk 50 Hz` (any number above 0): good, go on.
  - `sdk 0 Hz`: the robot only answers when it is spoken to. Ctrl+C, then run `python3 b1_relay.py` (no
    `--monitor`; it still never moves the robot). Check that the remote still walks the robot. If it does not,
    stop here and tell the owner.
- [ ] 6. In the app: **REAL B1**, Robot settings: relay address `192.168.12.1`, camera empty, agent off.
  **Start**. The band says "B1 stand" (or the robot's mode) with the battery, and the 3D robot moves its legs like
  the real one. "Relay up, no data from the robot" means step 5 showed `sdk 0 Hz`.
- [ ] 7. The remote check, for real: clear 3 m of floor in front of the robot. **Remote check** tab,
  **Record 20 s**. With the remote, push only the left stick straight forward for 2 s, let go, wait 2 s. Do it
  5 times. Read the verdict table and take a screenshot of it for the owner:
  - PROBLEM, Remote: the remote or its radio sends the wrong thing. Re-pair or replace the remote.
  - PROBLEM, Robot: the remote is fine and the robot walks wrong. That is for Unitree support (send them the
    screenshot).
  - CHECK lines: record again with more room, or tell the owner.
- [ ] 8. **Stop** in the app, Ctrl+C on the relay.

## Part 5. Drive from the Mac

The relay caps the speed at 0.5 m/s. Keep the remote in your hand, ready to stop the robot the way you always do.

- [ ] 1. On the robot: `cd b1_relay && python3 b1_relay.py --allow-motion`.
- [ ] 2. In the app: REAL B1, **Start**. Set **Speed** to 0.3 m/s.
- [ ] 3. Test the stop first: press **E-STOP**. The band turns red. Press **RELEASE**.
- [ ] 4. Hold **W** for 1 s, let go. It walks a little and stops. Then **S**, **A**, **D**, **Q**, **E**.
- [ ] 5. **Lie down**, **Stand up**. Then open **Body pose** and move the sliders a little.
- [ ] 6. Dances, one at a time, starting with **Nod**, then **Look around** and **Wiggle**. **Spin** needs 1.5 m of
  free space all around. The B1 has no built-in dances like the Go2: these moves are made from its body-pose
  commands.
- [ ] 7. Safety check: hold **W** at 0.3 m/s and, while it walks, turn the Mac's Wi-Fi off. The robot must stop
  within half a second. Turn Wi-Fi back on; press Start again if needed.
- [ ] 8. **Stop** in the app, Ctrl+C on the relay.

Not yet on the real robot: the camera (needs the address of the B1's head camera stream), follow person and object
recognition (they need the camera), the 3D map and going to a point (they need a lidar), and the agent (the Mac
needs internet as well as the robot's Wi-Fi, for example through the iPhone's USB tethering).

## If something goes wrong

| What you see | What to do |
|---|---|
| The robot does something you did not expect | E-STOP in the app (or Escape), or stop it with the remote |
| "No link to 192.168.12.1" | the relay is not running, or the Mac is not on the robot's Wi-Fi |
| "Relay up, no data from the robot" | see Part 4 step 5 |
| The page says it could not load its libraries | run `tools/fetch_dim_app.sh` in the app folder (Part 1 step 2), then reload |
| Keys do nothing | click once on the page (not in a text box); the robot may be lying down or E-STOPped |
| "No way to get there" (simulator) | pick another point: someone who walked by stays on the map as an obstacle until the next Start |

## What to send the owner

- Your Mac's chip and macOS version (Apple menu, About This Mac).
- What Part 4 step 3 printed.
- The relay's `sdk ... Hz` line from Part 4 step 5.
- The screenshot of the remote check verdict.
