"""Checks the app in a headless Chromium against the B1 Desktop (desktop/run.sh start), through the page itself.

    python tools/app_check.py --steps load,start,camera,map,drive,dance,posture,follow,goal,remote,agent,stop --shots DIR

Each step prints one line: ok / FAIL and what was measured. Screenshots go to --shots.
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tests" / "app"))
from browser import PORT, Browser, Page  # noqa: E402

URL = "http://127.0.0.1:5605/apps/unitree-b1/"


def say(ok: bool, step: str, text: str) -> None:
    print(f"{'ok  ' if ok else 'FAIL'} {step:8} {text}", flush=True)


def st(page: Page, expr: str = "b1App.status"):
    return page.js(f"(() => {{ const v = {expr}; return v == null ? null : JSON.parse(JSON.stringify(v)) }})()")


def pose(page: Page) -> tuple[float, float, float]:
    s = st(page) or {}
    p = s.get("position") or [0, 0, 0]
    return p[0], p[1], (s.get("rpy") or [0, 0, 0])[2]


SEEN = "(b1App.detections.objects || []).some(o => o.label === 'person' && !o.missed)"


def find_person(page: Page, seconds: float = 45.0) -> None:
    """Turn the robot (with the keys, as a person would) towards the sim's walking person until the camera sees
    them; the sim's ground truth says where they are. They may be behind a desk or a wall: then wait for them to
    walk back into view."""
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        if page.js(SEEN):
            return
        sim = st(page, "b1App.sim") or {}
        truth, person = sim.get("truth"), sim.get("person")
        if truth and person:
            bearing = math.atan2(person["y"] - truth["y"], person["x"] - truth["x"])
            err = math.atan2(math.sin(bearing - truth["yaw"]), math.cos(bearing - truth["yaw"]))
            if abs(err) > 0.25:
                page.key_hold("a" if err > 0 else "d", min(0.8, 0.2 + abs(err) * 0.9))
            elif math.hypot(person["x"] - truth["x"], person["y"] - truth["y"]) < 2.3:
                page.key_hold("s", 1.0)  # too close to fit in the picture: step back
        else:
            page.key_hold("a", 0.8)
        page.pump(0.8)
    raise TimeoutError(f"no person in view after {seconds:.0f} s")


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--steps", default="load,start,camera,map,drive,dance,posture,follow,goal,remote")
    ap.add_argument("--shots", default="/tmp/b1-app-shots")
    ap.add_argument("--url", default=URL)
    ap.add_argument("--blueprint-agent", action="store_true", help="start with the agent on (sim-agentic)")
    ap.add_argument("--mode", default="sim", choices=["sim", "real"], help="start: SIMULATION or REAL B1")
    ap.add_argument("--host", default="", help="start, REAL B1: the relay address (an emulator for a dry run)")
    ap.add_argument(
        "--fault", default="flip", choices=["flip", "offset", "reverse", "drift"], help="the remote step's fault"
    )
    args = ap.parse_args()
    shots = Path(args.shots)
    shots.mkdir(parents=True, exist_ok=True)
    steps = args.steps.split(",")
    failed = 0
    with Browser.launch() as browser:
        page = browser.open(args.url, 1440, 900)
        page.wait_js("window.b1App && document.readyState === 'complete'", 30)
        page.pump(2)
        if "load" in steps:
            errs = page.errors()
            say(not errs, "load", f"domain {page.js('b1App.domain')}, console errors: {errs[:3]}")
            page.shot(shots / "01-load.png")
            failed += bool(errs)
        if "start" in steps:
            page.js(
                f"localStorage.setItem('unitree-b1.settings', JSON.stringify({{mode:{json.dumps(args.mode)}, host:{json.dumps(args.host)}, agent:{json.dumps(args.blueprint_agent)}, speed:0.5}}))"
            )
            page.goto(args.url)
            page.wait_js("window.b1App", 30)
            page.pump(2)
            if page.js("b1App.run.state") != "running":
                page.click("#run-btn")
            t0 = time.time()
            try:
                page.wait_js(
                    "b1App.run.state === 'running' && b1App.status && b1App.status.connected", 180, "the B1 connected"
                )
                say(
                    True,
                    "start",
                    f"{page.js('b1App.run.blueprint')} running, B1 connected after {time.time() - t0:.0f} s",
                )
            except TimeoutError as e:
                say(False, "start", str(e)[:300])
                page.shot(shots / "02-start-fail.png")
                return 1
        if "camera" in steps:
            try:
                page.wait_js("b1App.camFps > 3", 60, "camera frames")
                page.wait_js(
                    "b1App.detections && b1App.detections.objects && b1App.detections.objects.length > 0",
                    60,
                    "detections",
                )
                objs = st(page, "b1App.detections.objects")
                say(True, "camera", f"{page.js('b1App.camFps')} fps, objects: {sorted({o['label'] for o in objs})}")
            except TimeoutError as e:
                say(False, "camera", str(e)[:300])
                failed += 1
        if "map" in steps:
            try:
                page.wait_js("b1App.map.map > 1000 && b1App.map.lidar > 100", 90, "map and lidar")
                say(True, "map", json.dumps(st(page, "b1App.map")))
            except TimeoutError as e:
                say(False, "map", str(e)[:300])
                failed += 1
            page.shot(shots / "02-running.png")
        if "reset" in steps:
            page.click('[data-tab="remote"]')
            page.js(
                "{ const s = document.getElementById('sim-fault'); s.value = 'none'; s.dispatchEvent(new Event('change')) }"
            )
            if page.js("b1App.sim && b1App.sim.monitor"):
                page.click("#sim-monitor")
            page.pump(1)
            say(
                not page.js("b1App.sim.monitor"),
                "reset",
                f"sim faults {page.js('JSON.stringify(b1App.sim.faults)')}, monitor {page.js('b1App.sim.monitor')}",
            )
            page.click('[data-tab="dances"]')
        if "home" in steps:
            # back to where the robot booted (its odometry origin, open floor with 3 m clear ahead), facing +x
            if (st(page) or {}).get("lying"):
                page.click('[data-act="stand_up"]')
                page.wait_js("b1App.status && !b1App.status.lying", 15, "standing")
            try:
                at_home = "Math.hypot(b1App.status.position[0], b1App.status.position[1]) < 0.6"
                for attempt in range(4 if not page.js(at_home) else 0):
                    page.js("b1App.goTo(0.0, 0.0, 0.0)")
                    page.pump(2)
                    if page.js("b1App.goal !== null"):
                        break
                    page.key_hold("s", 1.2)  # no path from here (against something): back off and turn, then again
                    page.key_hold("a", 1.0)
                    page.pump(1.5)
                page.wait_js(
                    "b1App.goal === null && Math.hypot(b1App.status.position[0], b1App.status.position[1]) < 0.6",
                    90,
                    "home",
                )
                page.key_hold("a", 0.1)  # ends any planner hold
                yaw = st(page)["rpy"][2]
                turns = 0
                while abs(yaw) > 0.15 and turns < 30:  # face +x
                    page.key_hold("d" if yaw > 0 else "a", min(0.6, abs(yaw) / 0.5))
                    page.pump(0.6)
                    yaw = st(page)["rpy"][2]
                    turns += 1
                say(abs(yaw) < 0.2, "home", f"at {st(page)['position'][:2]}, yaw {math.degrees(yaw):.0f} deg")
            except TimeoutError as e:
                say(False, "home", str(e)[:200])
                failed += 1
        if "drive" in steps and (st(page) or {}).get("lying"):
            page.click('[data-act="stand_up"]')
            page.wait_js("b1App.status && !b1App.status.lying && b1App.status.body_height > 0.5", 15, "standing")
        if "drive" in steps:
            x0, y0, yaw0 = pose(page)
            page.js("document.activeElement && document.activeElement.blur()")
            page.key_hold("w", 2.5)
            page.pump(1.0)
            x1, y1, yaw1 = pose(page)
            fwd = (x1 - x0) * math.cos(yaw0) + (y1 - y0) * math.sin(yaw0)
            page.key_hold("a", 2.0)
            page.pump(1.0)
            _, _, yaw2 = pose(page)
            turn = math.atan2(math.sin(yaw2 - yaw1), math.cos(yaw2 - yaw1))
            sent = (st(page) or {}).get("sent", {})
            ok = fwd > 0.4 and turn > 0.4 and abs(sent.get("vx", 1)) < 1e-6 and abs(sent.get("wz", 1)) < 1e-6
            say(
                ok,
                "drive",
                f"W 2.5 s: {fwd:+.2f} m forward; A 2 s: {math.degrees(turn):+.0f} deg; after release sent {sent}; drive {page.js('JSON.stringify(b1App.drive)')}",
            )
            failed += not ok
            # the deadman: a key held while the page goes away must stop the robot
        if "deadman" in steps:
            # a key held while the page goes away: the gateway's deadman (and the robot side's 0.3 s timeout) stop it
            # W is held in a second browser, which is then killed; this page watches
            second = Browser.launch(port=PORT + 1)
            driver = second.open(args.url, 1200, 800)
            driver.wait_js("window.b1App && b1App.status && b1App.status.connected", 30, "status in the second page")
            driver.pump(1.5)
            driver.js("document.activeElement && document.activeElement.blur()")
            driver.key("keyDown", "w")
            driver.pump(1.5)
            moving = (st(page) or {}).get("velocity", [0])[0]
            second.close()
            t_gone = time.time()
            page.pump(1.5)
            after = time.time() - t_gone
            v = st(page)["velocity"][0]
            sent = st(page)["sent"]
            ok = moving > 0.15 and abs(v) < 0.05 and abs(sent["vx"]) < 1e-6
            say(
                ok,
                "deadman",
                f"walking at {moving:.2f} m/s, driving page killed mid-key; {after:.1f} s later vx {v:.2f}, sent {sent}",
            )
            failed += not ok
        if "dance" in steps:
            page.click('[data-dance="wiggle"] button')
            try:
                page.wait_js("b1App.status && b1App.status.dance === 'wiggle'", 10, "the wiggle")
                page.pump(2)
                page.shot(shots / "03-dance.png")
                page.wait_js("b1App.status && !b1App.status.dance", 15, "the dance's end")
                say(True, "dance", "wiggle started, shown with progress, ended by itself")
            except TimeoutError as e:
                say(False, "dance", str(e)[:300])
                failed += 1
        if "goal" in steps:
            # before the follow steps: a walking person stays in the map (PGOVoxelMapper keeps every point)
            # a floor point 1.5 m from the robot, clicked where the page draws it. Straight ahead first; if the
            # planner refuses (after following, the person stands there), the page says so and we try another side
            x0, y0, _ = pose(page)
            tried = []
            moved = 0.0
            for turn in (0, 90, -90, 180):
                s = st(page)
                yaw = s["rpy"][2] + math.radians(turn)
                gx, gy = s["position"][0] + 1.5 * math.cos(yaw), s["position"][1] + 1.5 * math.sin(yaw)
                page.click("#go-btn")
                sx, sy = page.js(f"b1App.project({gx}, {gy}, 0)")
                page.mouse("mouseMoved", sx, sy)
                page.mouse("mousePressed", sx, sy, button="left", clickCount=1)
                page.mouse("mouseReleased", sx, sy, button="left", clickCount=1)
                page.pump(2.5)
                x1, y1, _ = pose(page)
                if page.js("b1App.goal") is None and math.hypot(x1 - x0, y1 - y0) < 0.1:
                    told = page.js("(document.getElementById('toast') || {}).textContent || ''")
                    tried.append(f"{turn:+d} deg refused, page said '{told[:45]}'")
                    continue
                page.pump(8)
                x1, y1, _ = pose(page)
                moved = math.hypot(x1 - x0, y1 - y0)
                tried.append(f"{turn:+d} deg to ({gx:.1f}, {gy:.1f}) moved {moved:.2f} m")
                break
            page.shot(shots / "05-goal.png")
            say(moved > 0.8, "goal", f"{'; '.join(tried)}; goal left {page.js('b1App.goal')}")
            failed += moved <= 0.8
            if page.js("!document.getElementById('cancel-goal').hidden"):
                page.click("#cancel-goal")
        if "estop" in steps:
            # E-STOP while following a person: everything stops and stays stopped until RELEASE
            try:
                find_person(page)
                page.click("#follow-btn")
                page.wait_js("b1App.follow && b1App.follow.state === 'following'", 10, "following")
                page.pump(3)
                page.click("#estop")
                page.wait_js("b1App.status.estopped && b1App.follow.state === 'idle'", 10, "estopped, follow dropped")
                page.pump(1.5)
                p0 = st(page)["position"]
                page.key_hold("w", 1.5)  # refused by the page while E-STOP holds
                page.pump(3)
                p1 = st(page)["position"]
                still = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
                band = page.js("document.getElementById('band-mode').textContent")
                page.shot(shots / "05-estop.png")
                page.click("#estop")  # RELEASE
                page.wait_js("!b1App.status.estopped", 10, "released")
                q0 = st(page)["position"]
                page.key_hold("w", 1.5)
                page.pump(1)
                q1 = st(page)["position"]
                moved = math.hypot(q1[0] - q0[0], q1[1] - q0[1])
                ok = still < 0.03 and moved > 0.2 and band == "E-STOP"
                if moved <= 0.2:
                    sim = st(page, "b1App.sim") or {}
                    told = page.js("(document.getElementById('toast') || {}).textContent || ''")
                    print(
                        f"     after RELEASE: sim blocked {sim.get('blocked')}, person {sim.get('person')}, "
                        f"truth {sim.get('truth')}, sent {(st(page) or {}).get('sent')}, toast '{told}'"
                    )
                say(
                    ok,
                    "estop",
                    f"E-STOP while following: follow dropped, band '{band}', drifted {still:.2f} m in 4.5 s (W held); after RELEASE W moved {moved:.2f} m",
                )
                failed += not ok
            except TimeoutError as e:
                say(False, "estop", str(e)[:300])
                failed += 1
        if "posture" in steps:
            page.click('[data-act="lie_down"]')
            try:
                page.wait_js("b1App.status && b1App.status.lying && b1App.status.body_height < 0.35", 15, "lying")
                h_lying = st(page)["body_height"]
                page.key_hold("w", 1.5)
                page.pump(0.5)
                moved = st(page)["velocity"][0]
                page.click('[data-act="stand_up"]')
                page.wait_js("b1App.status && !b1App.status.lying && b1App.status.body_height > 0.5", 15, "standing")
                say(
                    abs(moved) < 0.05,
                    "posture",
                    f"lay down (height {h_lying:.2f} m), W ignored while lying (vx {moved:.2f}), stood up",
                )
                failed += abs(moved) >= 0.05
            except TimeoutError as e:
                say(False, "posture", str(e)[:300])
                failed += 1
        if "follow" in steps:
            try:
                find_person(page)
                page.click("#follow-btn")
                page.wait_js("b1App.follow && b1App.follow.state === 'following'", 10, "following")
                x0, y0, _ = pose(page)
                page.pump(8)
                x1, y1, _ = pose(page)
                state = st(page, "b1App.follow")
                page.shot(shots / "04-follow.png")
                page.click("#follow-btn")
                page.wait_js("b1App.follow && b1App.follow.state === 'idle'", 10, "stopped following")
                say(
                    True,
                    "follow",
                    f"followed for 8 s ({math.hypot(x1 - x0, y1 - y0):.2f} m moved), state {state}, stopped",
                )
            except TimeoutError as e:
                say(False, "follow", str(e)[:300])
                failed += 1
        if "remote" in steps:
            page.click('[data-tab="remote"]')
            page.click("#sim-monitor")
            page.wait_js("b1App.sim && b1App.sim.monitor", 10, "monitor only")
            page.js(
                "{ const s = document.getElementById('sim-fault'); s.value = '%s'; s.dispatchEvent(new Event('change')) }"
                % args.fault
            )
            page.pump(0.5)
            page.click("#sim-start")
            page.pump(3)
            page.click("#rc-rec")
            pad = page.rect("#pad-l")
            cx, cy = pad["x"] + pad["w"] / 2, pad["y"] + pad["h"] / 2
            for _ in range(5):
                page.mouse("mouseMoved", cx, cy)
                page.mouse("mousePressed", cx, cy, button="left", clickCount=1)
                page.mouse("mouseMoved", cx, cy - pad["h"] * 0.42, button="left", buttons=1)
                page.pump(2.2)
                page.mouse("mouseReleased", cx, cy - pad["h"] * 0.42, button="left", clickCount=1)
                page.pump(1.2)
            page.wait_js("!document.getElementById('rc-rec').disabled", 30, "the recording's end")
            rows = page.js(
                "[...document.querySelectorAll('#rc-verdict tr')].map(r => r.innerText.replace(/\\s+/g, ' '))"
            )
            page.shot(shots / "06-remote-check.png")
            expect = {
                "flip": ("PROBLEM Remote", "arrived at the robot as backward"),
                "offset": ("PROBLEM Remote", "off-centre"),
                "reverse": ("PROBLEM Robot", "walked backward"),
                "drift": ("PROBLEM Robot", "sideways per metre"),
            }[args.fault]
            right = [r for r in rows if expect[0] in r and expect[1] in r]
            wrong = [r for r in rows if r.startswith("PROBLEM") and r not in right]
            flagged = bool(right) and not wrong
            say(flagged, "remote", f"{args.fault} fault rehearsed; verdict: {rows}")
            failed += not flagged
            page.js(
                "{ const s = document.getElementById('sim-fault'); s.value = 'none'; s.dispatchEvent(new Event('change')) }"
            )
            if page.js("b1App.sim && b1App.sim.monitor"):
                page.click("#sim-monitor")
            page.pump(1)
        if "agent" in steps:
            page.type("#ask-in", "What do you see?")
            page.js("document.getElementById('ask').requestSubmit()")
            try:
                page.wait_js("[...document.querySelectorAll('#chat .msg.agent')].length > 0", 120, "the agent's answer")
                answer = page.js(
                    "[...document.querySelectorAll('#chat .msg')].map(m => m.className.split(' ')[1] + ': ' + m.textContent.slice(0, 160))"
                )
                page.shot(shots / "07-agent.png")
                say(True, "agent", json.dumps(answer)[:900])
            except TimeoutError as e:
                say(False, "agent", str(e)[:300])
                failed += 1
        if "stop" in steps:
            page.click("#run-btn")
            try:
                page.wait_js("b1App.run.state === 'stopped'", 60, "stopped")
                say(True, "stop", "the run stopped")
            except TimeoutError as e:
                say(False, "stop", str(e)[:200])
                failed += 1
        errs = page.errors()
        if errs:
            print("console errors:", errs[:8])
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
