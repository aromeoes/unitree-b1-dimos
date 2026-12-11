"""A headless Chromium driven over the DevTools protocol, for the story checks.

    with Browser.launch() as browser:          # starts chromium on its own debugging port
        page = browser.open("http://127.0.0.1:5605/apps/unitree-b1/")
        page.wait_js("window.b1App", 30)
        page.click("#run-btn"); page.key_hold("w", 1.0); page.shot("x.png")

(From Tulipulation's tests/stories/browser.py.)
"""

from __future__ import annotations

import base64
import json
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import time
import urllib.request

from websockets.sync.client import connect

PORT = int(os.environ.get("B1_CDP_PORT") or 9386)
#: In a recording, a moment after each click, drag and entry, so a person can follow.
PACE = 0.0


#: Called with every page this module opens, before its first document loads. The checks' conftest puts its
#: token into the page here (so that a launch from it is known as the checks' own) and its guard on the page.
ON_PAGE: list = []


class Page:
    def __init__(self, ws_url: str) -> None:
        self.ws_url = ws_url
        self.ws = connect(
            ws_url, max_size=200_000_000, ping_interval=None
        )  # a busy browser answers pings late; the checks have their own time limits
        self.n = 0
        self.console: list[str] = []
        self.guard = None  # asked before every action on the page (see _ask)
        self.call("Runtime.enable")
        self.call("Log.enable")
        self.call("Page.enable")
        for prepare in ON_PAGE:  # before the first document loads
            prepare(self)

    def call(self, method: str, params: dict | None = None, timeout: float = 60) -> dict:
        self.n += 1
        ident = self.n
        self.ws.send(json.dumps({"id": ident, "method": method, "params": params or {}}))
        end = time.time() + timeout
        while time.time() < end:
            message = json.loads(self.ws.recv(timeout=timeout))
            kind = message.get("method")
            if kind == "Runtime.exceptionThrown":
                details = message["params"]["exceptionDetails"]
                self.console.append(
                    "EXCEPTION "
                    + json.dumps(details.get("exception", {}).get("description") or details.get("text"))[:500]
                )
            elif kind == "Runtime.consoleAPICalled":
                params_ = message["params"]
                text = " ".join(str(a.get("value", a.get("description", ""))) for a in params_.get("args", []))
                self.console.append(f"{params_.get('type')}: {text[:500]}")
            elif kind == "Log.entryAdded":
                entry = message["params"]["entry"]
                self.console.append(
                    f"log {entry.get('level')}: {entry.get('text', '')[:300]} {entry.get('url', '')[-80:]}"
                )
            if message.get("id") == ident:
                return message
        raise TimeoutError(method)

    def where(self, seconds: float = 15) -> list[str]:
        """Where the page's script is right now (for a page that stopped answering): its call stack, top first."""
        try:
            ws = connect(self.ws_url, max_size=50_000_000, ping_interval=None)
            ws.send(json.dumps({"id": 1, "method": "Debugger.enable"}))
            ws.send(json.dumps({"id": 2, "method": "Debugger.pause"}))
            end = time.time() + seconds
            while time.time() < end:
                message = json.loads(ws.recv(timeout=max(0.1, end - time.time())))
                if message.get("method") == "Debugger.paused":
                    frames = [
                        f"{f['functionName'] or '(anonymous)'} {f['url'].rsplit('/', 1)[-1]}:{f['location']['lineNumber'] + 1}:{f['location'].get('columnNumber', 0)}"
                        for f in message["params"]["callFrames"][:10]
                    ]
                    ws.send(json.dumps({"id": 3, "method": "Debugger.resume"}))
                    return frames
        except Exception as error:
            return [f"could not ask the page: {error!r}"]
        return ["the page did not stop within the time given"]

    def size(self, width: int, height: int, scale: float = 1) -> None:
        self.call(
            "Emulation.setDeviceMetricsOverride",
            {"width": width, "height": height, "deviceScaleFactor": scale, "mobile": False},
        )

    def goto(self, url: str) -> None:
        try:
            self.call("Page.navigate", {"url": url})
        except TimeoutError:  # a slow first load: once more
            self.call("Page.navigate", {"url": url}, 120)

    def js(self, expression: str, timeout: float = 60):
        reply = self.call(
            "Runtime.evaluate", {"expression": expression, "returnByValue": True, "awaitPromise": True}, timeout
        )
        result = reply.get("result", {})
        if result.get("exceptionDetails"):
            raise RuntimeError(json.dumps(result["exceptionDetails"])[:800])
        return result.get("result", {}).get("value")

    def wait_js(self, expression: str, seconds: float = 30, what: str = ""):
        end = time.time() + seconds
        last = None
        while time.time() < end:
            try:
                last = self.js(expression)
            except RuntimeError as error:
                last = str(error)[:200]
            else:
                if last:
                    return last
            self._ask()
            time.sleep(0.25)
        raise TimeoutError(f"timed out after {seconds} s waiting for {what or expression} (last: {last!r})")

    def pump(self, seconds: float) -> None:
        """Let time pass while still collecting console output."""
        end = time.time() + seconds
        while time.time() < end:
            self.js("0")
            self._ask()
            time.sleep(0.1)

    def shot(self, path: str | Path) -> None:
        reply = self.call("Page.captureScreenshot", {"format": "png"})
        Path(path).parent.mkdir(parents=True, exist_ok=True)
        Path(path).write_bytes(base64.b64decode(reply["result"]["data"]))

    def rect(self, selector: str) -> dict:
        value = self.js(
            f"(() => {{ const e = document.querySelector({json.dumps(selector)}); if (!e) return null; const r = e.getBoundingClientRect(); return {{x: r.left, y: r.top, w: r.width, h: r.height}}; }})()"
        )
        if not value:
            raise RuntimeError(f"no element {selector}")
        return value

    def mouse(self, kind: str, x: float, y: float, **extra) -> None:
        if kind in ("mousePressed", "mouseWheel"):
            self._ask()
        self.call("Input.dispatchMouseEvent", {"type": kind, "x": x, "y": y, **extra})

    def _ask(self) -> None:
        """Before the page is acted on: whoever drives it may refuse (the checks do, on a run that is not theirs)."""
        if self.guard is not None:
            self.guard()

    def click(self, selector: str) -> None:
        self.js(
            f"(() => {{ const e = document.querySelector({json.dumps(selector)}); if (e && e.scrollIntoView) e.scrollIntoView({{block: 'nearest', inline: 'nearest'}}) }})()"
        )
        r = self.rect(selector)
        x, y = r["x"] + r["w"] / 2, r["y"] + r["h"] / 2
        self.mouse("mouseMoved", x, y)
        self.mouse("mousePressed", x, y, button="left", clickCount=1)
        self.mouse("mouseReleased", x, y, button="left", clickCount=1)
        if PACE:
            self.pump(PACE)

    def drag(self, x0: float, y0: float, x1: float, y1: float, steps: int = 12, button: str = "left") -> None:
        self.mouse("mouseMoved", x0, y0)
        self.mouse("mousePressed", x0, y0, button=button, clickCount=1)
        for i in range(1, steps + 1):
            self.mouse("mouseMoved", x0 + (x1 - x0) * i / steps, y0 + (y1 - y0) * i / steps, button=button, buttons=1)
            time.sleep(0.03)
        self.mouse("mouseReleased", x1, y1, button=button, clickCount=1)
        if PACE:
            self.pump(PACE)

    def wheel(self, x: float, y: float, delta: float) -> None:
        self.mouse("mouseWheel", x, y, deltaX=0, deltaY=delta)

    _CODES = {
        "[": ("BracketLeft", 219),
        "]": ("BracketRight", 221),
        "Shift": ("ShiftLeft", 16),
        "Escape": ("Escape", 27),
        "Enter": ("Enter", 13),
    }

    def key(self, kind: str, key: str, shift: bool = False) -> None:
        code, vk = self._CODES.get(key, (f"Key{key.upper()}", ord(key.upper()[0])))
        params = {
            "type": kind,
            "key": key.upper() if shift and len(key) == 1 else key,
            "code": code,
            "windowsVirtualKeyCode": vk,
            "modifiers": 8 if shift else 0,
        }
        if kind == "keyDown":
            self._ask()
            if key in ("Enter", " "):
                params["text"] = "\r" if key == "Enter" else " "  # what makes a focused button or field act on the key
        self.call("Input.dispatchKeyEvent", params)

    def key_hold(self, key: str, seconds: float, shift: bool = False) -> None:
        if shift:
            self.key("keyDown", "Shift", shift=True)
        self.key("keyDown", key, shift)
        self.pump(seconds)
        self.key("keyUp", key, shift)
        if shift:
            self.key("keyUp", "Shift")

    def type(self, selector: str, text: str) -> None:
        self._ask()
        self.js(
            f"(() => {{ const e = document.querySelector({json.dumps(selector)}); e.focus(); e.value = {json.dumps(text)}; e.dispatchEvent(new Event('input', {{bubbles: true}})); }})()"
        )
        if PACE:
            self.pump(PACE)

    def errors(self) -> list[str]:
        return [line for line in self.console if line.startswith(("EXCEPTION", "error", "log error"))]


class Browser:
    def __init__(self, process: subprocess.Popen | None, profile: str | None, port: int) -> None:
        self.process, self.profile, self.port = process, profile, port

    @classmethod
    def launch(cls, port: int = PORT) -> "Browser":
        profile = tempfile.mkdtemp(prefix="b1-chromium-")
        process = subprocess.Popen(
            [
                shutil.which("chromium") or "chromium",
                "--headless=new",
                f"--remote-debugging-port={port}",
                "--enable-unsafe-swiftshader",
                "--use-gl=angle",
                "--use-angle=swiftshader",
                "--no-first-run",
                "--autoplay-policy=no-user-gesture-required",
                "--disable-background-timer-throttling",
                "--disable-renderer-backgrounding",
                "--disable-backgrounding-occluded-windows",
                f"--user-data-dir={profile}",
                "--window-size=1500,950",
                "about:blank",
            ],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )
        browser = cls(process, profile, port)
        end = time.time() + 20
        while time.time() < end:
            try:
                urllib.request.urlopen(f"http://127.0.0.1:{port}/json/version", timeout=1)
                return browser
            except OSError:
                time.sleep(0.2)
        browser.close()
        raise RuntimeError("chromium did not start")

    def open(self, url: str, width: int = 1500, height: int = 950) -> Page:
        pages = json.load(urllib.request.urlopen(f"http://127.0.0.1:{self.port}/json"))
        target = next(p for p in pages if p["type"] == "page")
        page = Page(target["webSocketDebuggerUrl"])
        page.size(width, height)
        page.goto(url)
        return page

    def new_tab(self, url: str, width: int = 1300, height: int = 850) -> tuple[Page, str]:
        """A second page in the same browser; returns it and its target id (for close_tab)."""
        request = urllib.request.Request(f"http://127.0.0.1:{self.port}/json/new?about:blank", method="PUT")
        target = json.load(urllib.request.urlopen(request))
        page = Page(target["webSocketDebuggerUrl"])
        page.size(width, height)
        page.goto(url)
        return page, target["id"]

    def close_tab(self, ident: str) -> None:
        urllib.request.urlopen(f"http://127.0.0.1:{self.port}/json/close/{ident}").read()

    def close(self) -> None:
        if self.process and self.process.poll() is None:
            self.process.terminate()
            try:
                self.process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                self.process.kill()
        if self.profile:
            shutil.rmtree(self.profile, ignore_errors=True)

    def __enter__(self) -> "Browser":
        return self

    def __exit__(self, *_exc) -> None:
        self.close()
