"""Mower RC service: serves the phone page and drives both wheels.

Run: python3 -m mower_rc.server --config /etc/mower-rc.toml
"""
import argparse
import asyncio
import json
import logging
import secrets
import threading
import time
import tomllib
from pathlib import Path

from aiohttp import WSMsgType, web

from .drive import Commander, Limits, Ramp
from .wheels import WheelLink

STATIC = Path(__file__).parent / "static"
TELEMETRY_PERIOD_S = 0.2

log = logging.getLogger("mower_rc")


class Drive:
    """Thread-safe bridge between the web side (heartbeats) and the wheel threads."""

    def __init__(self, limits: Limits, idle_mode: str):
        self._lock = threading.Lock()
        self.cmd = Commander(limits, idle_mode)
        self.ramps = {"left": Ramp(limits), "right": Ramp(limits)}
        self._last = {"left": None, "right": None}

    def heartbeat(self, fwd, turn, hold, cap):
        with self._lock:
            self.cmd.heartbeat(time.monotonic(), fwd, turn, hold, cap)

    def stop(self):
        with self._lock:
            self.cmd.stop()

    def link_ok(self):
        with self._lock:
            return self.cmd.link_ok(time.monotonic())

    def set_idle_mode(self, mode: str):
        with self._lock:
            self.cmd.set_idle_mode(mode)

    def idle_mode(self) -> str:
        with self._lock:
            return self.cmd.idle_mode

    def wheel_command(self, side: str):
        """(speed m/s, action): action is "speed", "brake", "hold" or "release"."""
        now = time.monotonic()
        with self._lock:
            if not self.cmd.driving(now):
                # Released, stopped or link lost: zero at once, no ramp (S8).
                self.ramps[side].reset()
                self._last[side] = now
                return 0.0, self.cmd.idle_action(now)
            left, right = self.cmd.target(now)
            target = left if side == "left" else right
            last = self._last[side]
            dt = 0.02 if last is None else min(now - last, 0.1)
            self._last[side] = now
            return self.ramps[side].step(target, dt), "speed"


class Controller:
    """Only one page drives at a time: the first to ask, until it disconnects."""

    def __init__(self):
        self.owner = None

    def claim(self, ws) -> bool:
        if self.owner is None or self.owner.closed:
            self.owner = ws
        return self.owner is ws

    def release(self, ws):
        if self.owner is ws:
            self.owner = None


def load_config(path: str) -> dict:
    with open(path, "rb") as f:
        return tomllib.load(f)


def make_app(cfg: dict) -> web.Application:
    lim_cfg = cfg.get("limits", {})
    limits = Limits(**{k: float(v) for k, v in lim_cfg.items() if k in Limits.__dataclass_fields__})
    token = str(cfg["server"].get("token", "") or "")
    if not token:
        log.warning("no token configured: any page on the network can drive")
    drive = Drive(limits, str(cfg.get("drive", {}).get("idle", "brake")))
    ctrl = Controller()

    wheels = {}
    for side in ("left", "right"):
        w = cfg["wheels"][side]
        wheels[side] = WheelLink(side, w["port"], bool(w.get("invert", False)),
                                 lambda s=side: drive.wheel_command(s))

    def authorised(request) -> bool:
        if not token:
            return True
        got = request.query.get("token", "")
        return secrets.compare_digest(got.encode(), token.encode())

    async def index(request):
        log.info("page loaded by %s", request.remote)
        return web.FileResponse(STATIC / "index.html")

    async def ws_handler(request):
        if not authorised(request):
            log.warning("refused page from %s: %s token", request.remote,
                        "missing" if not request.query.get("token") else "wrong")
            raise web.HTTPForbidden(text="bad token")
        ws = web.WebSocketResponse(heartbeat=5.0)
        await ws.prepare(request)
        log.info("page connected from %s", request.remote)

        async def push_telemetry():
            while not ws.closed:
                msg = {
                    "t": "tele",
                    "control": "you" if ctrl.owner is ws else ("other" if ctrl.owner else "none"),
                    "link_ok": drive.link_ok(),
                    "idle": drive.idle_mode(),
                    "limits": {"max_speed": limits.max_speed},
                    "wheels": {s: wl.status() for s, wl in wheels.items()},
                }
                try:
                    await ws.send_str(json.dumps(msg))
                except ConnectionResetError:
                    break
                await asyncio.sleep(TELEMETRY_PERIOD_S)

        pusher = asyncio.create_task(push_telemetry())
        try:
            async for m in ws:
                if m.type != WSMsgType.TEXT:
                    continue
                try:
                    d = json.loads(m.data)
                except ValueError:
                    continue
                kind = d.get("t")
                if kind == "hb":
                    if ctrl.claim(ws):
                        drive.heartbeat(d.get("fwd", 0), d.get("turn", 0),
                                        d.get("hold", False), d.get("cap", 1.0))
                elif kind == "stop":
                    # Any connected page may stop the mower.
                    drive.stop()
                elif kind == "idle":
                    # Brake or freewheel when stopped: the driving page, or any page
                    # while nobody is driving.
                    if ctrl.owner is None or ctrl.owner is ws:
                        drive.set_idle_mode(str(d.get("mode", "")))
                elif kind == "release":
                    if ctrl.owner is ws:
                        drive.stop()
                        ctrl.release(ws)
        finally:
            pusher.cancel()
            if ctrl.owner is ws:
                drive.stop()
                ctrl.release(ws)
            log.info("page disconnected")
        return ws

    async def on_startup(app):
        for wl in wheels.values():
            wl.start()

    async def on_cleanup(app):
        drive.stop()
        for wl in wheels.values():
            wl.stop()
        for wl in wheels.values():
            wl.join(timeout=2)

    app = web.Application()
    app.router.add_get("/", index)
    app.router.add_get("/ws", ws_handler)
    app.router.add_static("/static/", STATIC)
    app.on_startup.append(on_startup)
    app.on_cleanup.append(on_cleanup)
    return app


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--config", default="/etc/mower-rc.toml")
    args = ap.parse_args()
    logging.basicConfig(level=logging.INFO, format="%(levelname)s %(name)s: %(message)s")
    cfg = load_config(args.config)
    srv = cfg.get("server", {})
    # access_log=None: the WebSocket URL carries the token, which must not reach the logs.
    web.run_app(make_app(cfg), host=srv.get("host", "0.0.0.0"), port=int(srv.get("port", 8080)),
                print=None, access_log=None)


if __name__ == "__main__":
    main()
