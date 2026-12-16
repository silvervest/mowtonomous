"""One thread per wheel: the OpenMower-style 50 Hz loop over the RP2040 bridge port.

Every 20 ms: send SET_DUTY (target speed, m/s; zero = brake), or SET_HANDBRAKE
(hold) or SET_CURRENT 0 (freewheel), plus GET_VALUES, and read replies. When nothing should move it keeps sending zero
(or release) rather than going quiet, so the wheel firmware's own command timeout
only trips if this service or the IOTA dies, and a latched fault clears by itself
(it needs 0.5 s of zero/release commands).
The port is reopened automatically if it disappears (bridge unplugged, reflashed).
"""
import logging
import threading
import time

import serial

from . import vesc

PERIOD_S = 0.02
REOPEN_S = 1.0
ONLINE_S = 0.5     # telemetry older than this = wheel offline

log = logging.getLogger(__name__)


class WheelLink(threading.Thread):
    def __init__(self, name: str, port: str, invert: bool, target_fn):
        """target_fn() -> (speed m/s forward-positive, action), called every period.
        action: "speed"/"brake" send SET_DUTY (brake = zero), "hold" SET_HANDBRAKE,
        "release" SET_CURRENT 0 (freewheel)."""
        super().__init__(name=f"wheel-{name}", daemon=True)
        self.wheel = name
        self.port = port
        self.sign = -1.0 if invert else 1.0
        self.target_fn = target_fn
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self._tele = None
        self._last_rx = None
        self._sent = 0.0
        self._action = "brake"
        self.port_open = False

    def stop(self):
        self._stop.set()

    def status(self) -> dict:
        with self._lock:
            tele = dict(self._tele) if self._tele else None
            last_rx = self._last_rx
            sent = self._sent
            action = self._action
        online = last_rx is not None and time.monotonic() - last_rx < ONLINE_S
        if tele:
            # Report in the robot's frame: forward positive for both wheels.
            for k in ("rpm", "mps", "duty", "amps"):
                tele[k] *= self.sign
            tele["tacho"] = int(tele["tacho"] * self.sign)
        return {"port_open": self.port_open, "online": online, "command": sent,
                "action": action, "tele": tele}

    def _open(self):
        try:
            ser = serial.Serial(self.port, 115200, timeout=0, write_timeout=0.1)
        except (serial.SerialException, OSError):
            return None
        log.info("%s: opened %s", self.wheel, self.port)
        return ser

    def run(self):
        ser = None
        parser = vesc.Parser()
        next_t = time.monotonic()
        while not self._stop.is_set():
            if ser is None:
                self.port_open = False
                ser = self._open()
                if ser is None:
                    self._stop.wait(REOPEN_S)
                    continue
                self.port_open = True
                parser = vesc.Parser()
                next_t = time.monotonic()
            try:
                cmd, action = self.target_fn()
                cmd = float(cmd)
                if action == "release":
                    out = vesc.release()
                elif action == "hold":
                    out = vesc.hold()
                else:
                    out = vesc.set_duty(cmd * self.sign)
                ser.write(out + vesc.get_values())
                with self._lock:
                    self._sent = cmd
                    self._action = action
                for p in parser.feed(ser.read(4096)):
                    if p and p[0] == vesc.COMM_GET_VALUES:
                        try:
                            t = vesc.decode_values(p)
                        except ValueError:
                            continue
                        with self._lock:
                            self._tele = t
                            self._last_rx = time.monotonic()
            except (serial.SerialException, OSError) as e:
                log.warning("%s: port error, reopening: %s", self.wheel, e)
                try:
                    ser.close()
                except Exception:
                    pass
                ser = None
                continue
            next_t += PERIOD_S
            delay = next_t - time.monotonic()
            if delay < -PERIOD_S:          # fell behind (e.g. system stall): resync
                next_t = time.monotonic()
                delay = 0
            self._stop.wait(max(delay, 0))
        # Leaving: send zeros briefly so the wheel stops now, not at its timeout.
        if ser is not None:
            try:
                for _ in range(10):
                    ser.write(vesc.set_duty(0.0))
                    time.sleep(PERIOD_S)
                ser.close()
            except Exception:
                pass
