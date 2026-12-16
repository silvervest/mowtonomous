"""Joystick -> wheel speeds, with the RC link-safety rules (PLAN.md S8).

Pure logic, no I/O, so it can be unit-tested.

- The wheels get zero unless a controller is holding the joystick AND its last
  heartbeat is younger than HEARTBEAT_TIMEOUT_S.
- Speeds are capped, and speed changes while driving are slew-limited so they
  aren't jerky (slowing is allowed to be faster than speeding up).
- Releasing the joystick, STOP, or a lost link is NOT ramped: the wheels get zero
  at once (the server resets the ramps), to meet S8's 0.5 s stop.
- When stopped, the wheels hold a dynamic brake by default. Other modes, both
  only once RELEASE_DELAY_S has passed since the last drive (so the wheel firmware
  stops the mower first) and while the joystick isn't held:
  - "hold": active position hold. Kept even if the link is lost: standing still
    is the safe state.
  - "free": release the motors. Only while the link is fresh; losing the link
    falls back to the brake, so a mower on a slope doesn't roll away.
"""
from dataclasses import dataclass

HEARTBEAT_TIMEOUT_S = 0.3
# Freewheel is only allowed this long after the last drive, so releasing the
# joystick still stops the mower first (the wheel firmware stops it actively).
RELEASE_DELAY_S = 1.0
IDLE_MODES = ("brake", "hold", "free")


@dataclass
class Limits:
    max_speed: float = 0.5      # m/s, per wheel and forward speed
    max_turn: float = 1.5       # rad/s at full joystick deflection
    track_m: float = 0.45       # distance between the drive wheels' contact patches
    accel: float = 0.8          # m/s^2 when speeding up
    decel: float = 2.0          # m/s^2 when slowing down


def clamp(x: float, lo: float, hi: float) -> float:
    return lo if x < lo else hi if x > hi else x


def mix(fwd: float, turn: float, lim: Limits):
    """Normalised joystick (fwd, turn in -1..1, turn positive = left) -> (left, right) m/s.

    Scales both wheels down together if either would exceed max_speed, so the
    turn radius is kept.
    """
    fwd = clamp(fwd, -1.0, 1.0)
    turn = clamp(turn, -1.0, 1.0)
    v = fwd * lim.max_speed
    w = turn * lim.max_turn
    left = v - w * lim.track_m / 2.0
    right = v + w * lim.track_m / 2.0
    peak = max(abs(left), abs(right))
    if peak > lim.max_speed:
        s = lim.max_speed / peak
        left *= s
        right *= s
    return left, right


class Commander:
    """Holds the controller's latest command and decides what the wheels may do."""

    def __init__(self, limits: Limits, idle_mode: str = "brake"):
        self.limits = limits
        self.fwd = 0.0
        self.turn = 0.0
        self.hold = False
        self.cap = 1.0              # extra speed cap from the page, 0..1 of max_speed
        self.last_hb = None         # monotonic time of the last heartbeat
        self.last_drive = None      # monotonic time we last commanded motion
        self.idle_mode = idle_mode if idle_mode in IDLE_MODES else "brake"

    def set_idle_mode(self, mode: str):
        if mode in IDLE_MODES:
            self.idle_mode = mode

    def idle_action(self, now: float) -> str:
        """While not driving: "brake", "hold" or "release" (freewheel)."""
        if self.hold:
            return "brake"
        if self.last_drive is not None and now - self.last_drive < RELEASE_DELAY_S:
            return "brake"          # still stopping
        if self.idle_mode == "hold":
            return "hold"
        if self.idle_mode == "free" and self.link_ok(now):
            return "release"
        return "brake"

    def heartbeat(self, now: float, fwd: float, turn: float, hold: bool, cap: float = 1.0):
        self.last_hb = now
        self.hold = bool(hold)
        self.fwd = clamp(float(fwd), -1.0, 1.0) if self.hold else 0.0
        self.turn = clamp(float(turn), -1.0, 1.0) if self.hold else 0.0
        self.cap = clamp(float(cap), 0.0, 1.0)

    def stop(self):
        self.hold = False
        self.fwd = self.turn = 0.0
        self.last_hb = None

    def link_ok(self, now: float) -> bool:
        return self.last_hb is not None and now - self.last_hb < HEARTBEAT_TIMEOUT_S

    def driving(self, now: float) -> bool:
        """True only while the controller holds the joystick and heartbeats are fresh."""
        return self.hold and self.link_ok(now)

    def target(self, now: float):
        """(left, right) m/s the wheels should be heading for right now."""
        if not self.driving(now):
            return 0.0, 0.0
        self.last_drive = now
        left, right = mix(self.fwd, self.turn, self.limits)
        return left * self.cap, right * self.cap


class Ramp:
    """Slew limiter for one wheel."""

    def __init__(self, limits: Limits):
        self.limits = limits
        self.value = 0.0

    def step(self, target: float, dt: float) -> float:
        slowing = abs(target) < abs(self.value) or (target * self.value) < 0
        rate = self.limits.decel if slowing else self.limits.accel
        max_delta = rate * max(dt, 0.0)
        delta = clamp(target - self.value, -max_delta, max_delta)
        self.value += delta
        return self.value

    def reset(self):
        self.value = 0.0
