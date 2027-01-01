#!/usr/bin/env python3
"""The tilt guard's decisions, without ROS.

A robot on a flat floor stays level; a body tilted beyond a few degrees has a wheel on something
(a shoe, a cable, a book, the box) or is being lifted, and must not keep driving. This module
turns accelerometer samples into a filtered tilt, decides when to stop and when to release, and
applies the escape rule that lets the robot back off what it climbed. `tilt_guard.py` wraps it in
a node; gpt-pet-v2/python/tests/test_tilt_gate.py replays recorded samples through it. Times are
seconds on any monotonic clock; angles are degrees.

Sign conventions: pitch > 0 when the front is higher than the back, roll > 0 when the left side is
higher than the right; `forward_axis` says which IMU axis points forward (on GPTPet the ICM20948's
+y does, found 2026-12-01: lifting the front read as +y; z is up either way). `tilt` is the angle
between the body's up axis and vertical, whatever the direction, and needs no axis mapping.

Turning on the spot shakes the accelerometer: at 1 rad/s it reads 9-11 deg of tilt while the gyro
shows the body within a degree of level (measured 2026-12-31). So while the gyro says the robot
turns on the spot, and for a moment after, the gate keeps its last reading instead of reading the
accelerometer. A drive is always read, because drives are what climb things.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple

EPS = 1e-3
"""A twist component smaller than this (m/s or rad/s) counts as zero."""


@dataclass(frozen=True)
class GateParams:
    stop_deg: float = 7.0
    """Filtered tilt above this for `dwell_s` stops the robot. One axle on a 1.5 cm door threshold
    reads about 4.5 deg on this base (wheelbase ~0.19 m); on a 3 cm book about 9 deg."""
    clear_deg: float = 4.0
    """Filtered tilt below this for `clear_s` (and `hold_s` after the stop) releases it."""
    dwell_s: float = 0.3
    hold_s: float = 1.0
    clear_s: float = 0.5
    filter_tau_s: float = 0.25
    """First-order low-pass on pitch and roll. The raw ICM20948 reads 0.6-1.2 deg of noise per
    sample at 50 Hz and a drive's acceleration looks like 1-2 deg of pitch for 0.3 s."""
    level_offset_deg: Tuple[float, float] = (-0.3, -0.5)
    """What the IMU reads for pitch and roll on a level floor (mounting), subtracted."""
    imu_timeout_s: float = 1.0
    """No IMU sample for this long stops the robot too: no sensor, no motion."""
    escape: bool = True
    """While stopped for tilt, pass a command that reverses what the robot was doing when it
    climbed (back off a forward climb, unwind a spin); everything else becomes a stop."""
    escape_max_speed: float = 0.1
    escape_max_turn: float = 0.5
    onset_memory_s: float = 1.0
    """The last non-zero command this long before the stop counts as the climb's direction; older
    and the robot was idle when it tilted (lifted, set down on something): nothing passes."""
    forward_axis: str = "x"
    """Which IMU axis points along the robot's forward direction: "x", "y", "-x" or "-y" (z is up).
    Only the pitch/roll labels depend on it; the tilt and the decisions do not."""
    turn_hold_rad_s: float = 0.1
    """While the gyro's yaw rate is above this and the robot turns on the spot, the accelerometer
    is not read; the last reading stands. On 2026-12-31 the guard stopped 8 turns in 12 minutes on
    readings of 8-12 deg that the gyro did not confirm. 0 always reads it."""
    turn_hold_after_s: float = 0.5
    """... and for this long after the turn: the body rocks as it stops."""
    turn_hold_max_speed: float = 0.05
    """A command faster than this (m/s) makes a turn a drive, and drives are read."""


FORWARD_AXES = ("x", "y", "-x", "-y")


def forward_left(ax: float, ay: float, az: float, forward_axis: str = "x") -> Tuple[float, float]:
    """The accelerometer's components along the robot's forward and left axes."""
    if forward_axis == "y":
        return ay, -ax
    if forward_axis == "-x":
        return -ax, -ay
    if forward_axis == "-y":
        return -ay, ax
    return ax, ay


@dataclass(frozen=True)
class Twist3:
    vx: float = 0.0
    vy: float = 0.0
    wz: float = 0.0

    def is_zero(self) -> bool:
        return abs(self.vx) < EPS and abs(self.vy) < EPS and abs(self.wz) < EPS

    def as_dict(self) -> Dict[str, float]:
        return {"vx": round(self.vx, 3), "vy": round(self.vy, 3), "wz": round(self.wz, 3)}


def angles_deg(ax: float, ay: float, az: float, forward_axis: str = "x") -> Optional[Tuple[float, float]]:
    """Pitch and roll (degrees) from one accelerometer sample (m/s^2, the specific force, +z at
    rest). None for a sample that cannot be gravity (free fall, a broken sensor)."""
    norm = math.sqrt(ax * ax + ay * ay + az * az)
    if not math.isfinite(norm) or norm < 1.0:
        return None
    forward, left = forward_left(ax, ay, az, forward_axis)
    pitch = math.degrees(math.atan2(forward, math.hypot(left, az)))
    roll = math.degrees(math.atan2(left, az))
    return pitch, roll


def tilt_deg(pitch: float, roll: float) -> float:
    """The angle between the body's up axis and vertical for these pitch and roll angles."""
    c = math.cos(math.radians(pitch)) * math.cos(math.radians(roll))
    return math.degrees(math.acos(max(-1.0, min(1.0, c))))


def escape_label(onset: Optional[Twist3]) -> Optional[str]:
    """What gets the robot off: the reverse of the dominant component of the climb's command."""
    if onset is None:
        return None
    if abs(onset.vx) >= EPS:
        return "back" if onset.vx > 0 else "ahead"
    if abs(onset.wz) >= EPS:
        return "turn_right" if onset.wz > 0 else "turn_left"  # ROS yaw grows counter-clockwise
    if abs(onset.vy) >= EPS:
        return "right" if onset.vy > 0 else "left"
    return None


def opposes(cmd: Twist3, onset: Twist3) -> bool:
    """A command escapes when every component it uses reverses a component the climb used, and it
    uses at least one. A straight reverse escapes a forward arc; a forward command, a spin after a
    straight climb, or a sideways move never do."""
    if cmd.is_zero():
        return False
    for c, o in ((cmd.vx, onset.vx), (cmd.vy, onset.vy), (cmd.wz, onset.wz)):
        if abs(c) >= EPS and (abs(o) < EPS or c * o > 0):
            return False
    return True


def _clamp(value: float, limit: float) -> float:
    return max(-limit, min(limit, value))


class TiltGate:
    """Feed it IMU samples (`imu`) and commands (`command`); read `stopped`, `status` and `events`."""

    def __init__(self, params: GateParams, now: float) -> None:
        self.params = params
        self._created = now
        self._pitch_f: Optional[float] = None  # filtered raw pitch, before the level offset
        self._roll_f: Optional[float] = None
        self.last_imu_t: Optional[float] = None
        self.stopped = False
        self.reason: Optional[str] = None
        self.since: Optional[float] = None
        self.onset: Optional[Twist3] = None
        self.peak_deg = 0.0
        self.blocked_cmds = 0
        self.stops = 0
        self.events: List[str] = []
        self._over_since: Optional[float] = None
        self._under_since: Optional[float] = None
        self._last_cmd: Optional[Twist3] = None
        self._last_cmd_t: Optional[float] = None
        self._cmd: Optional[Twist3] = None  # the latest command of any kind, zeros too
        self._cmd_t: Optional[float] = None
        self._turn_t: Optional[float] = None  # the last sample that turned on the spot
        self._silent_in_tilt = False  # the IMU went silent during a tilt stop
        self.holding = False
        """The last sample was not read: the robot turns on the spot, or just did."""

    def set_params(self, params: GateParams) -> None:
        self.params = params

    # --- the estimate ---

    @property
    def pitch(self) -> Optional[float]:
        return None if self._pitch_f is None else self._pitch_f - self.params.level_offset_deg[0]

    @property
    def roll(self) -> Optional[float]:
        return None if self._roll_f is None else self._roll_f - self.params.level_offset_deg[1]

    @property
    def tilt(self) -> Optional[float]:
        pitch, roll = self.pitch, self.roll
        return None if pitch is None or roll is None else tilt_deg(pitch, roll)

    @property
    def escape(self) -> Optional[str]:
        return escape_label(self.onset) if self.stopped and self.reason == "tilt" and self.params.escape else None

    def imu(self, t: float, ax: float, ay: float, az: float, gz: Optional[float] = None) -> None:
        """One sample: the accelerometer (m/s^2) and, from a sensor that has a gyro, the yaw rate
        (rad/s about the up axis). Without `gz` every sample is read."""
        angles = angles_deg(ax, ay, az, self.params.forward_axis)
        if angles is None:
            return  # not gravity: ignored, and the silence timer keeps running
        pitch, roll = angles
        tau = self.params.filter_tau_s
        restart = self._pitch_f is None or self.last_imu_t is None or t - self.last_imu_t > 2.0 * self.params.imu_timeout_s
        if gz is not None and abs(gz) > self.params.turn_hold_rad_s > 0.0 and self._on_the_spot(t):
            self._turn_t = t
        self.holding = not restart and self._turn_t is not None and t - self._turn_t <= self.params.turn_hold_after_s
        if not self.holding:
            if restart or tau <= 0.0:
                alpha = 1.0  # first sample, or the first after a gap: restart the filter
            else:
                dt = max(0.0, t - self.last_imu_t)
                alpha = dt / (tau + dt)
            self._pitch_f = pitch if self._pitch_f is None else self._pitch_f + alpha * (pitch - self._pitch_f)
            self._roll_f = roll if self._roll_f is None else self._roll_f + alpha * (roll - self._roll_f)
        self.last_imu_t = t
        if self.stopped and self.reason == "imu_silent":
            # The sensor is back. A reading that would not stop a running robot releases it (a
            # drive reads 4-6 deg at times, so the release angle would turn a blip into a stop);
            # above the stop angle, or when the silence came during a tilt stop, it is a tilt stop.
            if not self._silent_in_tilt and (self.tilt or 0.0) <= self.params.stop_deg:
                self._release(t)
            else:
                self.reason = "tilt"
        self._decide(t)

    def _on_the_spot(self, t: float) -> bool:
        """No drive is commanded: the latest command (within onset_memory_s) moves the robot slower
        than turn_hold_max_speed, or there is none."""
        if self._cmd is None or self._cmd_t is None or t - self._cmd_t > self.params.onset_memory_s:
            return True
        return math.hypot(self._cmd.vx, self._cmd.vy) < self.params.turn_hold_max_speed

    def check(self, t: float) -> None:
        """Time-only checks (the node's timer): the IMU's silence."""
        last = self.last_imu_t if self.last_imu_t is not None else self._created
        if t - last > self.params.imu_timeout_s and self.reason != "imu_silent":
            self._silent_in_tilt = self.stopped and self.reason == "tilt"
            self._stop(t, "imu_silent")

    def _decide(self, t: float) -> None:
        tilt = self.tilt
        if tilt is None:
            return
        if not self.stopped:
            if tilt > self.params.stop_deg:
                self._over_since = t if self._over_since is None else self._over_since
                if t - self._over_since >= self.params.dwell_s:
                    self._stop(t, "tilt")
            else:
                self._over_since = None
            return
        self.peak_deg = max(self.peak_deg, tilt)
        if self.reason != "tilt":
            return
        if tilt < self.params.clear_deg:
            self._under_since = t if self._under_since is None else self._under_since
            if t - self._under_since >= self.params.clear_s and self.since is not None and t - self.since >= self.params.hold_s:
                self._release(t)
        else:
            self._under_since = None

    def _stop(self, t: float, reason: str) -> None:
        if not self.stopped:
            self.stopped = True
            self.since = t
            self.stops += 1
            self.peak_deg = self.tilt or 0.0
            self.blocked_cmds = 0
            self._under_since = None
            recent = self._last_cmd is not None and self._last_cmd_t is not None and t - self._last_cmd_t <= self.params.onset_memory_s
            self.onset = self._last_cmd if recent and not self._last_cmd.is_zero() else None
        self.reason = reason
        tilt, pitch, roll = self.tilt, self.pitch, self.roll
        angles = "no IMU" if tilt is None else f"tilt {tilt:.1f} deg (pitch {pitch:.1f}, roll {roll:.1f})"
        self.events.append(f"STOP ({reason}): {angles}; escape {self.escape or 'none'}")

    def _release(self, t: float) -> None:
        held = 0.0 if self.since is None else t - self.since
        self.events.append(f"RELEASE after {held:.1f} s: peak tilt {self.peak_deg:.1f} deg, {self.blocked_cmds} commands zeroed")
        self.stopped = False
        self.reason = None
        self.since = None
        self.onset = None
        self._over_since = None
        self._under_since = None

    # --- the gate ---

    def command(self, t: float, cmd: Twist3) -> Tuple[Twist3, bool]:
        """The command to pass on and whether it is the caller's own. Zeros always pass; while
        stopped only the escape passes (clamped); anything else becomes zeros."""
        self.check(t)
        self._cmd, self._cmd_t = cmd, t
        if cmd.is_zero():
            return Twist3(), True
        if not self.stopped:
            self._last_cmd, self._last_cmd_t = cmd, t
            return cmd, True
        if self.escape is not None and self.onset is not None and opposes(cmd, self.onset):
            limit, turn = self.params.escape_max_speed, self.params.escape_max_turn
            return Twist3(_clamp(cmd.vx, limit), _clamp(cmd.vy, limit), _clamp(cmd.wz, turn)), True
        self.blocked_cmds += 1
        return Twist3(), False

    def status(self, t: float) -> Dict[str, object]:
        tilt, pitch, roll = self.tilt, self.pitch, self.roll
        return {
            "guard": True,
            "stopped": self.stopped,
            "reason": self.reason,
            "pitch_deg": None if pitch is None else round(pitch, 1),
            "roll_deg": None if roll is None else round(roll, 1),
            "tilt_deg": None if tilt is None else round(tilt, 1),
            "onset": None if self.onset is None else self.onset.as_dict(),
            "escape": self.escape,
            "since_s": None if self.since is None else round(t - self.since, 1),
            "blocked_cmds": self.blocked_cmds,
            "imu_age_s": None if self.last_imu_t is None else round(t - self.last_imu_t, 2),
            "turn_hold": self.holding,
            "stops": self.stops,
            "stop_deg": self.params.stop_deg,
            "clear_deg": self.params.clear_deg,
        }
