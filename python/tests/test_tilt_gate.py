"""The tilt guard's decisions (ros2_ws/src/bot_ws/src/startup/scripts/tilt_gate.py), offline.

Exact geometry, the stop/release timing and the escape rule on constructed samples, then the real
robot's IMU recordings in tests/data/imu/ (made on the robot with `bin/nav/tilt_watch.py --record`):
level.csv (idle on the floor) must never stop the robot; lift.csv (the front lifted by hand, held,
set down) must stop while lifted and release once it is down; turns.csv (4 minutes of the brain
driving the robot around people, with the gyro) must not stop it, though it did 4 times before the
turn hold. The recordings carry the sensor's real noise; until they exist those tests are skipped,
not faked.
"""
from __future__ import annotations

import csv
import importlib.util
import math
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
GATE_FILE = ROOT / "ros2_ws/src/bot_ws/src/startup/scripts/tilt_gate.py"
DATA = Path(__file__).parent / "data" / "imu"
G = 9.81
HZ = 50.0

_spec = importlib.util.spec_from_file_location("tilt_gate", GATE_FILE)
assert _spec is not None and _spec.loader is not None
tilt_gate = importlib.util.module_from_spec(_spec)
sys.modules["tilt_gate"] = tilt_gate  # dataclasses resolve the module's annotations through sys.modules
_spec.loader.exec_module(tilt_gate)

GateParams, TiltGate, Twist3 = tilt_gate.GateParams, tilt_gate.TiltGate, tilt_gate.Twist3
LEVEL = GateParams(level_offset_deg=(0.0, 0.0))
FORWARD = Twist3(vx=0.1)
ROBOT_HOLD_AFTER = LEVEL.turn_hold_after_s


def gravity(pitch_deg: float, roll_deg: float) -> tuple[float, float, float]:
    """The accelerometer reading of a body at these angles (the inverse of tilt_gate.angles_deg)."""
    p, r = math.radians(pitch_deg), math.radians(roll_deg)
    return G * math.sin(p), G * math.cos(p) * math.sin(r), G * math.cos(p) * math.cos(r)


def feed(gate: TiltGate, t0: float, seconds: float, pitch: float = 0.0, roll: float = 0.0, cmd: Twist3 | None = None,
         gz: float | None = None) -> float:
    """Samples at 50 Hz for `seconds` from t0 at a steady attitude (and yaw rate `gz`, rad/s, when
    given), with a command relayed every 0.1 s when given; returns the time reached."""
    t = t0
    steps = int(round(seconds * HZ))
    for i in range(steps):
        t = t0 + (i + 1) / HZ
        gate.imu(t, *gravity(pitch, roll), gz)
        if cmd is not None and i % 5 == 0:
            gate.command(t, cmd)
    return t


def test_angles_of_a_level_and_a_tilted_body():
    assert tilt_gate.angles_deg(0.0, 0.0, G) == (0.0, 0.0)
    pitch, roll = tilt_gate.angles_deg(*gravity(10.0, 0.0))
    assert pitch == pytest.approx(10.0) and roll == pytest.approx(0.0)
    pitch, roll = tilt_gate.angles_deg(*gravity(0.0, -8.0))
    assert pitch == pytest.approx(0.0) and roll == pytest.approx(-8.0)
    pitch, roll = tilt_gate.angles_deg(*gravity(10.0, 10.0))
    assert tilt_gate.tilt_deg(pitch, roll) == pytest.approx(math.degrees(math.acos(math.cos(math.radians(10)) ** 2)))
    assert tilt_gate.angles_deg(0.0, 0.0, 0.0) is None  # free fall or a dead sensor is not gravity


def test_the_level_offset_is_taken_out():
    gate = TiltGate(GateParams(level_offset_deg=(-0.3, -0.5)), 0.0)
    feed(gate, 0.0, 2.0, pitch=-0.3, roll=-0.5)
    assert gate.pitch == pytest.approx(0.0, abs=0.01) and gate.roll == pytest.approx(0.0, abs=0.01)
    assert gate.tilt == pytest.approx(0.0, abs=0.02)


def test_a_forward_climb_stops_after_the_dwell_and_only_backing_off_passes():
    gate = TiltGate(LEVEL, 0.0)
    t = feed(gate, 0.0, 1.0, cmd=FORWARD)
    assert not gate.stopped
    # the front rides onto a 3 cm book: about 9 degrees nose up
    onset = t
    t = feed(gate, t, 1.0, pitch=9.0, cmd=FORWARD)
    assert gate.stopped and gate.reason == "tilt"
    delay = gate.since - onset
    # the filter needs ~0.4 s to see 7 of the 9 degrees, then the dwell
    assert LEVEL.dwell_s <= delay <= LEVEL.dwell_s + 0.5, f"stopped {delay:.2f} s after the climb began"
    assert gate.onset == FORWARD and gate.escape == "back"
    zeroed_during_climb = gate.blocked_cmds  # the drive's own commands after the stop
    assert zeroed_during_climb >= 1
    assert gate.command(t, FORWARD) == (Twist3(), False)
    assert gate.command(t, Twist3(wz=0.4)) == (Twist3(), False)
    assert gate.command(t, Twist3(vy=0.1)) == (Twist3(), False)
    assert gate.command(t, Twist3(vx=-0.3)) == (Twist3(vx=-0.1), True)  # the escape, clamped
    assert gate.command(t, Twist3(vx=-0.05, wz=0.2)) == (Twist3(), False)  # not a reverse of the climb
    assert gate.command(t, Twist3()) == (Twist3(), True)  # zeros always pass
    assert gate.blocked_cmds == zeroed_during_climb + 4
    assert gate.events[0].startswith("STOP (tilt)")


def test_release_needs_level_for_clear_s_and_hold_s_after_the_stop():
    gate = TiltGate(LEVEL, 0.0)
    t = feed(gate, 0.0, 0.5, cmd=FORWARD)
    t = feed(gate, t, 1.0, pitch=12.0, cmd=FORWARD)
    assert gate.stopped
    stopped_at = gate.since
    t = feed(gate, t, 0.2)  # back on the floor
    assert gate.stopped, "released before clear_s"
    t = feed(gate, t, 1.0)
    assert not gate.stopped and gate.reason is None and gate.onset is None
    assert t - stopped_at >= LEVEL.hold_s
    assert any(e.startswith("RELEASE") for e in gate.events)
    assert gate.command(t, FORWARD) == (FORWARD, True)


def test_an_arc_climb_lets_a_straight_reverse_pass():
    gate = TiltGate(LEVEL, 0.0)
    arc = Twist3(vx=0.1, wz=0.3)
    t = feed(gate, 0.0, 0.5, cmd=arc)
    t = feed(gate, t, 1.0, pitch=10.0, cmd=arc)
    assert gate.stopped and gate.escape == "back"
    assert gate.command(t, Twist3(vx=-0.1)) == (Twist3(vx=-0.1), True)
    assert gate.command(t, Twist3(wz=-0.3)) == (Twist3(wz=-0.3), True)  # unwinding the turn also opposes it
    assert gate.command(t, Twist3(vx=0.05)) == (Twist3(), False)


def test_a_door_threshold_bump_does_not_stop():
    gate = TiltGate(LEVEL, 0.0)
    t = feed(gate, 0.0, 1.0, cmd=FORWARD)
    t = feed(gate, t, 0.4, pitch=4.5, cmd=FORWARD)  # one axle on a 1.5 cm threshold
    t = feed(gate, t, 1.0, cmd=FORWARD)
    assert not gate.stopped and gate.stops == 0


def test_a_lift_while_idle_passes_nothing_until_level():
    gate = TiltGate(LEVEL, 0.0)
    t = feed(gate, 0.0, 3.0)  # idle for a while: no recent command
    t = feed(gate, t, 1.0, pitch=15.0)
    assert gate.stopped and gate.onset is None and gate.escape is None
    assert gate.command(t, Twist3(vx=-0.1)) == (Twist3(), False)
    assert gate.command(t, FORWARD) == (Twist3(), False)


def test_a_silent_imu_stops_and_the_sensor_returning_level_releases():
    gate = TiltGate(LEVEL, 0.0)
    t = feed(gate, 0.0, 0.5, cmd=FORWARD)
    assert gate.command(t + 0.5, FORWARD) == (FORWARD, True)
    assert gate.command(t + 1.2, FORWARD) == (Twist3(), False)
    assert gate.stopped and gate.reason == "imu_silent"
    assert gate.command(t + 1.3, Twist3(vx=-0.1)) == (Twist3(), False)  # no escape without a sensor
    gate.imu(t + 2.0, *gravity(0.0, 0.0))
    assert not gate.stopped
    assert gate.command(t + 2.0, FORWARD) == (FORWARD, True)


def test_a_silent_imu_that_returns_tilted_becomes_a_tilt_stop():
    gate = TiltGate(LEVEL, 0.0)
    t = feed(gate, 0.0, 0.5, cmd=FORWARD)
    gate.check(t + 1.5)
    assert gate.reason == "imu_silent"
    feed(gate, t + 1.5, 0.5, pitch=12.0)
    assert gate.stopped and gate.reason == "tilt"


def test_a_silent_imu_that_returns_between_the_release_and_stop_angles_releases():
    """Run 8, 2026-12-31: the IMU fell silent during a drive that read 5 deg; the release angle (4)
    turned the blip into a tilt stop that ended the drive. A reading that does not stop a running
    robot must not keep a stopped one."""
    gate = TiltGate(LEVEL, 0.0)
    t = feed(gate, 0.0, 1.0, pitch=5.0, cmd=FORWARD)
    assert not gate.stopped
    gate.check(t + 1.2)
    assert gate.reason == "imu_silent"
    feed(gate, t + 1.2, 0.1, pitch=5.0)
    assert not gate.stopped
    assert gate.command(t + 1.4, FORWARD) == (FORWARD, True)


def test_a_silent_imu_during_a_tilt_stop_keeps_the_tilt_stop():
    gate = TiltGate(LEVEL, 0.0)
    t = feed(gate, 0.0, 0.5, cmd=FORWARD)
    t = feed(gate, t, 1.0, pitch=12.0, cmd=FORWARD)
    assert gate.stopped and gate.reason == "tilt"
    t = feed(gate, t, 1.0, pitch=5.0)  # backing off: under the stop angle, over the release angle
    gate.check(t + 1.2)
    assert gate.reason == "imu_silent"
    feed(gate, t + 1.2, 0.1, pitch=5.0)
    assert gate.stopped and gate.reason == "tilt"


def test_a_turn_on_the_spot_is_not_read_as_a_tilt():
    """Turning shakes the accelerometer (9-11 deg at 1 rad/s) while the body stays level; the last
    reading before the turn stands until turn_hold_after_s after it."""
    gate = TiltGate(LEVEL, 0.0)
    t = feed(gate, 0.0, 1.0, cmd=Twist3(wz=1.0), gz=0.0)
    t = feed(gate, t, 2.0, pitch=10.0, cmd=Twist3(wz=1.0), gz=1.0)
    assert not gate.stopped and gate.holding and gate.tilt == pytest.approx(0.0, abs=0.01)
    t = feed(gate, t, 0.4, cmd=Twist3(), gz=0.0)
    assert gate.holding, "still inside turn_hold_after_s"
    feed(gate, t, 1.0, cmd=Twist3(), gz=0.0)
    assert not gate.holding and not gate.stopped and gate.stops == 0


def test_a_tilt_from_a_turn_on_the_spot_is_caught_when_the_turn_ends():
    gate = TiltGate(LEVEL, 0.0)
    t = feed(gate, 0.0, 1.0, gz=0.0)
    t = feed(gate, t, 2.0, pitch=10.0, cmd=Twist3(wz=1.0), gz=1.0)
    assert not gate.stopped
    end = t
    feed(gate, t, 1.5, pitch=10.0, gz=0.0)  # the turn ended on something: still tilted
    assert gate.stopped and gate.reason == "tilt"
    rise = LEVEL.filter_tau_s * math.log(10.0 / (10.0 - LEVEL.stop_deg))  # the filter from 0 to stop_deg
    assert gate.since - end <= ROBOT_HOLD_AFTER + rise + LEVEL.dwell_s + 0.05


def test_a_drive_that_turns_is_read():
    gate = TiltGate(LEVEL, 0.0)
    t = feed(gate, 0.0, 1.0, cmd=FORWARD, gz=0.0)
    feed(gate, t, 1.0, pitch=10.0, cmd=Twist3(vx=0.1, wz=0.5), gz=0.5)
    assert gate.stopped and gate.reason == "tilt" and not gate.holding


def test_a_sensor_without_a_gyro_reads_every_sample():
    gate = TiltGate(LEVEL, 0.0)
    t = feed(gate, 0.0, 1.0, cmd=Twist3(wz=1.0))
    feed(gate, t, 1.0, pitch=10.0, cmd=Twist3(wz=1.0))
    assert gate.stopped


def test_the_turn_hold_is_off_at_zero():
    gate = TiltGate(GateParams(level_offset_deg=(0.0, 0.0), turn_hold_rad_s=0.0), 0.0)
    t = feed(gate, 0.0, 1.0, cmd=Twist3(wz=1.0), gz=1.0)
    feed(gate, t, 1.0, pitch=10.0, cmd=Twist3(wz=1.0), gz=1.0)
    assert gate.stopped


def test_parameters_change_live():
    gate = TiltGate(LEVEL, 0.0)
    t = feed(gate, 0.0, 1.0, pitch=5.0, cmd=FORWARD)
    assert not gate.stopped
    gate.set_params(GateParams(level_offset_deg=(0.0, 0.0), stop_deg=4.0, clear_deg=2.0))
    feed(gate, t, 0.5, pitch=5.0, cmd=FORWARD)
    assert gate.stopped


# --- the real robot's recordings ---


ROBOT = GateParams(forward_axis="y", level_offset_deg=(0.7, 0.6))
"""The robot's own mounting (config/tilt_guard.yaml): the ICM20948's +y points forward."""


def _replay(name: str, params: GateParams, gyro: bool = True) -> tuple[TiltGate, list[tuple[float, bool, float, float]]]:
    """Feed a recording through a gate (with its yaw rate when it has one and `gyro`); the trace
    holds (t, stopped, front-up pitch, tilt) per sample."""
    path = DATA / name
    if not path.is_file():
        pytest.skip(f"no recording {path.relative_to(ROOT)} yet: make it on the robot with bin/nav/tilt_watch.py --record")
    gate = TiltGate(params, 0.0)
    trace = []
    with path.open(encoding="utf-8") as handle:
        for row in csv.DictReader(handle):
            t = float(row["t"])
            gz = float(row["gz"]) if gyro and row.get("gz") else None
            gate.imu(t, float(row["ax"]), float(row["ay"]), float(row["az"]), gz)
            gate.check(t)
            trace.append((t, gate.stopped, gate.pitch or 0.0, gate.tilt or 0.0))
    assert trace, f"{name} is empty"
    return gate, trace


def test_recorded_level_floor_never_stops():
    gate, trace = _replay("level.csv", ROBOT)
    assert gate.stops == 0, f"the guard stopped {gate.stops} times on a level floor (peak tilt {gate.peak_deg:.1f} deg)"
    assert trace[-1][0] >= 5.0, "record at least 5 s at rest"
    assert max(tilt for _, _, _, tilt in trace) < ROBOT.clear_deg, "the idle floor should read well under the release angle"


def test_recorded_lift_of_the_front_reads_as_pitch_up_and_stops():
    """2026-12-01: the front lifted by hand (the guard tripped at 9.5 deg; the recording ends while
    the robot is still up because the session script fell over on a stale destination). The front
    going up must read as positive pitch (the axis mapping) and the gate must stop, no earlier than
    the dwell after the filtered tilt crossed stop_deg and no later than it plus the filter's lag."""
    gate, trace = _replay("lift.csv", ROBOT)
    crossing = next((t for t, _, _, tilt in trace if tilt > ROBOT.stop_deg), None)
    assert crossing is not None, "the recording never reaches the stop angle"
    assert all(not stopped for t, stopped, _, _ in trace if t < crossing), "stopped before the tilt crossed stop_deg"
    end_t, end_stopped, end_pitch, end_tilt = trace[-1]
    assert end_pitch > ROBOT.stop_deg, f"lifting the front should read as pitch up; the recording ends at pitch {end_pitch:.1f} deg"
    if end_t - crossing >= ROBOT.dwell_s + 0.1:
        assert gate.stops >= 1 and gate.since is not None, "the lift never stopped the robot"
        assert ROBOT.dwell_s <= gate.since - crossing <= ROBOT.dwell_s + 0.5, f"stopped {gate.since - crossing:.2f} s after the crossing"
    else:
        assert end_tilt > ROBOT.stop_deg, "the recording ends before the dwell completes, but tilted"
    lowered = [t for t, _, _, tilt in trace if t > crossing and tilt < ROBOT.clear_deg]
    if lowered and end_t - lowered[0] >= ROBOT.clear_s + ROBOT.hold_s:
        assert not end_stopped, "set down level for long enough, yet still stopped"


def test_recorded_turns_around_people_do_not_stop():
    """2026-12-31 23:28-23:32: the brain turning and driving the robot near people (recorded from
    pj-ubuntu, accelerometer and gyro). Without the turn hold the gate stops 4 times, each during a
    turn on the spot at about 1 rad/s that the gyro shows level within a degree or so."""
    without, _ = _replay("turns.csv", ROBOT, gyro=False)
    assert without.stops >= 3, f"the recording should show the false stops it was kept for ({without.stops})"
    gate, trace = _replay("turns.csv", ROBOT)
    assert gate.stops == 0, f"the guard stopped {gate.stops} times on turns (peak tilt {gate.peak_deg:.1f} deg)"
    peak = max(tilt for t, _, _, tilt in trace if t > 1.0)  # the filter starts on the first sample, mid-turn
    assert peak < ROBOT.stop_deg - 2.0, f"peak reading {peak:.1f} deg leaves too little margin to the stop angle"
