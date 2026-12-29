#!/usr/bin/env python3
"""Fly the six intercept scenarios on an already running simulator and write a summary.

Scenarios (SCENARIOS below): the acceptance, hand-held-launcher, latch, fast-unlatched, user and
airborne-handover geometries of airsim_intercept_mission.py. Each repetition flies every selected
scenario once, so no scenario owns a time window of the simulator.

Per flight, under <out>/<scenario>_r<i>/:
  mission/       the mission script's own artifacts (report.json, interceptor.log, balloon.log, ...)
  console.log    the mission script's console output
  truth.csv      simulator ground truth of both vehicles at --truth-hz. Its first 18 columns are
                 those of tools/airsim_diag/recorder.py, so summarize.contact_geometry reads it.
  events.csv     /fpv/mission_state transitions (wall clock)
  batch.json     how the flight was run (command, exit code, duration, leftovers cleaned up)
Afterwards every flight is analysed (outcome, pre-strike miss from the truth, launch-phase
verdict, return-to-home) and checked against the criteria; results.json and summary.md go to <out>.

    source /opt/ros/jazzy/setup.bash && source ~/workspace/fpv_ws/install/setup.bash
    python3 src/test/sitl/airsim_scenario_batch.py --repeats 3
    python3 src/test/sitl/airsim_scenario_batch.py --analyze /tmp/bf_scenarios/<batch>

The script never starts or stops the simulator: it must already be running, with nothing else
using the mission's ROS domain, the SITL ports (5761/5763) or the RC stream (UDP 9004).
Exit code: 0 every selected scenario met its criteria, 1 at least one did not, 2 the batch did
not complete (simulator unreachable, interrupted, nothing flown) or a scenario could not be
judged for lack of data.
"""

import argparse
import contextlib
import csv
import json
import math
import os
import re
import signal
import statistics
import subprocess
import sys
import threading
import time
from dataclasses import dataclass
from pathlib import Path

HERE = Path(__file__).resolve().parent
MISSION = HERE / "airsim_intercept_mission.py"
DEFAULT_CONFIG = HERE / "airsim_intercept_mission.yaml"
# src/test/sitl -> repository root (the mission's working directory); a copy kept somewhere
# else has no repository above it and must still import.
REPO_ROOT = HERE.parents[2] if len(HERE.parents) > 2 else HERE
VEHICLE, TARGET = "Copter", "TargetDrone"
MISSION_STATE_TOPIC = "/fpv/mission_state"
OUT_ROOT = Path("/tmp/bf_scenarios")

TRUTH_COLUMNS = ["t_wall0", "t_wall1",
                 "cpx", "cpy", "cpz", "cvx", "cvy", "cvz", "cqw", "cqx", "cqy", "cqz",
                 "tpx", "tpy", "tpz", "tvx", "tvy", "tvz"]
BOOST_END = re.compile(r"Launch boost ended at t\+([0-9.]+) s (?:by|at) the ([a-z ]+?)(?::| at)")
# The node's one-line verdict for a mission triggered in the air from rest (controller.standing_start).
STANDING_START = "Standing start (triggered in the air"
BALLOON_BACK = re.compile(r"back on the \w+ reference ([0-9.]+) s after the strike "
                          r"\(largest offset ([0-9.]+) m\)")
MISSION_EMITTED = re.compile(r"\[mission (\d\d):(\d\d):(\d\d)\] bridge emitted MISSION")
INTERCEPT_LINE = re.compile(r"\[mission (\d\d):(\d\d):(\d\d)\] (INTERCEPT|missed pass|target lost)")
# The mission's outcome lines on its console: the fallback for an engagement whose report.json was
# never written (the post-strike tumble, a batch interrupted during the return).
HIT_DISTANCE = 1.0   # m, the mission script's common-world ground-truth intercept threshold
CONSOLE_OUTCOMES = (
    (re.compile(r"\[mission \d\d:\d\d:\d\d\] INTERCEPT: closest approach (?P<distance>[0-9.]+) m"), "hit"),
    (re.compile(r"\[mission \d\d:\d\d:\d\d\] missed pass: .*? from (?P<distance>[0-9.]+) m"), "opening_range"),
    (re.compile(r"\[mission \d\d:\d\d:\d\d\] target lost for [0-9.]+ s; closest approach (?P<distance>[0-9.]+) m"),
     "lost"))
# The mission script's own processes, recognised by what they are (argv[0], the script or the
# launch package), never by searching argument text: a shell or an editor whose command line
# merely mentions one of these names must not be touched.
MISSION_SCRIPTS = ("airsim_intercept_mission.py", "airsim_balloon_target.py", "sitl_joystick.py")
# interceptor_node_relative_imm_ukf was the interceptor's binary name until 2026-12-28: a stale one
# of an earlier batch, or of a workspace not yet renamed, is still recognised by it.
NODE_BINARIES = ("interceptor_node", "interceptor_node_relative_imm_ukf",
                 "custom_link_bridge_node", "airsim_tracker_node")
LAUNCH_PACKAGES = ("apm_bridge", "airsim_tracker", "drone_interceptor")
SITL_BINARY = "betaflight_SITL.elf"
BLOWUP_SPEED_M_S = 100.0               # the simulator's physics has diverged far beyond this


@dataclass(frozen=True)
class Scenario:
    key: str
    name: str                           # used in the summary
    geometry: str
    airborne: bool                      # True: no launcher; RC takeoff, hover, then the handover
    args: tuple                         # mission-script arguments after the common ones
    variants: tuple = ()                # further argument tuples, one per flight, round robin


# The hand-held launcher's conditions, alternated flight by flight: the two real hand-held
# launches of 2026-12-11 - where the balloon was in the image at the launch (degrees above / left
# of its centre) and the craft's roll.
HANDHELD_CONDITIONS = (
    ("--handheld-target-up", "9.0", "--handheld-target-left", "3.5", "--handheld-roll", "19.0"),
    ("--handheld-target-up", "7.3", "--handheld-target-left", "0.6", "--handheld-roll", "0.0"),
)

SCENARIOS = {
    "acceptance": Scenario(
        "acceptance", "验收", "轨道 8 m @ 2.5 m/s,期望闭合 30 m/s,无锁托盘", False,
        ("--balloon-orbit-radius", "8.0", "--balloon-orbit-speed", "2.5", "--guidance-speed", "30.0")),
    "handheld": Scenario(
        "handheld", "手持发射器", "验收几何,手持发射器(气球偏出画面中心、带滚转、手抖 2°/s)", False,
        ("--balloon-orbit-radius", "8.0", "--balloon-orbit-speed", "2.5", "--guidance-speed", "30.0",
         "--handheld-launcher", "--handheld-tremor", "2.0"), HANDHELD_CONDITIONS),
    "latch": Scenario(
        "latch", "卡扣", "轨道 10 m @ 3 m/s,期望闭合 60 m/s,托盘保持 0.5 s 后释放", False,
        ("--balloon-orbit-radius", "10.0", "--balloon-orbit-speed", "3.0", "--guidance-speed", "60.0",
         "--launcher-release-delay", "0.5")),
    "fast": Scenario(
        "fast", "快速无锁", "轨道 10 m @ 3 m/s,期望闭合 60 m/s,无锁托盘", False,
        ("--balloon-orbit-radius", "10.0", "--balloon-orbit-speed", "3.0", "--guidance-speed", "60.0")),
    "user": Scenario(
        "user", "用户场景", "轨道 20 m @ 5 m/s,期望闭合 40 m/s,无锁托盘", False,
        ("--balloon-orbit-radius", "20.0", "--balloon-orbit-speed", "5.0", "--guidance-speed", "40.0")),
    "hover": Scenario(
        "hover", "悬停交接", "轨道 20 m @ 5 m/s,期望闭合 40 m/s,遥控起飞、悬停后在轨道相位 0° 交接"
        "(气球在最远点,以全速横穿视线)", True,
        ("--no-launcher", "--balloon-orbit-radius", "20.0", "--balloon-orbit-speed", "5.0",
         "--guidance-speed", "40.0", "--handover-phase", "0")),
}


@dataclass
class Criteria:
    min_hit_rate: float = 1.0           # over the flights that attempted the intercept
    max_median_miss_m: float = 0.5      # pre-strike miss of the passes
    max_miss_m: float = 1.0


# --------------------------------------------------------------------------- analysis helpers

def read_text(path):
    try:
        return Path(path).read_text(errors="replace")
    except OSError:
        return None


def read_json(path):
    try:
        with open(path) as f:
            return json.load(f)
    except (OSError, ValueError):
        return None


def read_truth(path):
    """truth.csv -> [(t, c_pos(3), c_vel(3), t_pos(3), t_vel(3))]; [] when missing or empty."""
    rows = []
    try:
        with open(path) as f:
            r = csv.reader(f)
            head = next(r)
            for line in r:
                try:
                    if len(line) >= 18:
                        rows.append((float(line[0]), *map(float, line[2:8]), *map(float, line[12:18])))
                except ValueError:
                    continue                        # a truncated last line while a flight still runs
    except (OSError, StopIteration):
        return []
    return rows


def read_mission_events(path):
    """events.csv -> [(t_wall, mission_on)], transitions only; [] when missing."""
    events = []
    try:
        with open(path) as f:
            r = csv.reader(f)
            next(r)
            for line in r:
                try:
                    if len(line) >= 2:
                        events.append((float(line[0]), line[1].strip().lower() in ("1", "true")))
                except ValueError:
                    continue
    except (OSError, StopIteration):
        return []
    return events


def mission_window(events_path, console, truth, reference_time):
    """Wall-clock (start, end) of the engagement, or None.

    start: MISSION switched on; end: 1 s after it switched off (or after the last truth sample
    when it never did). Without events (no ROS in this process) the console's MISSION and outcome
    lines stand in, with their 1 s resolution."""
    on = [t for t, state in read_mission_events(events_path) if state]
    if on:
        off = [t for t, state in read_mission_events(events_path) if not state and t > on[0]]
        end = off[0] if off else (truth[-1][0] if truth else on[0])
        return on[0], end + 1.0
    if not console or reference_time is None:
        return None
    emitted, outcome = MISSION_EMITTED.search(console), INTERCEPT_LINE.search(console)
    if not emitted:
        return None

    def epoch(match):
        lt = time.localtime(reference_time)
        return time.mktime((lt.tm_year, lt.tm_mon, lt.tm_mday, int(match.group(1)),
                            int(match.group(2)), int(match.group(3)), 0, 0, -1))
    start = epoch(emitted) - 1.0                       # the line is stamped at whole seconds
    # To the end of the recording: the outcome line is printed up to 2 s after the closest
    # approach, with only 1 s of resolution.
    return start, (truth[-1][0] if truth else ((epoch(outcome) if outcome else reference_time) + 1.0))


def closing(row):
    """The range is still shrinking at this truth row ((t, c_pos, c_vel, t_pos, t_vel))."""
    return sum((t - c) * (vt - vc) for t, c, vt, vc in zip(row[7:10], row[1:4], row[10:13], row[4:7])) < 0.0


# The strike in the truth, between two samples: the simulator's answer to it. The balloon's velocity
# changes by more than STRIKE_BALLOON_JUMP_M_S (thrown in Impulse, shoved in Push, parked where it
# burst in Burst); nothing else moves it that fast. The interceptor's SPEED falling by more than
# STRIKE_SPEED_DROP_M_S is the fallback, for a balloon that stood still and so shows no change.
# Skip pairs further apart than max(STRIKE_MAX_DT_S, 2.4 * median_dt) so a recorder hiccup during a
# braking pass is not mistaken for a strike while lower --truth-hz rates still work.
STRIKE_BALLOON_JUMP_M_S = 2.0
STRIKE_SPEED_DROP_M_S = 3.0
STRIKE_MAX_DT_S = 0.06


def pre_strike_pass(truth, start, end):
    """The pass as it would have been without the strike, from the truth inside [start, end].

    Every hit ends with the interceptor striking the balloon, and the simulator answers the
    strike with a finite-mass exchange (FastPhysicsEngine.SoftTarget.ContactMode in its settings,
    2026-12-08), so the recorded minimum distance lies after it and describes the collision
    response. The strike is the first sample, from the first one within 5 m up to one past the
    minimum (the pair is closing until the strike, so the strike lies at most one sample past
    it: a pushed pair separates straight from the contact), at which the balloon's velocity
    changed by more than 2 m/s since the sample before, or else at which the interceptor's speed
    fell by more than 3 m/s. The balloon comes first because the interceptor's speed loss depends
    on the geometry: an oblique hit (the user scenario's crossing balloon) or the Burst mode costs
    it under 3 m/s, so the speed rule alone missed the strike (strike=False) and fell back to the
    closest/last-closing post-exchange sample (2026-12-09: 0.74-0.84 m where the pass had come
    within 0.29-0.44 m).
    The last sample before the strike is carried straight on. Without such a sample (a miss, a
    graze) the last sample on the way in is carried on to the interpolated closest approach.
    Either way the result is the closest approach of the free pass.

    -> None, or dict(strike, closest_m, miss_m, up_m, cross_m, t_closest):
       up positive = interceptor below the target; cross = where the target is relative to the
       interceptor's passage, positive to the right of the target's heading (the sign convention
       of summarize.contact_geometry: an interceptor passing east of a northbound target, as in
       today's lateral misses, reads negative)."""
    win = [row for row in truth if start <= row[0] <= end and all(math.isfinite(v) for v in row[1:])]
    if len(win) < 5:
        return None
    dts = sorted(win[k][0] - win[k - 1][0] for k in range(1, len(win)) if win[k][0] > win[k - 1][0])
    max_dt = max(STRIKE_MAX_DT_S, 2.4 * dts[len(dts) // 2]) if dts else STRIKE_MAX_DT_S
    dist = [math.dist(row[7:10], row[1:4]) for row in win]
    j = min(range(len(win)), key=lambda i: dist[i])
    speed = [math.sqrt(sum(v * v for v in row[4:7])) for row in win]
    strike = None
    near = [i for i, d in enumerate(dist) if d < 5.0]
    for i in (range(near[0] + 1, min(len(win) - 1, j + 1) + 1) if near else ()):
        if win[i][0] - win[i - 1][0] > max_dt:
            continue
        thrown = math.dist(win[i][10:13], win[i - 1][10:13]) > STRIKE_BALLOON_JUMP_M_S
        if thrown or speed[i] - speed[i - 1] < -STRIKE_SPEED_DROP_M_S:
            strike = i
            break
    if strike is None:
        pre = j
        while pre > 0 and not closing(win[pre]):                 # the last sample on the way in
            pre -= 1
    else:
        pre = strike - 1
    row = win[pre]
    rel = [t - c for t, c in zip(row[7:10], row[1:4])]         # target minus interceptor, NED
    vel = [t - c for t, c in zip(row[10:13], row[4:7])]
    vv = sum(v * v for v in vel)
    tau = max(-sum(r * v for r, v in zip(rel, vel)) / vv, 0.0) if vv > 1e-6 else 0.0
    carried = [r + v * tau for r, v in zip(rel, vel)]
    heading = math.hypot(row[10], row[11])
    hx, hy = (row[10] / heading, row[11] / heading) if heading > 1e-6 else (0.0, 0.0)
    return dict(strike=strike is not None, closest_m=dist[j], miss_m=math.sqrt(sum(c * c for c in carried)),
                up_m=-carried[2], cross_m=carried[1] * hx - carried[0] * hy,
                t_closest=win[j][0])


def flight_start(truth, origin, started):
    """Wall time from which the truth shows this flight. The recorder starts before the mission
    script resets the simulator, so its first samples are the previous flight's last state - and a
    simulator that blew up stays blown up until that reset (2026-12-07: two handover flights were
    flagged for the previous flight's divergence). The flight begins at the first sample with the
    craft within 5 m of the takeoff point the mission recorded; without that, 3 s after the
    mission script was launched (it resets the simulator first thing), when that moment lies in
    the record; otherwise the whole record."""
    if origin is not None:
        for row in truth:
            if math.hypot(row[1] - origin[0], row[2] - origin[1]) <= 5.0:
                return row[0]
    if started and truth and truth[0][0] <= started + 3.0 <= truth[-1][0]:
        return started + 3.0
    return None


def physics_diverged(truth, start=None, end=None):
    """The simulator's physics blew up during the flight (speed or position beyond any flight)."""
    for row in truth:
        if (start is not None and row[0] < start) or (end is not None and row[0] > end):
            continue
        if not all(math.isfinite(v) for v in row[1:]) \
                or max(math.sqrt(sum(v * v for v in row[4:7])), math.sqrt(sum(v * v for v in row[10:13]))) > BLOWUP_SPEED_M_S:
            return True
    return False


def number(value):
    return float(value) if isinstance(value, (int, float)) and math.isfinite(value) else None


def finite_tuple(values, size):
    """A JSON list of `size` finite numbers as a tuple, else None."""
    if not isinstance(values, list) or len(values) != size:
        return None
    numbers = [number(v) for v in values]
    return None if any(v is None for v in numbers) else tuple(numbers)


HELD_WINDOW_S = 5.0                       # before MISSION comes on: the craft is still held then


def held_sway_dps(path, until, seconds=HELD_WINDOW_S):
    """rms body angular velocity per axis (deg/s) of the interceptor over the `seconds` up to
    0.1 s before the wall time `until` (MISSION coming on: the craft is still held), from the
    quaternions of truth.csv - the sway of whatever held it, measured by the batch's own
    recorder and not by the mission. None without at least half a second of samples."""
    samples = []
    try:
        with open(path) as f:
            reader = csv.reader(f)
            next(reader)
            for line in reader:
                try:
                    if len(line) >= 12:
                        t, q = float(line[0]), [float(v) for v in line[8:12]]       # w, x, y, z
                        if until - seconds <= t <= until - 0.1:
                            norm = math.sqrt(sum(v * v for v in q))
                            samples.append((t, *(v / norm for v in q)) if norm > 1e-9 else None)
                except ValueError:
                    continue                        # a truncated last line while a flight still runs
        samples = [s for s in samples if s is not None]
        if len(samples) < 2 or samples[-1][0] - samples[0][0] < 0.5:
            return None
        # Samples further apart than this are a gap in the record, not a slower recorder: the
        # recording's own period is the median interval (--truth-hz 10 is a usable rate).
        gaps = sorted(b[0] - a[0] for a, b in zip(samples, samples[1:]) if b[0] > a[0])
        max_dt = max(0.1, 3.0 * gaps[len(gaps) // 2]) if gaps else 0.1
        squares = [0.0, 0.0, 0.0]
        count = 0
        for (t0, w0, x0, y0, z0), (t1, w1, x1, y1, z1) in zip(samples, samples[1:]):
            dt = t1 - t0
            if not 1e-3 < dt <= max_dt:
                continue
            # q0^-1 * q1: the turn from one sample to the next, in the body's own axes
            v = [w0 * x1 - w1 * x0 - y0 * z1 + z0 * y1,
                 w0 * y1 - w1 * y0 - z0 * x1 + x0 * z1,
                 w0 * z1 - w1 * z0 - x0 * y1 + y0 * x1]
            w = w0 * w1 + x0 * x1 + y0 * y1 + z0 * z1
            size = math.sqrt(sum(c * c for c in v))
            if w < 0:
                v, w = [-c for c in v], -w
            if size > 1e-12:
                angle = 2 * math.atan2(size, w) / dt
                squares = [s + (c / size * angle) ** 2 for s, c in zip(squares, v)]
            count += 1                    # a still craft counts too: its sway is zero
    except (OSError, StopIteration):
        return None
    if count < 20:
        return None
    return tuple(math.degrees(math.sqrt(s / count)) for s in squares)


def launch_verdict(scenario, ground_launch, boost_reason, standing_start=None):
    """'ground' (launched from the ground as intended), 'airborne' (handover: no boost, the
    node's from-rest laws), or the reason the launch phase is not valid for the scenario."""
    if scenario.airborne:
        if ground_launch != 0:
            return "unexpected_boost" if ground_launch else "unknown"
        if standing_start == 0:
            return "no_standing_start"    # the node ran the former airborne law (old binary / switch off)
        return "airborne"
    if ground_launch is None:
        return "unknown"
    if ground_launch == 0:
        return "no_verdict"              # the bridge did not report ON_GROUND: no boost, no hold
    if boost_reason == "latch release":
        return "ground"
    return "boost_" + (boost_reason or "unended").replace(" ", "_")


def configured_takeoff(config):
    """(x, y) the profile places the airborne handover's takeoff point at, or None."""
    try:
        import yaml
        with open(config) as f:
            data = yaml.safe_load(f) or {}
        point = (float(data["launch_x"]), float(data["launch_y"]))
    except (OSError, KeyError, TypeError, ValueError, ImportError):
        return None
    return point if all(math.isfinite(v) for v in point) else None


def analyze_flight(flight_dir, scenario, config=None):
    """One flight's facts from its artifacts. Never raises: whatever is missing is None/False."""
    flight_dir = Path(flight_dir)
    mission = flight_dir / "mission"
    report = read_json(mission / "report.json") or {}
    phases = report.get("phases") or {}
    intercept, rth = phases.get("intercept") or {}, phases.get("rth") or {}
    batch = read_json(flight_dir / "batch.json") or {}
    console = read_text(flight_dir / "console.log") or ""
    interceptor_log = read_text(mission / "interceptor.log")
    balloon_log = read_text(mission / "balloon.log")
    error = report.get("error") or None
    # What is left of an engagement that ended in an exception before the intercept phase was
    # written (the post-strike tumble: "safety envelope exceeded"), or in a batch that was
    # interrupted before report.json: the mission's own minimum distance while MISSION ran, else
    # the outcome line of its console.
    min_distance = number(report.get("min_distance"))
    outcome = intercept.get("outcome")
    closest = number(intercept.get("closest_distance_m")) if intercept else min_distance
    engaged = bool(intercept) or min_distance is not None
    if not intercept:
        # Without a report (or without its mission-stage minimum) the console's outcome line is
        # the record; with the minimum, the mission's own number stands.
        found = (None if min_distance is not None else
                 next(((name, m) for pattern, name in CONSOLE_OUTCOMES
                       for m in [pattern.search(console)] if m), None))
        if found:
            outcome, closest = found[0], number(float(found[1].group("distance")))
            engaged = True
        elif engaged:
            outcome = "envelope_exceeded" if (error or "").startswith("safety envelope exceeded") else "aborted"
    boost = BOOST_END.search(interceptor_log) if interceptor_log is not None else None
    back = BALLOON_BACK.search(balloon_log) if balloon_log is not None else None
    ground_launch = interceptor_log.count("Ground launch detected") if interceptor_log is not None else None
    standing_start = interceptor_log.count(STANDING_START) if interceptor_log is not None else None
    handover = (report.get("phases", {}).get("hover_handover") or {}) if report else {}
    flight = dict(
        run=flight_dir.name, scenario=scenario.key,
        intercept_attempted=engaged, outcome=outcome,
        hit=(outcome == "hit") if engaged else None,
        closest_m=closest,
        duration_s=number(intercept.get("duration_s")),
        rth=rth.get("outcome"), rth_error=rth.get("error"), error=error,
        failure=batch.get("failure"), rth_inhibited="RTH inhibited" in console,
        mission_passed=report.get("passed"), timed_out=bool(batch.get("timed_out")),
        missing_report=not report,
        ground_launch=ground_launch,
        standing_start=standing_start,
        # the orbit phase and the bearing error at the MISSION acknowledgement (the script also
        # keeps the ones at the end of its hover hold, before the trigger's 0.65 s)
        handover_phase_deg=number(handover.get("phase_at_mission_deg", handover.get("phase_at_handover_deg"))),
        handover_phase_asked_deg=number(handover.get("phase_requested_deg")),
        handover_bearing_deg=number(handover.get("bearing_at_mission_deg", handover.get("bearing_at_trigger_deg"))),
        boost_end_s=float(boost.group(1)) if boost else None,
        boost_end_reason=boost.group(2).strip() if boost else None,
        balloon_struck=("struck by the interceptor" in balloon_log) if balloon_log is not None else None,
        # contact mode "Burst": the balloon script reported that the simulator burst and parked the balloon
        balloon_burst=("balloon burst" in balloon_log) if balloon_log is not None else None,
        balloon_max_offset_m=float(back.group(2)) if back else None,
        balloon_recovered_s=float(back.group(1)) if back else None,
        balloon_exited=("balloon script has exited" in console
                        or "balloon exited early" in (error or "")),
        leftovers=batch.get("leftovers") or [])
    # What the craft was launched from - the mission's record, taken between the first command and
    # the release. For a hand-held launcher the balloon is off the camera axis and the craft
    # rolled, by design; the conditions asked for are the launcher's own record.
    conditions = (intercept.get("launch_conditions") or {}) if intercept else {}
    if not isinstance(conditions, dict):
        conditions = {}
    rpy = finite_tuple(conditions.get("truth_rpy_deg"), 3)
    flight.update(
        handheld_requested="--handheld-launcher" in scenario.args,
        handheld=(phases.get("launcher") or {}).get("handheld") or None,
        launch_camera_error_deg=number(conditions.get("camera_error_deg")),
        launch_roll_deg=rpy[0] if rpy else None,
        launch_held_rate_dps=finite_tuple(conditions.get("held_rate_rms_dps"), 3),
        launch_sway_commanded_dps=finite_tuple(conditions.get("sway_rate_rms_dps"), 3),
        # the pilot's wait for a settled hand: {waited_s, tolerance_deg, within_tolerance} or None;
        # with --handheld-phase also its phase record {phase_at_trigger_deg, offset_at_trigger_deg, ...}
        launch_hand_trigger=(conditions.get("hand_trigger")
                             if isinstance(conditions.get("hand_trigger"), dict) else None),
        launch_hand_phase_deg=number(((conditions.get("hand_trigger") or {}).get("phase") or {}).get(
            "phase_at_trigger_deg")) if isinstance(conditions.get("hand_trigger"), dict) else None,
        launch_tracker_up_deg=number(conditions.get("tracker_up_deg")),
        launch_tracker_left_deg=number(conditions.get("tracker_left_deg")))
    # The launch phase is only judged on flights that engaged: a flight that stopped before
    # MISSION says nothing about the boost (for the airborne handover the absence of a ground
    # launch must not pass a craft that never took off).
    flight["launch"] = (launch_verdict(scenario, flight["ground_launch"], flight["boost_end_reason"],
                                       flight["standing_start"])
                        if engaged else "not_flown")
    origin = report.get("origin_ned_m")
    flight["origin"] = [round(v, 2) for v in origin] if isinstance(origin, list) and len(origin) == 3 else None
    takeoff = configured_takeoff(config) if scenario.airborne and config else None
    flight["takeoff_offset_m"] = (math.hypot(origin[0] - takeoff[0], origin[1] - takeoff[1])
                                  if takeoff and flight["origin"] is not None else None)
    truth = read_truth(flight_dir / "truth.csv")
    flight["truth_samples"] = len(truth)
    window = mission_window(flight_dir / "events.csv", console, truth, batch.get("started"))
    flight["pass"] = pre_strike_pass(truth, *window) if window else None
    flight["launch_sway_dps"] = (held_sway_dps(flight_dir / "truth.csv", window[0])
                                 if window and (flight["handheld_requested"] or flight["handheld"])
                                 else None)
    flight["physics_diverged"] = (physics_diverged(truth, flight_start(truth, flight["origin"], batch.get("started")))
                                  if truth else None)
    # A strike the mission's own verdict missed. At 20-25 m/s of closing the mission loop samples
    # the range every 1.5-1.8 m, so its closest approach can read over the hit distance while the
    # craft passed inside it and burst the balloon (2026-12-25: three flights "missed pass ...
    # from 1.02-1.28 m" with 0.19-0.63 m on the truth). The truth decides; the mission's verdict
    # stays on record as the outcome.
    if engaged and not flight["hit"]:
        truth_hit = bool(flight["pass"] and flight["pass"]["strike"]
                         and flight["pass"]["closest_m"] is not None
                         and flight["pass"]["closest_m"] <= HIT_DISTANCE)
        if truth_hit or flight["balloon_burst"]:
            flight["hit"] = True
            flight["hit_evidence"] = "truth closest approach" if truth_hit else "balloon burst"
            if truth_hit and (flight["closest_m"] is None
                              or flight["pass"]["closest_m"] < flight["closest_m"]):
                flight["closest_m"] = flight["pass"]["closest_m"]
    return flight


PROBLEM_LABELS = (("mission could not be started", "任务脚本没能启动"), ("mission script timed out", "任务脚本超时"),
                  ("no intercept phase", "没有进入拦截"), ("simulator physics diverged", "仿真物理发散"),
                  ("balloon script exited", "气球脚本退出"), ("return not flown", "没有执行返航"),
                  ("took off ", "起飞点偏离配置"), ("hand-held launch", "手持发射条件不符"))


def problem_label(problem):
    """A flight problem (see flight_problem) for the summary: its Chinese label and, when there is
    more to it, the rest in the mission's words."""
    for prefix, label in PROBLEM_LABELS:
        if problem.startswith(prefix):
            rest = problem[len(prefix):].strip().strip(":()").strip()
            if len(rest) > 80:
                rest = rest[:78].rstrip() + "…"
            text = f"{label}({rest})" if rest else label
            # the message's own brackets may have been cut: close them
            return text + ")" * (text.count("(") - text.count(")"))
    return f"任务报错({problem[:80]})"


def median(values):
    values = [v for v in values if v is not None]
    return statistics.median(values) if values else None


RTH_OUTCOMES = ("returned", "failed", "degraded", "degraded-landed")   # after arming; "not-launched-home" is none
RTH_SKIPPED = "skipped"   # the mission's --no-return: the return was deliberately not flown (control tuning)


def scenario_stats(flights):
    """The numbers of one scenario's flights; None where nothing was flown."""
    attempted = [f for f in flights if f["intercept_attempted"]]
    passes = [f["pass"] for f in attempted if f["pass"]]
    hits = [f for f in attempted if f["hit"]]
    returns = [f for f in flights if f.get("rth") in RTH_OUTCOMES]
    return dict(
        flights=len(flights), attempted=len(attempted), hits=len(hits),
        hit_rate=(len(hits) / len(attempted)) if attempted else None,
        miss_median_m=median([p["miss_m"] for p in passes]),
        miss_max_m=max((p["miss_m"] for p in passes), default=None),
        miss_up_range_m=(min((p["up_m"] for p in passes), default=None),
                         max((p["up_m"] for p in passes), default=None)) if passes else None,
        closest_range_m=(min((f["closest_m"] for f in attempted if f["closest_m"] is not None), default=None),
                         max((f["closest_m"] for f in attempted if f["closest_m"] is not None), default=None))
        if attempted else None,
        duration_range_s=(min((f["duration_s"] for f in attempted if f["duration_s"] is not None), default=None),
                          max((f["duration_s"] for f in attempted if f["duration_s"] is not None), default=None))
        if attempted else None,
        launch={name: sum(1 for f in flights if f["launch"] == name)
                for name in sorted({f["launch"] for f in flights})},
        launch_engaged={name: sum(1 for f in attempted if f["launch"] == name)
                        for name in sorted({f["launch"] for f in attempted})},
        rth={name: sum(1 for f in flights if f.get("rth") == name)
             for name in sorted({f["rth"] for f in flights if f.get("rth")})},
        rth_attempted=len(returns),
        rth_returned=sum(1 for f in returns if f["rth"] == "returned"),
        rth_skipped=sum(1 for f in flights if f.get("rth") == RTH_SKIPPED),
        passes=len(passes),
        problems=[f["run"] for f in flights if flight_problem(f)])


def flight_problem(flight):
    """Why a flight cannot count as a clean run, or None."""
    if flight.get("failure"):
        return f"mission could not be started ({flight['failure']})"
    if flight.get("timed_out"):
        return "mission script timed out"       # the mission was killed: it wrote no report
    if flight.get("missing_report") or not flight["intercept_attempted"]:
        return flight["error"] or "no intercept phase"
    if flight.get("physics_diverged"):
        return "simulator physics diverged"
    if flight.get("balloon_exited"):
        return "balloon script exited"
    if flight["error"]:
        return flight["error"]
    if flight.get("rth") is None:
        return "return not flown (" + ("collision emergency stop" if flight.get("rth_inhibited") else "no return outcome") + ")"
    offset = flight.get("takeoff_offset_m")
    if offset is not None and offset > TAKEOFF_TOLERANCE_M:
        return f"took off {offset:.1f} m from the configured point ({flight['origin'][0]:.1f}, {flight['origin'][1]:.1f})"
    if flight.get("handheld_requested") or flight.get("handheld"):
        return handheld_problem(flight)
    return None


# The pilot fires when the balloon has settled where the hand holds it (the mission's
# hand_trigger record): the tracker's angles were then within its tolerance of the ask, plus
# what the hand moved them by before the launch record was taken a moment later.
HANDHELD_SETTLED_SLACK_DEG = 1.5
# Without that record (a pilot's own trigger, an older mission) the balloon is anywhere the
# hand's wander takes it at the launch instant, and what is allowed is sized on the hand that
# flew. The launcher records its sway bands (phases.launcher.handheld.sway_bands); these are the
# bands of 2026-12-16. Replay of that hand (airsim_hand_replay.py in this directory: both real
# launches' conditions, the acceptance geometry, 96 seeds round the orbit), 99th percentile of
# how far a launch held exactly as asked sits from the ask at one instant, and a little more,
# at 1.2 / 2 / 3 / 4.2 / 6 deg/s of tremor:
#   roll                                   1.3 / 2.1 / 3.1 / 4.4 / 6.2 deg
#   image position, up or down             1.3 / 2.1 / 3.1 / 4.4 / 6.3 deg
#   image position, left or right          2.1 / 3.5 / 5.2 / 7.3 / 10.3 deg
#     (the yaw and the roll sway both move it there; only the pitch sway moves it up or down)
#   camera-axis error, lowest 1 in 100:    first hold 8.4 / 7.5 / 6.4 / 5.1 / 3.1 deg
#                                          second hold 6.1 / 5.3 / 4.4 / 3.3 / 2.1 deg
# A record without sway_bands is the hand before that day (60 % of its power in 0.15-0.4 Hz:
# twice the wander, and a slow offset under the whole hold), sized the same way when it flew:
# roll 1.0 + 1.7, image 0.5 + 2.75, floor 0.5 * offset - 0.9, all per deg/s of tremor.
# Past `image_max` the allowance is as large as the hold asked for (7.3 deg up in the second
# real launch) and the angles could no longer tell a centred hold from it: they abstain.
HANDHELD_SWAY_BANDS_2026_12_16 = ((.08, .2, .15), (.7, 1.6, .6), (2.5, 6., .25))
HANDHELD_WANDER = {
    "2026-12-16": dict(roll_slack=.5, roll_per_dps=1.3, image_slack=.5, image_per_dps=2.0,
                       floor_per_dps=1.2, image_max=7.0),
    "before": dict(roll_slack=1.0, roll_per_dps=1.7, image_slack=.5, image_per_dps=2.75,
                   floor_per_dps=.9, image_max=10.0),
}


def hand_wander(handheld):
    """What a launch held exactly as asked is allowed to sit from the ask, for the hand that flew
    (see HANDHELD_WANDER)."""
    bands = handheld.get("sway_bands")
    try:
        flown = tuple(tuple(float(v) for v in band) for band in bands) if bands is not None else None
    except (TypeError, ValueError):
        flown = None
    return HANDHELD_WANDER["2026-12-16" if flown == HANDHELD_SWAY_BANDS_2026_12_16 else "before"]

# The craft's own motion carries the platform following the orbiting balloon (about 1.5 deg/s
# here), so it can only witness the hand's sway when that clearly exceeds it.
HANDHELD_TRACKING_FLOOR_DPS = 4.0


def handheld_problem(flight):
    """Why a flight of the hand-held-launcher scenario was not launched from the hand it was
    asked to be, or None. The balloon's angle off the camera axis, the roll and where the
    tracker saw the balloon are the mission's record of the launch; the craft's own motion is
    the batch's truth record, and the hand's (without the platform following the balloon) the
    launcher's - both must show the sway."""
    asked = flight.get("handheld")
    if not asked:
        return "hand-held launch not recorded (the mission did not run with a hand-held launcher)"
    shown, rolled = flight.get("launch_camera_error_deg"), flight.get("launch_roll_deg")
    truth_sway = flight.get("launch_sway_dps")
    commanded = flight.get("launch_sway_commanded_dps") or flight.get("launch_held_rate_dps")
    offset = math.hypot(number(asked.get("target_up_deg")) or 0.0,
                        number(asked.get("target_left_deg")) or 0.0)
    wanted_roll, wanted_sway = number(asked.get("roll_deg")), number(asked.get("tremor_dps"))
    faults = []
    wander = hand_wander(asked)
    up, left = flight.get("launch_tracker_up_deg"), flight.get("launch_tracker_left_deg")
    asked_up, asked_left = number(asked.get("target_up_deg")) or 0.0, number(asked.get("target_left_deg")) or 0.0
    trigger = flight.get("launch_hand_trigger")
    gate = number(trigger.get("tolerance_deg")) if isinstance(trigger, dict) else None
    unsettled = None
    if gate is not None:
        # The pilot fired with the balloon within `gate` of where it is held (or gave up waiting):
        # both image angles and the angle off the axis are then bounded by that, tightly. With
        # --handheld-phase the trigger waits for that too, whatever the hand's own wait ended as:
        # its record of the balloon's offset at the trigger is the verdict then.
        phase = trigger.get("phase") if isinstance(trigger.get("phase"), dict) else {}
        at_trigger = number(phase.get("offset_at_trigger_deg"))
        settled = bool(trigger.get("within_tolerance")) or (at_trigger is not None and at_trigger <= gate)
        if not settled:
            unsettled = (f"the balloon did not settle within {gate:.1f} deg of the hold before the trigger "
                         f"(waited {number(trigger.get('waited_s')) or 0.0:.0f} s)")
        image_tolerance = gate + HANDHELD_SETTLED_SLACK_DEG
        floor = max(1.0, math.hypot(max(asked_up - gate, 0.0), max(asked_left - gate, 0.0)) - 1.0)
    else:
        # The recorded angle is one sample of a hand that wanders a degree or two from where it
        # is asked, so the floor on it moves with the hand; it only has to tell "held off the
        # axis" from "auto-aimed onto it" (the image angles below do the finer work).
        floor = max(1.0, .5 * offset - wander["floor_per_dps"] * (wanted_sway or 0.0))
        image_tolerance = wander["image_slack"] + wander["image_per_dps"] * (wanted_sway or 0.0)
        if image_tolerance > wander["image_max"]:
            image_tolerance = None                    # too rough a hand for the angles to witness
    if shown is None or shown < floor:
        faults.append(f"balloon {fmt(shown, '.1f')} deg off the camera axis, "
                      f"{offset:.1f} deg asked (at least {floor:.1f} expected)")
    roll_tolerance = wander["roll_slack"] + wander["roll_per_dps"] * (wanted_sway or 0.0)
    if rolled is None or wanted_roll is None or abs(rolled - wanted_roll) > roll_tolerance:
        faults.append(f"roll {fmt(rolled, '.1f')} deg, {fmt(wanted_roll, '.1f')} deg asked")
    if up is not None and left is not None and image_tolerance is not None:
        if abs(up - asked_up) > image_tolerance or abs(left - asked_left) > image_tolerance:
            # first: where the balloon actually was is what the summary's short line must carry
            faults.insert(0, f"tracker saw the balloon {up:+.1f} up / {left:+.1f} left, "
                             f"{asked.get('target_up_deg', 0):g} / {asked.get('target_left_deg', 0):g} asked")
    if wanted_sway:
        if truth_sway is None and commanded is None:
            faults.append("sway not measured")
        else:
            # The truth can only witness the hand when its sway stands clear of the platform's
            # own aim at the orbiting balloon.
            if truth_sway is not None and wanted_sway >= HANDHELD_TRACKING_FLOOR_DPS \
                    and max(truth_sway) < .5 * wanted_sway:
                faults.append(f"the craft moved {max(truth_sway):.1f} deg/s rms, "
                              f"{wanted_sway:g} deg/s of sway asked")
            if commanded is not None and max(commanded) < .5 * wanted_sway:
                faults.append(f"the hand swayed {max(commanded):.1f} deg/s rms, "
                              f"{wanted_sway:g} asked")
    if unsettled is not None:
        faults.append(unsettled)          # last: where the balloon was comes first in the summary
    return "hand-held launch: " + "; ".join(faults) if faults else None


def handheld_note(flight):
    """The hand a flight was launched from, in the summary's words."""
    up, left = flight.get("launch_tracker_up_deg"), flight.get("launch_tracker_left_deg")
    roll, truth = flight.get("launch_roll_deg"), flight.get("launch_sway_dps")
    hand = flight.get("launch_sway_commanded_dps")
    text = f"手持发射:发射时气球偏离光轴 {fmt(flight.get('launch_camera_error_deg'), '.1f', '°')}"
    if up is not None and left is not None:
        text += f"(跟踪器画面:中心上方 {up:+.1f}°、{'左' if left >= 0 else '右'} {abs(left):.1f}°)"
    if roll is not None:
        text += f",滚转 {roll:+.1f}°"
    if hand:
        text += f",手抖 {max(hand):.1f}°/s rms"
    if truth:
        text += f"(机体三轴 {min(truth):.1f}–{max(truth):.1f}°/s)"
    return text


TAKEOFF_TOLERANCE_M = 0.5                # airborne handover: the mission may place the craft here


def judge(scenario, stats, criteria):
    """[(criterion, ok, detail)] for a scenario; ok is None when it cannot be judged."""
    verdicts = []
    if not stats["flights"]:
        return [("flights", None, "没有飞")]
    good = "airborne" if scenario.airborne else "ground"
    engaged = stats["attempted"]
    if engaged:
        counts = stats["launch_engaged"]
        ok = counts.get(good, 0) == engaged
        detail = ", ".join(f"{LAUNCH_LABELS.get(k, k)} {v} 架" for k, v in sorted(counts.items()))
        verdicts.append(("launch", ok, detail))
    else:
        verdicts.append(("launch", None, "没有进入拦截的架次,无法判断发射段"))
    if engaged:
        verdicts.append(("hit_rate", stats["hit_rate"] >= criteria.min_hit_rate,
                         f"{stats['hits']}/{engaged} = {stats['hit_rate']:.0%}"
                         f"(要求 ≥ {criteria.min_hit_rate:.0%})"))
    else:
        verdicts.append(("hit_rate", None, "没有进入拦截"))
    if stats["passes"]:
        verdicts.append(("miss",
                         stats["miss_median_m"] <= criteria.max_median_miss_m and stats["miss_max_m"] <= criteria.max_miss_m,
                         f"撞前脱靶中位 {stats['miss_median_m']:.2f} m、最大 {stats['miss_max_m']:.2f} m"
                         f"(要求 ≤ {criteria.max_median_miss_m:.2f} / ≤ {criteria.max_miss_m:.2f} m)"))
    else:
        verdicts.append(("miss", None, "没有可用的真值"))
    skipped = stats.get("rth_skipped", 0)
    if stats["rth_attempted"]:
        detail = f"{stats['rth_returned']}/{stats['rth_attempted']} 返回"
        if skipped:
            detail += f",{skipped} 架未飞返航(--no-return)"
        verdicts.append(("rth", stats["rth_returned"] == stats["rth_attempted"], detail))
    elif skipped:
        # --no-return: the return was deliberately not flown, so nothing here says whether it
        # works - not judged (the batch then ends incomplete, exit code 2), never passed by silence
        verdicts.append(("rth", None, f"返航未飞({skipped} 架 --no-return):未判定"))
    if stats["problems"]:
        verdicts.append(("integrity", False, "有不能算作正常完成的架次: " + ", ".join(stats["problems"])))
    return verdicts


LAUNCH_LABELS = {"ground": "地面发射(有效)", "airborne": "静止起步交接", "no_verdict": "没有地面发射判定(无助推)",
                 "no_standing_start": "交接没有按静止起步导引", "unexpected_boost": "出现了助推",
                 "unknown": "无法判断", "not_flown": "没有进入拦截",
                 "boost_timeout": "助推超时结束", "boost_fallback_speed_exit": "以速度后备结束",
                 "boost_unended": "助推没有结束记录"}

RESULT_LABELS = {"hit": "命中", "lost": "丢失目标", "opening_range": "脱靶(距离重新拉开)",
                 "envelope_exceeded": "姿态超出安全包络", "aborted": "拦截中途中止"}


def flight_label(flight):
    if flight.get("outcome") in RESULT_LABELS:
        label = RESULT_LABELS[flight["outcome"]]
        # a strike the mission's verdict missed, set right from the truth (analyze_flight)
        if flight["outcome"] != "hit" and flight.get("hit"):
            return f"命中(任务脚本记为{label})"
        return label
    return flight.get("outcome") or ("没有拦截" if not flight["intercept_attempted"] else "未知")


def fmt(value, spec=".2f", unit=""):
    return "—" if value is None else format(value, spec) + unit


def render_summary(meta, flights, stats, verdicts, criteria):
    """The Markdown summary: conclusion first, then one line per scenario, then per flight."""
    scenario_list = [SCENARIOS[key] for key in meta["scenarios"]]
    failed = [s for s in scenario_list if any(ok is False for _, ok, _ in verdicts[s.key])]
    unjudged = [s for s in scenario_list if any(ok is None for _, ok, _ in verdicts[s.key]) and s not in failed]
    passed = [s for s in scenario_list if s not in failed and s not in unjudged]
    when = time.strftime('%Y-%m-%d %H:%M', time.localtime(meta['started'])) if meta.get("started") else "时间未记录"
    minutes = int(meta['duration_s'] // 60) if meta.get("duration_s") else 0
    lines = [f"# 拦截场景自动测试({when})", "",
             f"模拟器 {meta.get('host') or '—'}:{meta.get('rpc_port') or '—'};"
             f"每个场景 {meta.get('repeats') if meta.get('repeats') else '—'} 架次,各场景逐轮交错;"
             f"共 {len(flights)} 架次" + (f",用时 {minutes} 分 {int(meta['duration_s'] % 60)} 秒" if minutes else "") + "。"
             + (f"配置文件 `{meta['config']}`。" if meta.get("config") else ""), "",
             "## 结论", ""]
    planned = (meta.get("repeats") or 0) * len(scenario_list)
    if meta.get("interrupted"):
        lines.append("**批处理被中断**,下面的结论只覆盖已飞的部分。")
    unflown = [f["run"] for f in flights if f.get("failure")]
    if unflown:
        lines.append(f"**有 {len(unflown)} 架没能起飞**({', '.join(unflown)}),结论只覆盖已飞的部分。")
    elif planned and len(flights) != planned:
        lines.append(f"**本批没有飞完**:计划 {planned} 架,记录到 {len(flights)} 架;结论只覆盖已飞的部分。")
    if failed:
        lines.append(f"{len(failed)} 个场景未通过:" + ";".join(
            f"**{s.name}**(" + ",".join(f"{CRITERION_LABELS[c]}: {d}" for c, ok, d in verdicts[s.key] if ok is False) + ")"
            for s in failed) + "。")
    if passed:
        lines.append("通过:" + "、".join(
            f"{s.name}({verdict_line(verdicts[s.key])})" for s in passed) + "。")
    if unjudged:
        lines.append("无法判定(缺少数据):" + ";".join(
            s.name + "(" + ",".join(f"{CRITERION_LABELS[c]}: {d}" for c, ok, d in verdicts[s.key] if ok is None) + ")"
            for s in unjudged) + "。")
    lines += ["", "## 各场景结果", "",
              "| 场景 | 架次 | 命中 | 撞前脱靶 中位 / 最大 | 最近距离 | 到靶时刻 | 返航 | 发射段 | 结论 |",
              "|---|---|---|---|---|---|---|---|---|"]
    for s in scenario_list:
        st = stats[s.key]
        outcome = "未通过" if s in failed else ("通过" if st["flights"] else "—")
        if s not in failed and st["flights"] and s in unjudged:
            outcome = "无法判定"
        launch = "、".join(f"{LAUNCH_LABELS.get(k, k)} {v}" for k, v in sorted(st["launch"].items())) or "—"
        lines.append(
            f"| {s.name} `{s.key}` | {st['flights']} | {fmt_count(st['hits'], st['attempted'])} | "
            f"{fmt(st['miss_median_m'])} / {fmt(st['miss_max_m'])} m | "
            f"{fmt_range(st['closest_range_m'])} m | {('t+' + fmt_range(st['duration_range_s'], '.1f') + ' s') if st['duration_range_s'] else '—'} | "
            f"{fmt_count(st['rth_returned'], st['rth_attempted'])} | {launch} | {outcome} |")
    lines += ["", "撞前脱靶由真值外推到最近点(把碰撞本身去掉),是导引把载具带到那里的距离;"
              "返航为“返回数 / 尝试数”。", "", "## 判据", "",
              f"- 命中率 ≥ {criteria.min_hit_rate:.0%}(按进入拦截的架次计)。",
              f"- 撞前脱靶中位数 ≤ {criteria.max_median_miss_m:.2f} m 且最大 ≤ {criteria.max_miss_m:.2f} m。",
              "- 发射段:发射架场景每架都判定为地面发射并以脱扣结束助推;悬停交接不应出现助推,"
              "且每架都按静止起步导引(节点日志 `Standing start`)。",
              "- 悬停交接固定在气球轨道相位 0° 交接(离起飞点最远的轨道点,气球以全速横穿视线);"
              "备注里的相位取自 MISSION 确认时刻,触发本身约 0.65 s,所以比要求的相位晚几度。",
              "- 返航全部返回;没有不能算作正常完成的架次(超时、气球脚本退出、仿真物理发散等)。",
              "- 手持发射器场景每架都按要求的条件发射,并且发射前手和机体都确有要求的抖动(取自任务脚本的发射记录和本批次的真值记录),"
              "否则该架不算正常完成。有操作手等待记录的架次(本版本的任务脚本):先等气球稳在手持位置附近(默认手抖 2°/s 时 2.5° 内、"
              "稳 0.5 s)才触发,发射时跟踪器看到的画面位置与要求值相差不超过 4°、偏离光轴的角度不低于由手持位置和该容差算出的下限"
              "(默认时第一档 5.6°、第二档 3.8°)、滚转相差不超过 3.1°。没有等待记录的架次(飞行员自己触发,或旧版任务脚本)按手的"
              "游走范围判:画面位置与要求值相差不超过 0.5° 加每 deg/s 手抖 2°、滚转不超过 0.5° 加每 deg/s 1.3°,"
              "放宽到 7° 以上时画面位置不再作证(2026-12-16 之前的手是 2.75°、1.7°、10°)。", "",
              "## 逐架次", "",
              "| 架次 | 结果 | 最近距离 | 撞前脱靶 | 上/下 | 横向 | 到靶 | 发射段 | 返航 | 备注 |",
              "|---|---|---|---|---|---|---|---|---|---|"]
    for f in flights:
        p = f["pass"]
        notes = []
        if f.get("launch_hand_phase_deg") is not None:
            notes.append(f"手持发射相位 {f['launch_hand_phase_deg']:.0f}°")
        if f.get("handover_phase_deg") is not None:
            asked = f.get("handover_phase_asked_deg")
            notes.append(f"MISSION 时刻气球轨道相位 {f['handover_phase_deg']:.0f}°"
                         + (f"(要求 {asked:.0f}°)" if asked is not None else ""))
        if f.get("handover_bearing_deg") is not None:
            notes.append(f"气球偏离机头 {f['handover_bearing_deg']:+.1f}°")
        if f.get("handheld_requested") and f.get("launch_camera_error_deg") is not None:
            notes.append(handheld_note(f))
        if f.get("takeoff_offset_m") is not None and f["takeoff_offset_m"] > TAKEOFF_TOLERANCE_M:
            notes.append(f"起飞点偏离配置 {f['takeoff_offset_m']:.1f} m")
        if f.get("balloon_burst"):
            notes.append("气球被撞破(仿真器停在撞点，下次复位恢复)")
        elif f.get("balloon_struck"):
            note = "气球被撞(日志里没有飞回参考的记录)"
            if f["balloon_max_offset_m"]:
                note = f"气球被撞离轨道 {f['balloon_max_offset_m']:.1f} m"
                if f.get("balloon_recovered_s") is not None:
                    note += f",{f['balloon_recovered_s']:.1f} s 飞回参考"
            notes.append(note)
        # The truth shows the simulator's answer to the strike (the balloon's velocity changes, or the
        # interceptor's speed falls), in every mode; the burst line is the further source.
        if (f["pass"] and f["pass"]["strike"]) or f.get("balloon_burst"):
            notes.append("有碰撞")
        problem = flight_problem(f)
        if problem:
            notes.append("异常: " + problem_label(problem))
        lines.append(
            f"| {f['run']} | {flight_label(f)} | {fmt(f['closest_m'])} m | {fmt(p['miss_m'] if p else None)} m | "
            f"{fmt(p['up_m'] if p else None)} m | {fmt(p['cross_m'] if p else None)} m | "
            f"{('t+' + format(f['duration_s'], '.1f') + ' s') if f['duration_s'] is not None else '—'} | "
            f"{LAUNCH_LABELS.get(f['launch'], f['launch'])}"
            f"{(' ' + format(f['boost_end_s'], '.2f') + ' s') if f['boost_end_s'] is not None else ''} | "
            f"{RTH_LABELS.get(f['rth'], f['rth'] or '—')} | {';'.join(notes)} |")
    problems = [f for f in flights if flight_problem(f)]
    lines += ["", "## 异常与提示", ""]
    if problems:
        lines += [f"- `{f['run']}`:{problem_label(flight_problem(f))}"
                  + (f";返航错误 `{str(f['rth_error'])[:80]}`" if f["rth_error"] else "") for f in problems]
    else:
        lines.append("没有不能算作正常完成的架次。")
    if not meta["events"]:
        lines.append("- 本进程没有连上 ROS,交战窗口取自任务脚本控制台的时间戳(1 s 分辨率);撞前脱靶的精度略低。")
    lines += ["", f"逐架次产物:`{meta['out']}/<架次>/`(`mission/` 是任务脚本自己的产物,`truth.csv` 是仿真真值)。", ""]
    return "\n".join(lines)


CRITERION_LABELS = {"flights": "架次", "launch": "发射段", "hit_rate": "命中率", "miss": "撞前脱靶",
                    "rth": "返航", "integrity": "完成情况"}
RTH_LABELS = {"returned": "返回", "failed": "失败", "not-launched-home": "未起飞",
              "skipped": "跳过(--no-return)",
              "degraded": "降级降落(未返航)", "degraded-landed": "降级降落(未返航)"}


def verdict_line(verdicts):
    return ",".join(d for _, ok, d in verdicts if ok is not None)


def fmt_count(part, whole):
    return f"{part}/{whole}" if whole else "—"


def fmt_range(values, spec=".2f", unit=""):
    """`lo`, `lo–hi` or — when there is nothing to show."""
    if not values or values[0] is None:
        return "—"
    lo, hi = values
    return (format(lo, spec) if lo == hi else f"{format(lo, spec)}–{format(hi, spec)}") + unit


def summarize(meta, flights, criteria):
    """(results dict, Markdown text) for the flights of a batch."""
    stats = {key: scenario_stats([f for f in flights if f["scenario"] == key]) for key in meta["scenarios"]}
    verdicts = {key: judge(SCENARIOS[key], stats[key], criteria) for key in meta["scenarios"]}
    text = render_summary(meta, flights, stats, verdicts, criteria)
    results = dict(meta=meta, criteria=criteria.__dict__, complete=batch_complete(meta, flights),
                   flights=flights, scenarios={
        key: dict(stats=stats[key], verdicts=[dict(criterion=c, ok=ok, detail=d) for c, ok, d in verdicts[key]],
                  passed=all(ok is True for _, ok, _ in verdicts[key])) for key in meta["scenarios"]})
    return results, text


# --------------------------------------------------------------------------- recording

class TruthRecorder:
    """Simulator ground truth of both vehicles at a fixed rate (read-only RPC observer)."""

    def __init__(self, path, host, rpc_port, hz):
        self.path, self.host, self.rpc_port, self.period = Path(path), host, rpc_port, 1.0 / hz
        self.stop_event = threading.Event()
        self.ready = threading.Event()
        self.thread = None
        self.samples = 0
        self.error = None

    def start(self, timeout=10.0):
        """Start recording; raises when the first sample does not arrive within `timeout`."""
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self.thread = threading.Thread(target=self._loop, daemon=True)
        self.thread.start()
        self.ready.wait(timeout)
        if self.samples == 0:
            self.stop_event.set()
            raise RuntimeError(f"truth recorder: no ground truth from "
                               f"{self.host}:{self.rpc_port}" + (f" ({self.error})" if self.error else ""))

    def _loop(self):
        # The client is created here, in the thread that uses it: its RPC session binds an
        # asyncio loop to the creating thread, and a client made on the main thread cannot be
        # called from another one. No confirmConnection(): it retries forever.
        import cosysairsim as airsim       # imported here: the analysis needs no simulator
        client = airsim.MultirotorClient(ip=self.host, port=self.rpc_port, timeout_value=5)
        with open(self.path, "w", newline="") as f:
            writer = csv.writer(f)
            writer.writerow(TRUTH_COLUMNS)
            f.flush()
            while not self.stop_event.is_set():
                began = time.time()
                try:
                    kc = client.simGetGroundTruthKinematics(vehicle_name=VEHICLE)
                    kt = client.simGetGroundTruthKinematics(vehicle_name=TARGET)
                    pc = client.simGetObjectPose(VEHICLE).position
                    pt = client.simGetObjectPose(TARGET).position
                    writer.writerow((began, time.time(),
                                     pc.x_val, pc.y_val, pc.z_val,
                                     kc.linear_velocity.x_val, kc.linear_velocity.y_val, kc.linear_velocity.z_val,
                                     kc.orientation.w_val, kc.orientation.x_val, kc.orientation.y_val, kc.orientation.z_val,
                                     pt.x_val, pt.y_val, pt.z_val,
                                     kt.linear_velocity.x_val, kt.linear_velocity.y_val, kt.linear_velocity.z_val))
                    f.flush()
                    self.samples += 1
                    self.ready.set()
                except Exception as exc:    # noqa: BLE001 - keep recording through RPC hiccups
                    self.error = str(exc)
                    self.ready.set()
                    self.stop_event.wait(0.2)
                rest = self.period - (time.time() - began)
                if rest > 0:
                    self.stop_event.wait(rest)

    def stop(self):
        self.stop_event.set()
        if self.thread is not None:
            self.thread.join(timeout=5)


class MissionStateWatcher:
    """/fpv/mission_state transitions to events.csv, one file per flight (needs ROS in this process)."""

    def __init__(self):
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data
        from rclpy.signals import SignalHandlerOptions
        from std_msgs.msg import Bool
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        self.rclpy = rclpy
        self.node = Node("scenario_batch_recorder")
        self.lock = threading.Lock()
        self.sink = None                 # (file, writer, rows) of the flight being recorded
        self.node.create_subscription(Bool, MISSION_STATE_TOPIC, self._on_state,
                                      qos_profile_sensor_data)
        self.stop_event = threading.Event()
        self.thread = threading.Thread(target=self._spin, daemon=True)
        self.thread.start()

    def _spin(self):
        while not self.stop_event.is_set():
            try:
                self.rclpy.spin_once(self.node, timeout_sec=0.05)
            except Exception:            # noqa: BLE001 - a callback error must not end the recording
                self.stop_event.wait(0.05)

    def _on_state(self, msg):
        try:
            with self.lock:
                sink = self.sink
                if sink is None:
                    return
                file, writer, rows = sink
                state = bool(msg.data)
                if not rows or rows[-1][1] != state:
                    rows.append((time.time(), state))
                    writer.writerow((rows[-1][0], int(state)))
                    file.flush()
        except Exception:                # noqa: BLE001
            pass

    def begin(self, path):
        """Record the next flight's transitions to `path` (atomic for the callback)."""
        file = open(path, "w", newline="")
        writer = csv.writer(file)
        writer.writerow(("t_wall", "mission_state"))
        with self.lock:
            self.sink = (file, writer, [])

    def end(self):
        with self.lock:
            sink, self.sink = self.sink, None
        if sink is not None:
            sink[0].close()

    def close(self):
        self.stop_event.set()
        if self.thread.is_alive():
            self.thread.join(timeout=2)
        self.node.destroy_node()
        with contextlib.suppress(Exception):
            self.rclpy.shutdown()



def process_start_time(pid):
    """Start time of a process in seconds since the epoch (from /proc; None when it is gone)."""
    try:
        with open(f"/proc/{pid}/stat") as f:
            fields = f.read().rsplit(")", 1)[1].split()
        with open("/proc/stat") as f:
            boot = next(float(line.split()[1]) for line in f if line.startswith("btime "))
        return boot + int(fields[19]) / os.sysconf("SC_CLK_TCK")
    except (OSError, StopIteration, ValueError, IndexError):
        return None


def mission_child(argv):
    """A short name when `argv` is one of the mission script's own processes, else None."""
    if not argv:
        return None
    exe, rest = os.path.basename(argv[0]), argv[1:]
    if exe.startswith("python") and rest and os.path.basename(rest[0]) == "ros2":
        exe, rest = "ros2", rest[1:]
    if exe == "ros2":
        if len(rest) > 1 and rest[0] == "launch" and rest[1] in LAUNCH_PACKAGES:
            return f"ros2 launch {rest[1]}"
        return None
    if exe.startswith("python"):
        script = os.path.basename(rest[0]) if rest else ""
        return script if script in MISSION_SCRIPTS else None
    if exe in NODE_BINARIES:
        return exe
    return SITL_BINARY if exe == SITL_BINARY else None


def process_argv(pid):
    try:
        with open(f"/proc/{pid}/cmdline", "rb") as f:
            return [part.decode(errors="replace") for part in f.read().split(b"\0") if part]
    except OSError:
        return []


def mission_processes(since=None):
    """[(pid, name)] of the mission script's processes that are running now; with `since`, only
    those started at or after that time (the children of one flight)."""
    found = []
    for entry in os.listdir("/proc"):
        if not entry.isdigit() or int(entry) == os.getpid():
            continue
        pid = int(entry)
        name = mission_child(process_argv(pid))
        if name and (since is None or (process_start_time(pid) or 0) >= since - 1.0):
            found.append((pid, name))
    return sorted(found)


def leftover_processes(since):
    """Mission children started at or after `since` that are still running: [(pid, name)]."""
    return mission_processes(since)


def running(pid):
    """False once the process is gone, or has exited and only waits to be reaped (a zombie)."""
    try:
        with open(f"/proc/{pid}/stat") as f:
            return f.read().rsplit(")", 1)[1].split()[0] != "Z"
    except (OSError, IndexError):
        return False


def reap(proc):
    """Wait for an exited child so it releases its pid; nothing to reap is fine too."""
    try:
        proc.wait(timeout=2)
    except (subprocess.TimeoutExpired, KeyboardInterrupt):
        raise
    except Exception:                    # noqa: BLE001 - e.g. it was already waited for
        pass


def terminate(pids, grace=3.0):
    """Stop processes as gently as time allows: SIGINT, SIGTERM, SIGKILL."""
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGKILL):
        for pid in pids:
            if running(pid):
                try:
                    os.kill(pid, sig)
                except OSError:
                    pass
        deadline = time.monotonic() + grace
        while any(running(pid) for pid in pids) and time.monotonic() < deadline:
            time.sleep(0.1)


def fly(scenario, index, out_root, opts, watcher):
    """Run one mission; returns (flight_dir, facts about how it ran)."""
    flight_dir = Path(out_root) / f"{scenario.key}_r{index}"
    if flight_dir.exists():
        raise RuntimeError(f"{flight_dir} exists - start a new batch directory")
    flight_dir.mkdir(parents=True)
    argv = mission_command(scenario, index, out_root, opts)
    env = {**os.environ, "ROS_DOMAIN_ID": str(opts.ros_domain), **opts.env}
    started = time.time()
    state = dict(returncode=None, timed_out=False, recorder_error=None)
    recorder = TruthRecorder(flight_dir / "truth.csv", opts.host, opts.rpc_port, opts.truth_hz)
    proc = None
    try:
        try:
            recorder.start()
            if watcher is not None:
                watcher.begin(flight_dir / "events.csv")
            with open(flight_dir / "console.log", "w") as console:
                proc = subprocess.Popen(argv, cwd=REPO_ROOT, env=env, stdout=console,
                                        stderr=subprocess.STDOUT, start_new_session=True)
                try:
                    proc.wait(timeout=opts.timeout)
                    state["returncode"] = proc.returncode
                except subprocess.TimeoutExpired:
                    state["timed_out"] = True
                    terminate([proc.pid])
                except KeyboardInterrupt:
                    terminate([proc.pid])
                    raise
        except KeyboardInterrupt:
            raise
        except Exception as exc:        # noqa: BLE001 - the caller reports it; the flight keeps it
            state["failure"] = f"{type(exc).__name__}: {exc}"
    finally:
        # Whatever happened, nothing of this flight may outlive it (the next one needs the
        # simulator, the SITL ports and the ROS domain to itself) and its record must be
        # written. Each step is tried even when an earlier one fails, and a second Ctrl-C during
        # this cleanup only cuts short the step it lands in.
        pending = []
        steps = [lambda: (terminate([proc.pid]), reap(proc)) if proc is not None else None,
                 recorder.stop, watcher.end if watcher is not None else (lambda: None)]
        for step in steps:
            try:
                step()
            except KeyboardInterrupt:
                pending.append(KeyboardInterrupt())
            except Exception as exc:        # noqa: BLE001 - kept with the flight
                state.setdefault("cleanup_errors", []).append(f"{type(exc).__name__}: {exc}")
        leftovers = []
        try:
            leftovers = leftover_processes(started)
            terminate([pid for pid, _ in leftovers])
            (flight_dir / "batch.json").write_text(json.dumps(dict(
                scenario=scenario.key, command=argv, **state, started=started, ended=time.time(),
                truth_samples=recorder.samples, truth_error=recorder.error,
                leftovers=[dict(pid=pid, name=name) for pid, name in leftovers]), indent=2))
        except KeyboardInterrupt:
            pending.append(KeyboardInterrupt())
        if pending:
            raise pending[0]
    state["recorder_error"] = recorder.error
    return flight_dir, state


def mission_command(scenario, index, out_root, opts):
    flight_dir = Path(out_root) / f"{scenario.key}_r{index}"
    variant = scenario.variants[(index - 1) % len(scenario.variants)] if scenario.variants else ()
    return [sys.executable, str(MISSION), "--config", str(Path(opts.config).resolve()),
            "--host", str(opts.host), "--rpc-port", str(opts.rpc_port),
            "--no-interactive", "--balloon-motion", "orbit",
            *scenario.args, *variant, "--workdir", str(flight_dir / "mission"), *opts.extra]

# --------------------------------------------------------------------------- batch

def simulator_reachable(host, rpc_port, timeout=5.0):
    """True when the simulator answers an RPC within `timeout` seconds (raises otherwise)."""
    import cosysairsim as airsim
    client = airsim.MultirotorClient(ip=host, port=rpc_port, timeout_value=timeout)
    client.getMultirotorState(vehicle_name=VEHICLE)
    return True


def mission_processes_running():
    """[(pid, name)] when anything of a mission is already running (another batch, a hand-run
    mission, or orphans of an interrupted one); the batch must not add to them."""
    return mission_processes()


def parse_env(items):
    env = {}
    for item in items:
        key, _, value = item.partition("=")
        if not key or not _:
            raise argparse.ArgumentTypeError(f"--env expects KEY=VALUE, got {item!r}")
        env[key] = value
    return env


def parse_scenarios(text):
    keys = [key.strip() for key in text.split(",") if key.strip()] or list(SCENARIOS)
    unknown = [key for key in keys if key not in SCENARIOS]
    if unknown or not keys:
        raise argparse.ArgumentTypeError(f"unknown scenario(s) {unknown}; choose from {list(SCENARIOS)}")
    return list(dict.fromkeys(keys))


def make_parser():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--scenarios", type=parse_scenarios, default=list(SCENARIOS),
                        help="comma-separated subset of %s (default: all six)" % list(SCENARIOS))
    parser.add_argument("--repeats", type=int, default=3, help="flights per scenario (default 3)")
    parser.add_argument("--out", type=Path, default=None,
                        help="batch directory, must be new or empty (default %s/<date-time>)" % OUT_ROOT)
    parser.add_argument("--config", type=Path, default=DEFAULT_CONFIG,
                        help="mission profile the scenario arguments are added to; its launch_x/"
                             "launch_y is also the takeoff point the airborne handover is checked "
                             "against (default airsim_intercept_mission.yaml)")
    parser.add_argument("--ros-domain", type=int, default=78,
                        help="ROS domain of the mission's nodes and of the recorder (default 78)")
    parser.add_argument("--host", default="127.0.0.1", help="simulator RPC host (default 127.0.0.1)")
    parser.add_argument("--rpc-port", type=int, default=41451,
                        help="simulator RPC port (default 41451)")
    parser.add_argument("--truth-hz", type=float, default=40.0,
                        help="ground-truth sampling rate of the batch's own recorder (default 40)")
    parser.add_argument("--timeout", type=float, default=500.0,
                        help="seconds a single mission may take (default 500)")
    parser.add_argument("--extra", action="append", default=[], metavar="ARG",
                        help="further mission-script argument, repeated as needed")
    parser.add_argument("--env", action="append", default=[], type=parse_env, metavar="KEY=VALUE",
                        help="environment variable for the mission (repeatable)")
    parser.add_argument("--min-hit-rate", type=float, default=Criteria.min_hit_rate)
    parser.add_argument("--max-median-miss", type=float, default=Criteria.max_median_miss_m)
    parser.add_argument("--max-miss", type=float, default=Criteria.max_miss_m)
    parser.add_argument("--dry-run", action="store_true", help="print the mission commands and stop")
    parser.add_argument("--analyze", type=Path, metavar="BATCH_DIR",
                        help="do not fly: re-analyse an existing batch directory (with the profile "
                             "and criteria it was flown with; --config overrides the profile)")
    return parser


def collect_flights(out_root, scenarios, config=None):
    """The analysis of every flight directory of the batch - including those whose mission never
    started: a flight that was requested but not flown must show in the summary, not vanish."""
    flights = []
    for scenario in scenarios:
        for flight_dir in sorted(Path(out_root).glob(f"{scenario}_r*"), key=lambda d: int(d.name.rsplit("_r", 1)[1])):
            if flight_dir.is_dir():
                flights.append(analyze_flight(flight_dir, SCENARIOS[scenario], config))
    return flights



def main(argv=None):
    parser = make_parser()
    opts = parser.parse_args(argv)
    if opts.repeats < 1:
        parser.error("--repeats must be at least 1")
    env_items = {}
    for item in opts.env:
        env_items.update(item)
    opts.env = env_items
    criteria = Criteria(opts.min_hit_rate, opts.max_median_miss, opts.max_miss)
    if opts.analyze is not None:
        out_root = opts.analyze.resolve()
        state = read_json(out_root / "batch_state.json") or {}
        scenarios = state.get("scenarios") or [
            key for key in SCENARIOS if list(out_root.glob(f"{key}_r*"))]
        meta = dict(scenarios=scenarios, repeats=state.get("repeats"), started=state.get("started"),
                    duration_s=state.get("duration_s") or 0, config=state.get("config"),
                    host=state.get("host"), rpc_port=state.get("rpc_port"), out=str(out_root),
                    interrupted=state.get("interrupted"),
                    events=any(p.exists() and p.stat().st_size > 0 for p in out_root.glob("*/events.csv")))
        profile = opts.config if "--config" in (argv or sys.argv[1:]) else (
            Path(state["config"]) if state.get("config") else opts.config)
        meta["config"] = str(profile)
        results, text = summarize(meta, collect_flights(out_root, scenarios, profile), criteria)
        write_results(out_root, results, text)
        print(text)
        return exit_code(results)
    if opts.out is None:
        opts.out = OUT_ROOT / time.strftime("%Y%m%d-%H%M%S")
    out_root = opts.out.resolve()
    if out_root.exists() and any(out_root.iterdir()):
        parser.error(f"{out_root} is not empty - the batch needs a fresh directory")
    out_root.mkdir(parents=True, exist_ok=True)
    os.environ["ROS_DOMAIN_ID"] = str(opts.ros_domain)      # read by rclpy at init
    if opts.dry_run:
        for i in range(1, opts.repeats + 1):
            for key in opts.scenarios:
                print(" ".join(mission_command(SCENARIOS[key], i, out_root, opts)))
        return 0
    try:
        simulator_reachable(opts.host, opts.rpc_port)
    except Exception as exc:        # noqa: BLE001
        print(f"simulator {opts.host}:{opts.rpc_port} is not answering: {exc}", file=sys.stderr)
        return 2
    busy = mission_processes_running()
    if busy:
        print("mission processes are already running; stop them first:", file=sys.stderr)
        for pid, name in busy:
            print(f"  pid {pid}: {name}", file=sys.stderr)
        return 2
    watcher = None
    try:
        watcher = MissionStateWatcher()
    except Exception as exc:        # noqa: BLE001 - the console timestamps stand in
        print(f"warning: no ROS in this process ({type(exc).__name__}: {exc}); "
              "engagement windows will come from the mission console", file=sys.stderr)
    started = time.time()
    print(f"batch {out_root}: {opts.repeats} x {opts.scenarios}", flush=True)
    interrupted = None
    for i in range(1, opts.repeats + 1):
        for key in opts.scenarios:
            scenario = SCENARIOS[key]
            began = time.time()
            print(f"== {scenario.key} r{i} {time.strftime('%H:%M:%S')}", flush=True)
            try:
                flight_dir, run = fly(scenario, i, out_root, opts, watcher)
            except KeyboardInterrupt:
                interrupted = "interrupted"
                if watcher is not None:
                    watcher.end()
                break
            except Exception as exc:        # noqa: BLE001 - one failed launch must not end the batch
                print(f"{scenario.key}_r{i}: could not run: {exc}", flush=True)
                continue
            flight = analyze_flight(flight_dir, scenario, opts.config)
            print(f"{scenario.key}_r{i}: {flight_label(flight)}"
                  + (f", closest {flight['closest_m']:.2f} m" if flight["closest_m"] is not None else "")
                  + (f", pre-strike miss {flight['pass']['miss_m']:.2f} m" if flight["pass"] else "")
                  + f", RTH {flight['rth']}, {flight['launch']}, {int(time.time() - began)} s"
                  + (f" [{run['recorder_error']}]" if run["recorder_error"] else ""), flush=True)
        if interrupted:
            break
    if watcher is not None:
        watcher.close()
    meta = dict(scenarios=opts.scenarios, repeats=opts.repeats, started=started,
                duration_s=time.time() - started, config=str(Path(opts.config).resolve()), host=opts.host,
                rpc_port=opts.rpc_port, out=str(out_root), events=watcher is not None,
                interrupted=interrupted)
    try:
        flights = collect_flights(out_root, opts.scenarios, opts.config)
        if not flights:
            return 2
        results, text = summarize(meta, flights, criteria)
        write_results(out_root, results, text)
    finally:
        (out_root / "batch_state.json").write_text(json.dumps(meta, indent=2))
    print(text)
    return exit_code(results) if not interrupted else 2


def write_results(out_root, results, text):
    (Path(out_root) / "results.json").write_text(json.dumps(results, indent=2, ensure_ascii=False))
    (Path(out_root) / "summary.md").write_text(text)


def batch_complete(meta, flights):
    """False when the batch did not fly what was asked: interrupted, a flight whose mission could
    not be started, or fewer flight directories than repetitions x scenarios."""
    requested = (meta.get("repeats") or 0) * len(meta["scenarios"])
    return (not meta.get("interrupted") and not any(f.get("failure") for f in flights)
            and (not requested or len(flights) >= requested))


def exit_code(results):
    """0 every scenario met its criteria, 1 one did not, 2 the batch is incomplete (not every
    flight was flown) or something could not be judged."""
    if not results.get("complete", True):
        return 2
    outcomes = [v["ok"] for s in results["scenarios"].values() for v in s["verdicts"]]
    if any(ok is None for ok in outcomes):
        return 2
    return 1 if any(ok is False for ok in outcomes) else 0


if __name__ == "__main__":
    sys.exit(main())
