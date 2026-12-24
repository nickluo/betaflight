#!/usr/bin/env python3
"""One-key-return fault injection: what the firmware does with the events a real return runs into.

Flies the switch-invoked rescue (BOXGPSRESCUE on AUX5) on the harness plant with the RC link
live, and injects one event per scenario while the return leg is under way (or, for the GPS
outlier, at the moment the dial is flipped):

  fix_dip         the receiver keeps reporting but its solution goes invalid for 2 s
                  (fix flag drops, feed stays live)
  fix_outage      the receiver goes silent for 5 s and comes back
  fix_outage_long the receiver goes silent for 9 s and comes back
  gps_outlier     the position solution jumps 150 m east for the frames around the flip
  rc_blip         the RC link drops for 3 s (stage 2, failsafe procedure GPS-RESCUE) and returns
  rth_dropout     the RTH channel reads low for two frames while a BOXOFFBOARD switch is on and
                  the companion streams a full-throttle control frame

Each scenario lands and records what happened around the event: whether AUTOPILOT dropped,
how far the aircraft sank, how fast it climbed back, whether it stopped or slowed down on the way home, the
peak motor output, the altitude and distance excursions. `--expect baseline` asserts the
unwanted behaviour (the reproduction), `--expect fixed` asserts it is gone; `--expect none`
only records.

Run (uses ports 5761 / 5763 / 9002 / 9003 / 9004, so not alongside another SITL or an AirSim
mission):

    python3 src/test/sitl/sitl_rth_fault_test.py --binary obj/main/betaflight_SITL.elf \\
        --scenario all --expect fixed --workdir /tmp/rth_fault
"""

import argparse
import csv
import json
import math
import os
import shutil
import socket
import struct
import sys
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import sitl_harness as H  # noqa: E402
import sitl_joystick_e2e_test as e2e  # noqa: E402  (custom-link host stream)

H.TELEMETRY_PORT = 0   # the recorder below is the only observer

BOX_OFFBOARD = 58
MSP_DEBUG = 254
RC_RTH = 8             # AUX5: rc index = aux channel index + 4
RC_AUX6 = 9

FAULT_CFG = [
    *H.RESCUE_CFG,
    "aux 5 46 4 1700 2100 0 0",      # BOXGPSRESCUE on AUX5
    "set gps_rescue_ascend_rate = 250",
    "set gps_rescue_descend_rate = 150",
    "set gps_rescue_landing_rate = 150",
]

STOP_SPEED_MPS = 0.5   # "stopped": horizontal ground speed below this
SLOW_SPEED_MPS = 2.5   # the return leg cruises at about 5 m/s: below this the aircraft is being slowed down
AGL_HOME_M = 0.0


def log(msg):
    print(f"[rth-fault] {msg}", flush=True)


# The harness's own waits report only what they waited for; on a timeout keep
# the last value seen, so a stuck boot says what was stuck.
_harness_wait_for = H.wait_for


def wait_for(description, predicate, timeout=20.0, interval=0.2):
    try:
        return _harness_wait_for(description, predicate, timeout, interval)
    except AssertionError as e:
        try:
            last = predicate()
        except Exception as exc:  # noqa: BLE001 - diagnostics only
            last = "predicate raised {!r}".format(exc)
        raise AssertionError("{} (last value: {})".format(e, last)) from None


H.wait_for = wait_for


class Recorder(threading.Thread):
    """10 Hz plant state + mean motor output, and the FC's active boxes as often as MSP answers."""

    def __init__(self, fdm, motors, sitl):
        super().__init__(daemon=True)
        self.fdm = fdm
        self.motors = motors
        self.sitl = sitl
        self.running = True
        self.samples = []   # (t, east, north, up, ve, vn, vu, mean motor)
        self.modes = []     # (t, frozenset of active flight modes by box id, or None when MSP did not answer)
        self.debug = []     # (t, debug[0..7]) from MSP_DEBUG, for whatever debug_mode the config selected
        self.lock = threading.Lock()

    def run(self):
        next_t = time.monotonic()
        while self.running:
            now = time.monotonic()
            p, v = self.fdm.model.pos, self.fdm.model.vel
            with self.lock:
                self.samples.append((now, p[0], p[1], p[2], v[0], v[1], v[2],
                                     sum(self.motors.motors) / 4.0))
            try:
                modes = frozenset(self.sitl.modes())
            except (TimeoutError, RuntimeError, OSError):
                modes = None
            try:
                debug = struct.unpack("<8h", self.sitl.msp.request(MSP_DEBUG))
            except (TimeoutError, RuntimeError, OSError, struct.error):
                debug = None
            with self.lock:
                self.modes.append((now, modes))
                self.debug.append((now, debug))
            next_t += 0.1
            delay = next_t - time.monotonic()
            if delay > 0:
                time.sleep(delay)

    def snapshot(self):
        with self.lock:
            return list(self.samples), list(self.modes)

    def debug_rows(self):
        with self.lock:
            return list(self.debug)

    def shutdown(self):
        self.running = False
        if self.is_alive():
            self.join(timeout=1.0)


def between(rows, t0, t1):
    return [r for r in rows if t0 <= r[0] <= t1]


def hspeed(row):
    return math.hypot(row[4], row[5])


def longest_below(rows, t0, t1, speed_mps):
    """Longest stretch inside [t0, t1] with the horizontal speed below speed_mps."""
    best = cur = 0.0
    prev = None
    for r in between(rows, t0, t1):
        if hspeed(r) < speed_mps:
            cur = cur + (r[0] - prev) if prev is not None and cur > 0.0 else 0.1
            prev = r[0]
            best = max(best, cur)
        else:
            cur = 0.0
            prev = None
    return best


def longest_stop(rows, t0, t1):
    """Longest stretch inside [t0, t1] with the horizontal speed below STOP_SPEED_MPS."""
    return longest_below(rows, t0, t1, STOP_SPEED_MPS)


def boxes_absent(mode_rows, t0, t1, box, armed_box=H.BOX_ARM):
    """True if any MSP sample in [t0, t1] was taken while armed without `box` active."""
    for t, modes in mode_rows:
        if t0 <= t <= t1 and modes is not None and armed_box in modes and box not in modes:
            return True
    return False


def boxes_seen(mode_rows, t0, t1, box):
    return any(t0 <= t <= t1 and modes is not None and box in modes for t, modes in mode_rows)


ARRIVAL_M = 12.0   # inside this the aircraft is braking for home / landing: not a "stop"


def analyse(rec, t_event, t_land, until_arrival=True):
    """What happened after the event, measured against the state at the event.

    With until_arrival the window ends when the aircraft is braking for home, so
    the landing descent and the arrival brake are not read as a sink or a stop.
    """
    rows, mode_rows = rec.snapshot()
    at_event = min(rows, key=lambda r: abs(r[0] - t_event))
    if until_arrival:
        arrivals = [r[0] for r in rows if r[0] > t_event and math.hypot(r[1], r[2]) < ARRIVAL_M]
        t_end = arrivals[0] if arrivals else t_land
    else:
        t_end = t_land
    after = between(rows, t_event, t_end)
    home_leg = (t_event + 1.0, t_end)
    return {
        "alt_at_event_m": at_event[3],
        "hs_min_mps": min(hspeed(r) for r in between(rows, t_event, t_end)),
        "slow_s": longest_below(rows, t_event, t_end, SLOW_SPEED_MPS),
        "alt_min_m": min(r[3] for r in after),
        "alt_max_m": max(r[3] for r in after),
        "sink_m": at_event[3] - min(r[3] for r in after),
        "climb_peak_mps": max(r[6] for r in after),
        "sink_peak_mps": max(-r[6] for r in after),
        "dist_at_event_m": math.hypot(at_event[1], at_event[2]),
        "dist_max_m": max(math.hypot(r[1], r[2]) for r in after),
        "stop_s": longest_stop(rows, *home_leg),
        "since_event_s": t_end - t_event,
        "autopilot_dropped": boxes_absent(mode_rows, t_event, t_end, H.BOX_AUTOPILOT),
        "failsafe_seen": boxes_seen(mode_rows, t_event, t_end, H.BOX_FAILSAFE),
        "offboard_seen": boxes_seen(mode_rows, t_event, t_end, BOX_OFFBOARD),
    }


def motor_peak(motors, t0, t1):
    return max((sum(m[1:]) / 4.0 for m in motors.history if t0 <= m[0] <= t1), default=0.0)


class Flight:
    """One SITL sortie: feeds, recorder and the helpers the scenarios share."""

    def __init__(self, binary, leg_dir, extra_cfg=(), aux6_high=False, debug_mode=None):
        os.makedirs(leg_dir)
        self.sitl = H.Sitl(binary, leg_dir)
        self.rc = H.RcFeed()
        self.motors = H.MotorFeed()
        self.fdm = H.FdmFeed(self.motors)
        if debug_mode:
            extra_cfg = list(extra_cfg) + ["set debug_mode = {}".format(debug_mode)]
        self.recorder = Recorder(self.fdm, self.motors, self.sitl)
        self.aux6_high = aux6_high
        self.config = list(FAULT_CFG) + list(extra_cfg)
        self.host_stream = None
        self.host_sock = None

    def __enter__(self):
        self.sitl.provision(H.base_config(self.config))
        self.sitl.start()
        self.motors.start()
        if self.aux6_high:
            self.rc.set(RC_AUX6, H.RC_HIGH)   # read by the feed once it starts
        self.recorder.start()
        return self

    def __exit__(self, *exc):
        try:
            self.save("exit")
        except Exception as e:  # diagnostics must never mask the scenario's own outcome
            log(f"could not save diagnostics: {e}")
        self.stop_host_stream()
        self.recorder.shutdown()
        for feed in (self.rc, self.fdm, self.motors):
            feed.shutdown()
        self.sitl.stop()
        return False

    # --- flight phases ---------------------------------------------------

    def flip_return_switch(self):
        """Parked 120 m out in pilot hold; the pilot selects one-key return."""
        H.fly_out_and_park(self.sitl, self.rc, self.fdm, 120.0)
        kill_dist = self.fdm.distance_from_home()
        t_flip = time.monotonic()
        self.rc.set(7, H.RC_LOW)     # drop the pilot's ALTHOLD + POSHOLD
        self.rc.set(RC_RTH, H.RC_HIGH)
        H.wait_for(
            "return plan engaged via the switch (AUTOPILOT, no FAILSAFE)",
            lambda: (lambda m: H.BOX_AUTOPILOT in m and H.BOX_FAILSAFE not in m)(self.sitl.modes()),
            timeout=20,
        )
        return t_flip, kill_dist

    def wait_return_leg(self, kill_dist):
        """Climb and hover gate done: the aircraft is cruising toward home."""
        H.wait_for(
            "return leg under way (25 m closer than at the flip)",
            lambda: self.fdm.distance_from_home() < kill_dist - 25.0,
            timeout=120,
            interval=0.5,
        )
        return time.monotonic()

    def wait_landed(self, t_flip, timeout=180):
        H.wait_for(
            "touchdown disarms",
            lambda: self.fdm.model.on_ground() and H.BOX_ARM not in self.sitl.modes(),
            timeout=timeout,
            interval=0.5,
        )
        return time.monotonic()

    def landing_distance_m(self, t_flip):
        # fdm.history runs on the feed's own clock: convert through "now"
        fdm_now = self.fdm.now_t()
        wall_now = time.monotonic()
        td = self.fdm.touchdown(after_t=fdm_now - (wall_now - t_flip) - 1.0)
        return None if td is None else math.hypot(td[1], td[2])

    # --- faults ------------------------------------------------------------

    def start_host_stream(self, throttle_us):
        """The companion's control frame stream (mode_req=2), as the bridge sends it in a mission."""
        self.host_sock = socket.create_connection(("127.0.0.1", e2e.TCP_CUSTOM_LINK), 1.0)
        self.host_stream = e2e.CustomLinkHostStream(
            self.host_sock, [1500] * 16, {"throttle": throttle_us, "rates": (0, 0, 0), "arm": 0})
        self.host_stream.start()
        time.sleep(0.3)   # frames on the wire and fresh at the FC

    def stop_host_stream(self):
        if self.host_stream is not None:
            self.host_stream.stop()
            self.host_stream = None
        if self.host_sock is not None:
            self.host_sock.close()
            self.host_sock = None

    def finish(self, name, t_event, t_flip, extra=None, until_arrival=True):
        t_land = self.wait_landed(t_flip)
        m = analyse(self.recorder, t_event, t_land, until_arrival)
        m["landed_m_from_home"] = self.landing_distance_m(t_flip)
        m["landed"] = self.fdm.model.on_ground() and H.BOX_ARM not in self.sitl.modes()
        if extra:
            m.update(extra(self, t_event, t_land))
        self.save(name)
        return m

    def save(self, name):
        rows, mode_rows = self.recorder.snapshot()
        t0 = rows[0][0] if rows else 0.0
        path = os.path.join(self.sitl.workdir, "trajectory.csv")
        with open(path, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["t", "east_m", "north_m", "up_m", "ve_mps", "vn_mps", "vu_mps", "motor_mean"])
            for r in rows:
                w.writerow([f"{r[0] - t0:.2f}"] + [f"{x:.3f}" for x in r[1:]])
        with open(os.path.join(self.sitl.workdir, "modes.csv"), "w", newline="") as f:
            w = csv.writer(f)
            for t, modes in mode_rows:
                w.writerow([f"{t - t0:.2f}", "" if modes is None else " ".join(str(b) for b in sorted(modes))])
        debug_rows = self.recorder.debug_rows()
        if any(d is not None for _, d in debug_rows):
            with open(os.path.join(self.sitl.workdir, "debug.csv"), "w", newline="") as f:
                w = csv.writer(f)
                for t, d in debug_rows:
                    w.writerow([f"{t - t0:.2f}"] + ([""] * 8 if d is None else list(d)))


# --- scenarios -------------------------------------------------------------

def scenario_fix_flag_dip(fl):
    t_flip, kill_dist = fl.flip_return_switch()
    t_event = fl.wait_return_leg(kill_dist)
    log("solution invalid for 2 s (receiver still reporting)")
    fl.fdm.gps_fix_valid = False
    time.sleep(2.0)
    fl.fdm.gps_fix_valid = True
    return fl.finish("fix_dip", t_event, t_flip)


def gps_outage(fl, seconds):
    t_flip, kill_dist = fl.flip_return_switch()
    t_event = fl.wait_return_leg(kill_dist)
    log(f"receiver silent for {seconds:.0f} s")
    fl.fdm.gps_valid = False
    time.sleep(seconds)
    fl.fdm.gps_valid = True
    return fl.finish("fix_outage", t_event, t_flip)


def scenario_fix_outage(fl):
    return gps_outage(fl, 5.0)


def scenario_fix_outage_long(fl):
    return gps_outage(fl, 9.0)


def scenario_gps_outlier(fl):
    H.fly_out_and_park(fl.sitl, fl.rc, fl.fdm, 120.0)
    kill_dist = fl.fdm.distance_from_home()
    t_flip = time.monotonic()
    # The FC latches the solution at 10 Hz and the plan is frozen from whatever it latched
    # when the dial moves: the outlier has to be the last latched solution at the flip.
    # Horizontal only: the simulator derives its barometer from the same feed
    # field as the GPS altitude, so a vertical offset here would also be a
    # barometer fault (a different failure, with no fix to test). The altitude
    # side of the plan is covered by the unit tests.
    fl.fdm.gps_offset_m = (150.0, 0.0, 0.0)
    time.sleep(0.15)
    fl.rc.set(7, H.RC_LOW)
    fl.rc.set(RC_RTH, H.RC_HIGH)
    H.wait_for(
        "return plan engaged via the switch (AUTOPILOT, no FAILSAFE)",
        lambda: (lambda m: H.BOX_AUTOPILOT in m and H.BOX_FAILSAFE not in m)(fl.sitl.modes()),
        timeout=20,
    )
    time.sleep(0.05)
    fl.fdm.gps_offset_m = (0.0, 0.0, 0.0)
    log("position solution clean again")

    def extra(self, t_event, t_land):
        return {"dist_at_flip_m": kill_dist}

    return fl.finish("gps_outlier", t_flip, t_flip, extra, until_arrival=False)


def scenario_rc_blip(fl):
    t_flip, kill_dist = fl.flip_return_switch()
    t_event = fl.wait_return_leg(kill_dist)
    log("RC link down for 3 s")
    fl.rc.stop_stream()
    time.sleep(3.0)
    fl.rc.resume_stream()
    return fl.finish("rc_blip", t_event, t_flip)


def scenario_rth_dropout(fl):
    t_flip, kill_dist = fl.flip_return_switch()
    fl.start_host_stream(throttle_us=2000)
    t_event = fl.wait_return_leg(kill_dist)
    log("RTH channel low for two frames; BOXOFFBOARD switch on, companion streaming full throttle")
    fl.rc.hold(RC_RTH, H.RC_LOW, 0.045)

    def extra(self, t_event, t_land):
        return {"motor_peak": motor_peak(self.motors, t_event, t_event + 1.5)}

    return fl.finish("rth_dropout", t_event, t_flip, extra)


SCENARIOS = {
    "fix_dip": (scenario_fix_flag_dip, [], {}),
    "fix_outage": (scenario_fix_outage, [], {}),
    "fix_outage_long": (scenario_fix_outage_long, [], {}),
    "gps_outlier": (scenario_gps_outlier, [], {}),
    "rc_blip": (scenario_rc_blip, [], {}),
    "rth_dropout": (scenario_rth_dropout, [f"aux 6 {BOX_OFFBOARD} 5 1700 2100 0 0"], {"aux6_high": True}),
}


# --- expectations ----------------------------------------------------------

def check(name, m, expect):
    """Returns the list of failed expectations (empty when the binary behaves as `expect`)."""
    fails = []

    def want(cond, text):
        if not cond:
            fails.append(text)

    if "error" in m:
        fails.append("scenario did not complete: " + m["error"])
        return fails
    landed = m.get("landed")
    if expect != "none":
        want(landed, "did not land and disarm")
    if expect == "fixed":
        # (The baseline lands short of home after a long outage: that is its fault.)
        want(m.get("landed_m_from_home", 99.0) < 15.0,
            f"landed {m.get('landed_m_from_home'):.1f} m from home")
    if expect == "none":
        return fails

    # Measured on the home leg only (until the arrival brake). The leg cruises at
    # about 5 m/s. The simulator replays the last GPS solution as new for 2.5 s
    # after a receiver goes silent, so a silent receiver is "fresh" for that long.
    if name in ("fix_dip", "fix_outage", "fix_outage_long"):
        long_outage = name == "fix_outage_long"
        if expect == "baseline":
            # The plan is dropped when the fix flag goes: the rebuilt plan brakes
            # before setting out again (the drop itself can be too short for the
            # 10 Hz mode sampling to catch).
            want(m["autopilot_dropped"] or m["hs_min_mps"] < 0.5, "return was not interrupted by the fix loss")
            want(m["hs_min_mps"] < 0.5, f"did not brake on the way home ({m['hs_min_mps']:.2f} m/s)")
        else:
            if not long_outage:
                # The position estimate rode through it: the plan never left. (The
                # aircraft still brakes when the solution returns, on either
                # firmware: the simulator replayed the stale solution as new.)
                want(not m["autopilot_dropped"], "AUTOPILOT dropped on a fix loss the estimate rode through")
            # (After a long outage the estimate really was lost and the plan was
            # rebuilt: it carries on home instead of descending, regaining height
            # along the way.)
            want(m["sink_m"] < 1.5 + (5.0 if long_outage else 0.0), f"sank {m['sink_m']:.2f} m during the fix loss")
            if long_outage:
                want(m["slow_s"] < 5.0, f"slowed down for {m['slow_s']:.1f} s on the way home")
                want(m["climb_peak_mps"] < 2.2, f"climbed back at {m['climb_peak_mps']:.2f} m/s")
    return fails


def run_scenario(name, binary, workdir, debug_mode=None):
    body, extra_cfg, opts = SCENARIOS[name]
    opts = dict(opts)
    if debug_mode:
        opts["debug_mode"] = debug_mode
    log(f"=== scenario: {name}")
    for attempt in range(2):
        metrics = run_leg(name, binary, workdir, body, extra_cfg, opts)
        if "error" not in metrics or "arming flags clear" not in metrics["error"] or attempt == 1:
            return metrics
        # A simulator that booted with its arming disables never clearing (seen
        # now and then, whatever firmware is running): the flight never began,
        # so run it again rather than report it as a fault-scenario result.
        log(f"=== RETRY: {name}: simulator did not finish booting")
    return metrics


def run_leg(name, binary, workdir, body, extra_cfg, opts):
    leg_dir = os.path.join(workdir, name)
    shutil.rmtree(leg_dir, ignore_errors=True)
    try:
        with Flight(binary, leg_dir, extra_cfg, **opts) as fl:
            metrics = body(fl)
    except (AssertionError, RuntimeError, TimeoutError, OSError) as e:
        log(f"=== ERROR: {name}: {e}")
        return {"error": str(e)}
    log("=== DONE: " + name + " " + json.dumps({k: (round(v, 2) if isinstance(v, float) else v)
                                                  for k, v in metrics.items()}))
    return metrics


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    default_binary = os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(
        os.path.abspath(__file__))))), "obj", "main", "betaflight_SITL.elf")
    ap.add_argument("--binary", default=default_binary)
    ap.add_argument("--scenario", default="all", choices=["all"] + list(SCENARIOS))
    ap.add_argument("--expect", default="none", choices=["none", "baseline", "fixed"])
    ap.add_argument("--workdir", default="/tmp/rth_fault")
    ap.add_argument("--recheck", metavar="DIR",
                    help="evaluate the results.json saved in DIR against --expect instead of flying")
    ap.add_argument("--debug-mode", help="also 'set debug_mode = ...' and record MSP_DEBUG (8 values at 10 Hz)")
    args = ap.parse_args()
    if args.recheck:
        saved = json.load(open(os.path.join(args.recheck, "results.json")))
        bad = 0
        for name, m in saved.items():
            failed = check(name, m, args.expect)
            bad += bool(failed)
            log(("UNEXPECTED  " if failed else "as expected ({}): ".format(args.expect)) + name
                + (": " + "; ".join(failed) if failed else ""))
        return 1 if bad else 0
    binary = os.path.abspath(args.binary)

    os.makedirs(args.workdir, exist_ok=True)
    names = list(SCENARIOS) if args.scenario == "all" else [args.scenario]
    results = {}
    for name in names:
        m = run_scenario(name, binary, args.workdir, args.debug_mode)
        m = dict(m)
        m["failed_expectations"] = check(name, m, args.expect)
        results[name] = m

    out = os.path.join(args.workdir, "results.json")
    previous = {}
    if os.path.exists(out):
        try:
            previous = json.load(open(out))
        except ValueError:
            previous = {}
    previous.update(results)
    with open(out, "w") as f:
        json.dump(previous, f, indent=1)

    log("--- summary (" + args.expect + ")")
    bad = 0
    for name, m in results.items():
        if "error" in m:
            bad += 1
            log(f"ERROR  {name}: {m['error']}")
            continue
        log("  ".join(f"{k}={v:.2f}" if isinstance(v, float) else f"{k}={v}" for k, v in m.items()
                      if k not in ("failed_expectations",)) + f"  [{name}]")
        if m["failed_expectations"]:
            bad += 1
            log(f"UNEXPECTED  {name}: " + "; ".join(m["failed_expectations"]))
        else:
            log(f"as expected ({args.expect}): {name}")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
