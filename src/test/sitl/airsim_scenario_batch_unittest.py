#!/usr/bin/env python3
"""Offline tests of airsim_scenario_batch.py: commands, truth geometry, artifact analysis, verdicts
and the summary. No simulator and no ROS are needed."""

import contextlib
import csv
import io
import json
import math
import subprocess
import sys
import tempfile
import textwrap
import threading
import time
import types
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import airsim_scenario_batch as batch

TRUTH_HEADER = batch.TRUTH_COLUMNS


def truth_rows(samples):
    """[(t, c_pos, c_vel, t_pos, t_vel)] -> rows as read_truth() returns them."""
    return [(t, *c_pos, *c_vel, *t_pos, *t_vel) for t, c_pos, c_vel, t_pos, t_vel in samples]


def straight_pass(offset_y=0.0, below=0.5, speed=20.0, target_speed=5.0, t_closest=102.5,
                  start=100.0, end=105.0, dt=0.025):
    """The interceptor flies +x at `speed` and the target +x at `target_speed`, abreast at
    t_closest; the target then sits `offset_y` beside and `below` above the interceptor's track:
    a free pass whose closest approach is hypot(offset_y, below)."""
    samples = []
    t = start
    while t <= end + 1e-9:
        samples.append((t, (speed * (t - t_closest), offset_y, -50.0), (speed, 0.0, 0.0),
                        (target_speed * (t - t_closest), 0.0, -50.0 - below), (target_speed, 0.0, 0.0)))
        t += dt
    return truth_rows(samples)


def struck_pass(loss, thrown, freeze_target=False, later_drop=0.0, target_speed=5.0, throw_after=0):
    """The geometry test's pass (straight_pass(offset_y=0.4, below=0.5)) with a strike at the first
    sample with the interceptor 1.25 m short of the target: the interceptor keeps its heading and
    loses `loss` of speed, the target's velocity changes by `thrown` `throw_after` samples after
    the strike sample (and, with `freeze_target`, its position freezes from then on), and
    `later_drop` more speed goes 0.4 s after the strike, as a post-strike manoeuvre would."""
    out = list(straight_pass(offset_y=0.4, below=0.5, target_speed=target_speed))
    cut = next(i for i, r in enumerate(out) if r[1] >= -1.25)
    out, c_vel = out[:cut + 1], [20.0 - loss, 0.0, 0.0]
    c_pos, t_pos = list(out[-1][1:4]), list(out[-1][7:10])
    t_vel = [target_speed, 0.0, 0.0]
    for k in range(1, 41):
        c_pos = [p + v * 0.025 for p, v in zip(c_pos, c_vel)]
        if k == throw_after + 1:
            t_vel = [target_speed + thrown[0], thrown[1], thrown[2]]
        if not (freeze_target and k > throw_after):
            t_pos = [p + v * 0.025 for p, v in zip(t_pos, t_vel)]
        out.append((out[-1][0] + 0.025, *c_pos, *c_vel, *t_pos, *t_vel))
        if k == 16:
            c_vel = [c_vel[0] - later_drop, 0.0, 0.0]
    return out


def child_start_time(proc):
    return batch.process_start_time(proc.pid) or 0.0


def judged(scenario, flights, criteria=None):
    return {criterion: (ok, detail) for criterion, ok, detail in
            batch.judge(scenario, batch.scenario_stats(flights), criteria or batch.Criteria())}


class ScenarioBatchTest(unittest.TestCase):
    def test_six_scenarios_build_their_mission_commands(self):
        self.assertEqual(list(batch.SCENARIOS),
                         ["acceptance", "handheld", "latch", "fast", "user", "hover"])
        opts = SimpleNamespace(config=Path("profile.yaml"), extra=["--pitch-aim", "10"],
                               host="127.0.0.1", rpc_port=41451)
        argv = batch.mission_command(batch.SCENARIOS["latch"], 2, "/tmp/b", opts)
        self.assertEqual(argv[:2][1], str(batch.MISSION))
        for flag, value in (("--config", str(Path("profile.yaml").resolve())),
                            ("--host", "127.0.0.1"), ("--rpc-port", "41451"),
                            ("--balloon-motion", "orbit"),
                            ("--balloon-orbit-radius", "10.0"), ("--balloon-orbit-speed", "3.0"),
                            ("--guidance-speed", "60.0"), ("--launcher-release-delay", "0.5"),
                            ("--workdir", "/tmp/b/latch_r2/mission")):
            self.assertEqual(argv[argv.index(flag) + 1], value, flag)
        self.assertIn("--no-interactive", argv)                 # the profile says interactive: true
        self.assertNotIn("--guidance-backend", argv)             # the nodes' parameters are the yaml's
        self.assertEqual(argv[-2:], ["--pitch-aim", "10"])          # --extra comes last: it can override
        hover = batch.mission_command(batch.SCENARIOS["hover"], 1, "/tmp/b", opts)
        self.assertIn("--no-launcher", hover)
        self.assertNotIn("--launcher-release-delay", hover)
        self.assertTrue(all(not s.airborne for k, s in batch.SCENARIOS.items() if k != "hover"))

    def test_handheld_scenario_alternates_the_two_real_launch_conditions(self):
        scenario = batch.SCENARIOS["handheld"]
        self.assertFalse(scenario.airborne)
        conditions = []
        for index in range(1, 5):
            argv = batch.mission_command(scenario, index, "/tmp/b", SimpleNamespace(
                config=Path("profile.yaml"), extra=[], host="127.0.0.1", rpc_port=41451))
            self.assertIn("--handheld-launcher", argv)
            self.assertEqual(argv[argv.index("--handheld-tremor") + 1], "2.0")   # the real hands' mean
            conditions.append((argv[argv.index("--handheld-target-up") + 1],
                               argv[argv.index("--handheld-target-left") + 1],
                               argv[argv.index("--handheld-roll") + 1]))
        self.assertEqual(conditions[0], ("9.0", "3.5", "19.0"))   # the first real launch
        self.assertEqual(conditions[1], ("7.3", "0.6", "0.0"))    # the second
        self.assertEqual(conditions[0], conditions[2])            # round robin
        self.assertEqual(conditions[1], conditions[3])
        # every other launcher scenario is unheld: no variant arguments at all
        for key, other in batch.SCENARIOS.items():
            if key != "handheld":
                self.assertFalse(other.variants, key)
                self.assertNotIn("--handheld-launcher", other.args, key)

    def test_slow_target_scenarios_ask_for_thirty_meters_per_second(self):
        """The acceptance and handheld geometries ask for 30 m/s of closing speed (until
        2026-12-25: 20), the user's requirement being more than 20 m/s of horizontal speed at the
        strike in every scenario."""
        for key, scenario in batch.SCENARIOS.items():
            argv = scenario.args
            self.assertEqual(argv.count("--guidance-speed"), 1, key)
            if key in ("acceptance", "handheld"):
                self.assertEqual(argv[argv.index("--guidance-speed") + 1], "30.0", key)
                self.assertGreaterEqual(float(argv[argv.index("--guidance-speed") + 1]), 30.0)

    def test_scenario_selection_rejects_unknown_names_and_keeps_order(self):
        self.assertEqual(batch.parse_scenarios("hover,fast,hover"), ["hover", "fast"])
        self.assertEqual(batch.parse_scenarios(""), list(batch.SCENARIOS))
        with self.assertRaises(Exception):
            batch.parse_scenarios("latch,noise")

    def test_free_pass_reports_its_closest_approach(self):
        rows = straight_pass(offset_y=0.3, below=0.6)
        result = batch.pre_strike_pass(rows, 100.0, 105.0)
        self.assertFalse(result["strike"])
        self.assertAlmostEqual(result["miss_m"], math.hypot(0.3, 0.6), places=5)
        self.assertAlmostEqual(result["up_m"], 0.6, places=5)       # interceptor below the target
        # The interceptor passes 0.3 m east of a northbound target: the target is to the left of
        # its heading, so cross is negative (summarize.contact_geometry's sign convention).
        self.assertAlmostEqual(result["cross_m"], -0.3, places=5)
        self.assertAlmostEqual(batch.pre_strike_pass(straight_pass(offset_y=-0.3), 100.0, 105.0)["cross_m"],
                               0.3, places=5)
        self.assertAlmostEqual(result["closest_m"], math.hypot(0.3, 0.6), places=5)
        self.assertAlmostEqual(result["t_closest"], 102.5, places=5)

    def test_pass_geometry_comes_from_the_truth_inside_the_window_only(self):
        rows = straight_pass() + [                         # a later, closer approach of a parked pair
            (110.0, 0.0, 0.0, -50.0, 0.0, 0.0, 0.0, 0.0, 0.0, -50.2, 0.0, 0.0, 0.0)]
        self.assertAlmostEqual(batch.pre_strike_pass(rows, 100.0, 105.0)["miss_m"], 0.5, places=5)
        self.assertIsNone(batch.pre_strike_pass(rows[:3], 100.0, 105.0))
        self.assertIsNone(batch.pre_strike_pass([], 100.0, 105.0))

    def test_strike_response_is_removed_from_the_pass(self):
        # Before the strike: a free pass that would come within hypot(0.4, 0.5) = 0.64 m. The
        # strike (speed 20 -> 10 m/s between two samples at x = -1 m) is followed by the recorded
        # minimum 0.1 m from the target: the collision response, not where the guidance aimed.
        rows = straight_pass(offset_y=0.4, below=0.5, target_speed=0.0)
        cut = next(i for i, r in enumerate(rows) if r[1] >= -1.0)
        strike_rows = [rows[i] for i in range(cut + 1)]
        for k in range(1, 5):                               # 11.6 m/s, straight onto the target
            strike_rows.append((strike_rows[-1][0] + 0.025, -1.0 + 0.25 * k, 0.4 - 0.1 * k, -50.0 - 0.125 * k,
                                10.0, -4.0, -5.0, 0.0, 0.0, -50.5, 0.0, 0.0, 0.0))
        tail = strike_rows[-1]
        for k in range(1, 40):                              # at rest on the target
            strike_rows.append((tail[0] + 0.025 * k, *tail[1:4], 0.0, 0.0, 0.0, *tail[7:10], 0.0, 0.0, 0.0))
        result = batch.pre_strike_pass(strike_rows, 100.0, 110.0)
        self.assertTrue(result["strike"])
        self.assertLess(result["closest_m"], 0.2)           # the recorded minimum lies after the strike
        self.assertAlmostEqual(result["miss_m"], math.hypot(0.4, 0.5), places=2)
        self.assertAlmostEqual(result["up_m"], 0.5, places=2)

    def test_an_oblique_hit_is_found_from_the_balloon_not_from_a_later_speed_drop(self):
        # The user scenario's crossing balloon: the interceptor's path meets the balloon at about
        # 40 degrees, so the exchange costs it under 3 m/s of speed; the speed rule alone missed
        # the strike (strike=False) and fell back to the post-exchange sample (2026-12-09:
        # 0.74-0.84 m instead of 0.29-0.44 m), or picked a later manoeuvre drop when present.
        rows = struck_pass(loss=2.9, thrown=(3.0, 0.0, 0.0), later_drop=6.0)
        result = batch.pre_strike_pass(rows, 100.0, 110.0)
        self.assertTrue(result["strike"])
        self.assertAlmostEqual(result["miss_m"], math.hypot(0.4, 0.5), places=2)
        self.assertAlmostEqual(result["up_m"], 0.5, places=2)

    def test_a_burst_is_found_from_the_balloon_stopping(self):
        # Burst mode: about 2 m/s of speed, and the balloon is parked where it burst.
        rows = struck_pass(loss=2.2, thrown=(-5.0, 0.0, 0.0), freeze_target=True)
        result = batch.pre_strike_pass(rows, 100.0, 110.0)
        self.assertTrue(result["strike"])
        self.assertAlmostEqual(result["miss_m"], math.hypot(0.4, 0.5), places=2)
        self.assertAlmostEqual(result["cross_m"], -0.4, places=2)

    def test_a_balloon_that_changes_velocity_after_the_closest_approach_is_not_the_strike(self):
        # A burst on a balloon that stood still (no change at the strike, 2.2 m/s of speed lost),
        # and then some later jolt of the balloon: that is after the pass, not the strike, and
        # the sample before it must not be scored as the pass.
        rows = struck_pass(loss=2.2, thrown=(3.0, 0.0, 0.0), target_speed=0.0, throw_after=4)
        result = batch.pre_strike_pass(rows, 100.0, 110.0)
        self.assertFalse(result["strike"])
        self.assertAlmostEqual(result["miss_m"], math.hypot(0.4, 0.5), places=2)

    def test_a_strike_on_the_sample_right_after_the_closest_approach_is_still_the_strike(self):
        # The balloon is thrown off faster than the interceptor flies, so the pair is no longer
        # closing on the first sample after the strike. A strike may lie one sample past the
        # recorded minimum (the pair separates straight from the contact): it must be searched.
        rows = struck_pass(loss=2.9, thrown=(20.0, 0.0, 0.0))
        pre = batch.pre_strike_pass(rows, 100.0, 110.0)
        self.assertTrue(pre["strike"])
        self.assertAlmostEqual(pre["miss_m"], math.hypot(0.4, 0.5), places=2)

    def test_a_graze_leaves_the_pass_free(self):
        # A throw of exactly the threshold and under 3 m/s of speed lost: neither signature, as
        # for a miss.
        rows = struck_pass(loss=1.0, thrown=(2.0, 0.0, 0.0))
        result = batch.pre_strike_pass(rows, 100.0, 110.0)
        self.assertFalse(result["strike"])
        self.assertAlmostEqual(result["miss_m"], math.hypot(0.4, 0.5), places=2)

    def test_a_crossing_target_velocity_enters_the_carried_miss(self):
        # Interceptor +x at 20 m/s, 0.4 m beside +x; target +y at 5 m/s, 0.5 m above, abreast at
        # t = 102.5 s; strike 1.5 m short of the crossing (t = 102.425 s). Ignoring the target's
        # velocity gives ~0.92 m; carrying the true relative velocity gives ~0.633 m.
        t_cross = 102.5
        rows = []
        t = 100.0
        while t <= 102.425 + 1e-9:
            rows.append((t, 20.0 * (t - t_cross), 0.4, -50.0, 20.0, 0.0, 0.0,
                         0.0, 5.0 * (t - t_cross), -50.5, 0.0, 5.0, 0.0))
            t += 0.025
        c_pos, t_pos = list(rows[-1][1:4]), list(rows[-1][7:10])
        c_vel, t_vel = [17.1, 0.0, 0.0], [3.0, 5.0, 0.0]   # < 3 m/s speed loss, > 2 m/s balloon jump
        for _ in range(40):
            c_pos = [p + v * 0.025 for p, v in zip(c_pos, c_vel)]
            t_pos = [p + v * 0.025 for p, v in zip(t_pos, t_vel)]
            rows.append((rows[-1][0] + 0.025, *c_pos, *c_vel, *t_pos, *t_vel))
        result = batch.pre_strike_pass(rows, 100.0, 110.0)
        self.assertTrue(result["strike"])
        expected = math.sqrt((-20.0 * (2.0 / 425.0)) ** 2 + (-0.4 + 5.0 * (2.0 / 425.0)) ** 2 + 0.25)
        self.assertAlmostEqual(result["miss_m"], expected, places=3)

    def test_a_recorder_gap_inside_5m_is_not_mistaken_for_a_strike(self):
        # Braking pass (15 m/s^2) with a 0.25 s recorder gap inside 5 m: speed falls > 3 m/s across
        # the gap, but samples spaced more than STRIKE_MAX_DT_S apart are not a single-step strike.
        rows = []
        x, v = -6.0, 22.0
        t = 100.0
        while t <= 102.5:
            rows.append((t, x, 0.4, -50.0, v, 0.0, 0.0, 0.0, 0.0, -50.5, 0.0, 0.0, 0.0))
            dt = 0.25 if -2.5 <= x <= -1.5 else 0.025
            x += v * dt - 0.5 * 15.0 * dt * dt
            v = max(v - 15.0 * dt, 5.0)
            t += dt
        result = batch.pre_strike_pass(rows, 99.0, 105.0)
        self.assertFalse(result["strike"])

    def test_a_low_truth_rate_still_detects_the_strike(self):
        # 10 Hz truth recording (dt = 0.10 s > 0.06 s): the gap guard scales with median_dt so a
        # real strike at lower --truth-hz is still detected.
        rows = straight_pass(offset_y=0.4, below=0.5, target_speed=5.0, dt=0.10)
        cut = next(i for i, r in enumerate(rows) if r[1] >= -1.25)
        rows = rows[:cut + 1]
        c_pos, t_pos = list(rows[-1][1:4]), list(rows[-1][7:10])
        c_vel, t_vel = [17.1, 0.0, 0.0], [8.0, 0.0, 0.0]
        for _ in range(10):
            c_pos = [p + v * 0.10 for p, v in zip(c_pos, c_vel)]
            t_pos = [p + v * 0.10 for p, v in zip(t_pos, t_vel)]
            rows.append((rows[-1][0] + 0.10, *c_pos, *c_vel, *t_pos, *t_vel))
        result = batch.pre_strike_pass(rows, 100.0, 110.0)
        self.assertTrue(result["strike"])
        self.assertAlmostEqual(result["miss_m"], math.hypot(0.4, 0.5), places=2)

    def test_a_free_pass_whose_closest_approach_falls_between_samples_is_interpolated(self):
        """A strike without a speed drop the rule can see (the simulator's Burst contact mode takes
        about 2 m/s; a free pass the same): there is no drop to find, and the recorded minimum is
        a sample up to half a sample interval away from the true closest approach. The last
        closing sample is carried on instead (here: the pass of the geometry test, 0.4 m beside
        and 0.5 m below the target, with its closest approach half a sample off the 40 Hz grid)."""
        rows = straight_pass(offset_y=0.4, t_closest=102.5 + 0.0125)
        sampled = min(math.dist(r[7:10], r[1:4]) for r in rows)
        self.assertGreater(sampled, 0.66)                                  # hypot(0.25, 0.4, 0.5): overstated
        result = batch.pre_strike_pass(rows, 100.0, 105.0)
        self.assertFalse(result["strike"])
        self.assertAlmostEqual(result["miss_m"], math.hypot(0.4, 0.5), places=5)
        self.assertAlmostEqual(result["cross_m"], -0.4, places=5)          # the sign convention of the geometry test
        self.assertAlmostEqual(result["up_m"], 0.5, places=5)
        self.assertAlmostEqual(result["closest_m"], sampled, places=5)    # the recorded figure is kept as is

    def test_pass_ignores_samples_that_are_not_finite(self):
        rows = straight_pass(offset_y=0.3, below=0.6)
        rows.insert(len(rows) // 2, (102.5, float("nan"), 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0))
        rows.insert(len(rows) // 3, (101.0, 1.0e8, 1.0e8, 1.0e8, 1.0e8, 1.0e8, 1.0e8, 0.0, 0.0, -50.6, 0.0, 5.0, 0.0))
        result = batch.pre_strike_pass(rows, 100.0, 105.0)
        self.assertAlmostEqual(result["miss_m"], math.hypot(0.3, 0.6), places=5)
        self.assertIsNone(batch.pre_strike_pass([(101.0, float("nan")) + (0.0,) * 12] * 10, 100.0, 105.0))

    def missions_alive_guard(self):
        """Belt over the hermetic wrapper below: a test that makes the batch scan and stop
        processes does not run at all while a real mission is alive on this machine."""
        if batch.mission_processes():
            self.skipTest("a mission is running on this machine: this test must not touch it")

    def hermetic_processes(self, root):
        """Hermetic by force: the batch finds mission processes by script NAME, and its cleanup
        stops whatever it finds that was not there before. A real flight running on this machine
        while a test ran was killed that way (2026-12-07), so inside this context the batch sees
        only processes whose command line names this test's own temporary directory."""
        real_argv = batch.process_argv

        def argv_of_this_test_only(pid):
            argv = real_argv(pid)
            return argv if any(str(root) in part for part in argv) else []

        return patch.object(batch, "process_argv", argv_of_this_test_only)

    def test_ctrl_c_during_a_flight_stops_the_mission_and_keeps_the_flights_record(self):
        self.missions_alive_guard()
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            # the stand-in mission leaves a child behind (as a real one leaves SITL, the ROS
            # launch and the balloon script), then runs for half a minute
            (root / "airsim_balloon_target.py").write_text("import time\nwhile True:\n    time.sleep(0.2)\n")
            (root / "airsim_intercept_mission.py").write_text(textwrap.dedent("""
                import os, subprocess, sys, time
                subprocess.Popen([sys.executable, os.path.join(os.path.dirname(__file__), "airsim_balloon_target.py")])
                time.sleep(30)
            """))
            (root / "profile.yaml").write_text("launcher: true\n")
            opts = SimpleNamespace(config=root / "profile.yaml", host="127.0.0.1", rpc_port=41451, extra=[],
                                   ros_domain=79, env={}, truth_hz=100.0, timeout=60.0)
            real_popen = subprocess.Popen
            interrupts = []

            def popen_whose_wait_is_interrupted(*args, **kwargs):
                proc = real_popen(*args, **kwargs)
                real_wait = proc.wait

                def wait(timeout=None):
                    if len(interrupts) < 2:
                        interrupts.append(time.time())   # Ctrl-C while the mission ran, and again in the cleanup
                        if len(interrupts) == 1:
                            orphan = []                  # ...once the mission has started its child
                            deadline = time.monotonic() + 10.0
                            while time.monotonic() < deadline and not orphan:
                                orphan = [pid for pid, name in batch.mission_processes()
                                          if name == "airsim_balloon_target.py"]
                                time.sleep(0.05)
                        raise KeyboardInterrupt
                    return real_wait(timeout=timeout)
                proc.wait = wait
                return proc

            with self.hermetic_processes(root):
                before = {pid for pid, _ in batch.mission_processes()}
                left = None
                try:
                    with patch.object(batch, "MISSION", root / "airsim_intercept_mission.py"), \
                            patch.dict(sys.modules, {"cosysairsim": self.fake_airsim()}), \
                            patch.object(batch.subprocess, "Popen", popen_whose_wait_is_interrupted), \
                            contextlib.redirect_stdout(io.StringIO()):
                        with self.assertRaises(KeyboardInterrupt):
                            batch.fly(batch.SCENARIOS["hover"], 1, root / "out", opts, None)
                    # read before this test's own cleanup, so it is fly() that is judged
                    left = {pid for pid, _ in batch.mission_processes()} - before
                finally:              # whatever a regression leaves behind is not left to the next test
                    batch.terminate([pid for pid, _ in batch.mission_processes() if pid not in before])
                # even a second Ctrl-C during the cleanup: the batch itself stopped the mission's
                # child, left nothing behind, and kept the record
                self.assertEqual(left, set())
            recorded = json.loads((root / "out" / "hover_r1" / "batch.json").read_text())
            self.assertEqual([leftover["name"] for leftover in recorded["leftovers"]], ["airsim_balloon_target.py"])
            self.assertEqual((recorded["returncode"], recorded["timed_out"]), (None, False))
            self.assertGreaterEqual(recorded["truth_samples"], 1)

    def test_mission_window_from_events_and_from_the_console(self):
        with tempfile.TemporaryDirectory() as directory:
            events = Path(directory) / "events.csv"
            events.write_text("t_wall,mission_state\n1000.5,0\n1010.25,1\n1019.75,0\n")
            self.assertEqual(batch.mission_window(events, "", [(999.0,) * 13], None), (1010.25, 1020.75))
            events.write_text("t_wall,mission_state\n1000.5,0\n1010.25,1\n")     # never switched off
            self.assertEqual(batch.mission_window(events, "", [(999.0,) * 13, (1030.0,) * 13], None),
                             (1010.25, 1031.0))
            events.unlink()
            reference = batch.time.mktime((2026, 12, 4, 12, 0, 0, 0, 0, -1)) + 0.9
            console = ("[mission 12:00:01] bridge emitted MISSION after simulated AUX4 pulse\n"
                       "[mission 12:00:09] INTERCEPT: closest approach 0.58 m (interpolated 0.55 m, t+7.3 s)\n")
            self.assertEqual(batch.mission_window(events, console, [], reference),
                             (reference - 0.9, reference - 0.9 + 10.0))
            # with truth the window runs to the end of the recording: after "target lost" the craft
            # may keep closing for a moment
            self.assertEqual(batch.mission_window(events, console, [(99.0,) * 13, (107.5,) * 13], reference),
                             (reference - 0.9, 107.5))
            self.assertIsNone(batch.mission_window(events, "[mission 12:00:01] hover at 3.0 m", [], reference))

    def make_flight(self, directory, name, scenario, *, outcome="hit", closest=0.58, rth="returned",
                    error=None, ground_launch=1, boost="by the latch release", balloon="knocked",
                    samples=None, events=((99.0, 0), (100.0, 1), (105.0, 0)), console_extra="", timed_out=False,
                    console_outcome="INTERCEPT: closest approach 0.58 m (interpolated 0.55 m, t+7.3 s)",
                    standing_start="auto", report=None):
        flight = Path(directory) / name
        (flight / "mission").mkdir(parents=True)
        intercept = {"outcome": outcome, "closest_distance_m": closest, "duration_s": 7.3}
        (flight / "mission" / "report.json").write_text(json.dumps(report if report is not None else {
            "phases": {"intercept": intercept, "rth": {"outcome": rth, "error": error}},
            "error": error, "passed": outcome == "hit" and rth == "returned" and error is None}))
        if standing_start == "auto":                  # what the node logs for a handover
            standing_start = int(scenario.airborne and ground_launch == 0)
        (flight / "mission" / "interceptor.log").write_text(
            ("[INFO] Ground launch detected (landed state ON_GROUND)\n" if ground_launch else "")
            + ("[INFO] Standing start (triggered in the air, controller.standing_start): from-rest lateral "
               "laws, no launch boost\n" if standing_start else "")
            + (f"[INFO] Launch boost ended at t+0.271 s {boost}: body-axis acceleration 0.5 .. 1.2\n"
               if boost and ground_launch else ""))
        if balloon is not None:                    # None: the script never wrote a log
            text = "[balloon] t=  5.0s pos=(1, 2, 3)\n"
            if balloon != "none":
                text += "[balloon] struck by the interceptor at t= 31.2s position=(1, 2, 3)\n"
            if balloon == "knocked":
                text += "[balloon] back on the orbit reference 4.0 s after the strike (largest offset 6.1 m)\n"
            elif balloon == "burst":               # contact mode Burst: no return, the balloon is parked
                text += ("[balloon] balloon burst: struck at t= 31.2s, the simulator parked it at (1, 2, 3); "
                         "no return to the reference, the next flight's reset brings it back\n")
            (flight / "mission" / "balloon.log").write_text(text)
        (flight / "console.log").write_text(
            "[mission 12:00:01] bridge emitted MISSION after simulated AUX4 pulse\n"
            + (f"[mission 12:00:09] {console_outcome}\n" if console_outcome else "") + console_extra)
        with open(flight / "truth.csv", "w", newline="") as f:
            writer = csv.writer(f)
            writer.writerow(TRUTH_HEADER)
            for t, *rest in (samples if samples is not None else straight_pass()):
                writer.writerow([t, t, *rest[0:6], 1.0, 0.0, 0.0, 0.0, *rest[6:12]])
        with open(flight / "events.csv", "w", newline="") as f:
            writer = csv.writer(f)
            writer.writerow(("t_wall", "mission_state"))
            for t, state in events:
                writer.writerow((t, state))
        (flight / "batch.json").write_text(json.dumps(dict(
            scenario=scenario.key, timed_out=timed_out, started=batch.time.mktime(
                (2026, 12, 4, 12, 0, 0, 0, 0, -1)))))
        return flight

    def test_analyze_flight_collects_the_facts_of_a_clean_hit(self):
        with tempfile.TemporaryDirectory() as directory:
            flight = self.make_flight(directory, "acceptance_r1", batch.SCENARIOS["acceptance"])
            f = batch.analyze_flight(flight, batch.SCENARIOS["acceptance"])
        self.assertTrue(f["intercept_attempted"] and f["hit"])
        self.assertEqual((f["outcome"], f["closest_m"], f["rth"], f["error"]), ("hit", 0.58, "returned", None))
        self.assertEqual((f["ground_launch"], f["launch"]), (1, "ground"))
        self.assertAlmostEqual(f["boost_end_s"], 0.271)
        self.assertEqual(f["boost_end_reason"], "latch release")
        self.assertTrue(f["balloon_struck"])
        self.assertAlmostEqual(f["balloon_max_offset_m"], 6.1)
        self.assertFalse(f["balloon_exited"] or f["physics_diverged"] or f["timed_out"])
        self.assertAlmostEqual(f["pass"]["miss_m"], 0.5, places=4)
        self.assertIsNone(batch.flight_problem(f))

    def test_a_strike_the_mission_verdict_missed_is_counted_from_the_truth(self):
        """At 25 m/s the mission loop (15 Hz) samples the range 1.5-1.8 m apart: it can read 1.02 m
        either side of a pass that came within 0.3 m and burst the balloon, and prints "missed
        pass" (2026-12-25). The truth's strike decides; the mission's verdict stays as the outcome."""
        scenario = batch.SCENARIOS["acceptance"]
        verdict = ("missed pass: range reopened to 9.1 m from 1.02 m (visual nan m); ending engagement")
        # the truth of a strike: a free pass onto the target, then the strike response (as in
        # test_strike_response_is_removed_from_the_pass)
        rows = straight_pass(offset_y=0.4, below=0.5, target_speed=0.0)
        cut = next(i for i, r in enumerate(rows) if r[1] >= -1.0)
        struck_rows = [rows[i] for i in range(cut + 1)]
        for k in range(1, 5):
            struck_rows.append((struck_rows[-1][0] + 0.025, -1.0 + 0.25 * k, 0.4 - 0.1 * k, -50.0 - 0.125 * k,
                                10.0, -4.0, -5.0, 0.0, 0.0, -50.5, 0.0, 0.0, 0.0))
        tail = struck_rows[-1]
        for k in range(1, 40):
            struck_rows.append((tail[0] + 0.025 * k, *tail[1:4], 0.0, 0.0, 0.0, *tail[7:10], 0.0, 0.0, 0.0))
        self.assertTrue(batch.pre_strike_pass(struck_rows, 99.0, 105.0)["strike"])
        missed_pass = straight_pass(offset_y=1.5)          # a real miss: no contact, 1.5 m wide of it
        self.assertFalse(batch.pre_strike_pass(missed_pass, 99.0, 105.0)["strike"])
        with tempfile.TemporaryDirectory() as directory:
            common = dict(outcome="opening_range", closest=1.02, console_outcome=verdict, events=((99.0, 0), (100.0, 1), (105.0, 0)))
            struck = batch.analyze_flight(self.make_flight(
                directory, "acceptance_r1", scenario, balloon="burst", samples=struck_rows, **common), scenario)
            struck_no_burst_line = batch.analyze_flight(self.make_flight(
                directory, "acceptance_r2", scenario, balloon="none", samples=struck_rows, **common), scenario)
            real_miss = batch.analyze_flight(self.make_flight(
                directory, "acceptance_r3", scenario, balloon="none", samples=missed_pass, **common), scenario)
            burst_record_only = batch.analyze_flight(self.make_flight(
                directory, "acceptance_r4", scenario, balloon="burst", samples=missed_pass, **common), scenario)
            verdict_hit = batch.analyze_flight(self.make_flight(
                directory, "acceptance_r5", scenario, samples=struck_rows, outcome="hit", closest=1.02,
                balloon="none", events=((99.0, 0), (100.0, 1), (105.0, 0))), scenario)
        self.assertTrue(struck["hit"])
        self.assertEqual((struck["outcome"], struck["hit_evidence"]), ("opening_range", "truth closest approach"))
        self.assertLess(struck["closest_m"], 0.2)          # the truth's closest approach replaces the sampled 1.02
        self.assertEqual(batch.flight_label(struck), "命中(任务脚本记为脱靶(距离重新拉开))")
        self.assertTrue(struck_no_burst_line["hit"])        # the truth alone is enough
        self.assertEqual(struck_no_burst_line["hit_evidence"], "truth closest approach")
        self.assertFalse(real_miss["hit"])                  # a real miss stays one
        self.assertNotIn("hit_evidence", real_miss)
        self.assertEqual((real_miss["closest_m"], batch.flight_label(real_miss)), (1.02, "脱靶(距离重新拉开)"))
        self.assertTrue(burst_record_only["hit"])           # the engine's burst record alone is a strike
        self.assertEqual(burst_record_only["hit_evidence"], "balloon burst")
        self.assertEqual(verdict_hit["closest_m"], 1.02)   # a verdict the mission got right is not re-read
        self.assertNotIn("hit_evidence", verdict_hit)
        self.assertEqual(batch.flight_label(verdict_hit), "命中")

    def test_burst_note(self):
        """Contact mode "Burst" (2026-12-08): the balloon script reports the burst instead of a return to
        the reference; the flight is a normal completion either way."""
        scenario = batch.SCENARIOS["acceptance"]
        meta = dict(scenarios=["acceptance"], repeats=1,
                    started=batch.time.mktime((2026, 12, 8, 16, 0, 0, 0, 0, -1)), duration_s=140, config="c",
                    host="h", rpc_port=1, out="/tmp/x", events=False)
        with tempfile.TemporaryDirectory() as directory:
            f = batch.analyze_flight(self.make_flight(directory, "acceptance_r1", scenario, balloon="burst"), scenario)
            g = batch.analyze_flight(self.make_flight(directory, "acceptance_r2", scenario), scenario)
            results, text = batch.summarize(meta, [f, g], batch.Criteria())
        self.assertTrue(f["balloon_struck"] and f["balloon_burst"])
        self.assertIsNone(f["balloon_max_offset_m"])
        self.assertIsNone(batch.flight_problem(f))
        self.assertTrue(g["balloon_struck"] and not g["balloon_burst"])
        self.assertEqual(text.count("气球被撞破"), 1)
        self.assertEqual(text.count("气球被撞离轨道 6.1 m,4.0 s 飞回参考"), 1)   # the ordinary flight keeps its notes
        self.assertEqual(text.count("有碰撞"), 1)        # the burst flight, by its burst line
        self.assertNotIn("None", text)
        # The burst comes from the engine's contact, so the flight counts as a strike although
        # Burst takes only about 2 m/s (less than the truth rule's 3 m/s drop: a free pass here).
        self.assertFalse(f["pass"]["strike"])
        self.assertIn("有碰撞", text)

    def test_the_burst_note_wins_over_an_earlier_near_miss(self):
        """Burst mode, a pass within the strike radius that touched nothing (the script flies on and may
        log a return to the reference), then the real burst: the flight ended in a burst."""
        scenario = batch.SCENARIOS["acceptance"]
        meta = dict(scenarios=["acceptance"], repeats=1,
                    started=batch.time.mktime((2026, 12, 9, 16, 0, 0, 0, 0, -1)), duration_s=140, config="c",
                    host="h", rpc_port=1, out="/tmp/x", events=False)
        with tempfile.TemporaryDirectory() as directory:
            flight = self.make_flight(directory, "acceptance_r1", scenario, balloon="burst")
            (flight / "mission" / "balloon.log").write_text(
                "[balloon] t=  5.0s pos=(1, 2, 3)\n"
                "[balloon] struck by the interceptor at t= 30.0s position=(1, 2, 3)\n"
                "[balloon] back on the orbit reference 4.0 s after the strike (largest offset 6.1 m)\n"
                "[balloon] struck by the interceptor at t= 31.2s position=(1, 2, 3)\n"
                "[balloon] balloon burst: struck at t= 31.2s, the simulator parked it at (1, 2, 3); "
                "no return to the reference, the next flight's reset brings it back\n")
            f = batch.analyze_flight(flight, scenario)
            results, text = batch.summarize(meta, [f], batch.Criteria())
        self.assertTrue(f["balloon_burst"] and f["balloon_max_offset_m"])
        self.assertIn("气球被撞破", text)
        self.assertNotIn("飞回参考", text)

    def test_launch_verdicts(self):
        launcher, hover = batch.SCENARIOS["acceptance"], batch.SCENARIOS["hover"]
        self.assertEqual(batch.launch_verdict(launcher, 1, "latch release"), "ground")
        self.assertEqual(batch.launch_verdict(launcher, 0, None), "no_verdict")
        self.assertEqual(batch.launch_verdict(launcher, 1, "timeout"), "boost_timeout")
        self.assertEqual(batch.launch_verdict(launcher, 1, "fallback speed exit"), "boost_fallback_speed_exit")
        self.assertEqual(batch.launch_verdict(launcher, 1, None), "boost_unended")
        self.assertEqual(batch.launch_verdict(launcher, None, None), "unknown")
        self.assertEqual(batch.launch_verdict(hover, 0, None), "airborne")
        self.assertEqual(batch.launch_verdict(hover, 1, "latch release"), "unexpected_boost")
        with tempfile.TemporaryDirectory() as directory:
            f = batch.analyze_flight(
                self.make_flight(directory, "hover_r1", hover, ground_launch=0, balloon="none"), hover)
            self.assertEqual(f["launch"], "airborne")
            self.assertFalse(f["balloon_struck"])
            self.assertIsNone(f["balloon_max_offset_m"])
            g = batch.analyze_flight(
                self.make_flight(directory, "fast_r1", batch.SCENARIOS["fast"], ground_launch=0,
                                 boost=None, balloon=None), batch.SCENARIOS["fast"])
            self.assertEqual((g["launch"], g["ground_launch"], g["balloon_struck"]), ("no_verdict", 0, None))

    def test_handover_must_fly_the_standing_start_laws_at_a_fixed_orbit_phase(self):
        """A hover handover is judged on the node's from-rest verdict (an old binary, or the switch
        off, silently flies the former airborne law), and the scenario hands over at one orbit
        phase so flights are comparable."""
        hover = batch.SCENARIOS["hover"]
        opts = SimpleNamespace(config=Path("profile.yaml"), extra=[], host="127.0.0.1", rpc_port=41451)
        argv = batch.mission_command(hover, 1, "/tmp/b", opts)
        self.assertEqual(argv[argv.index("--handover-phase") + 1], "0")
        self.assertEqual(batch.launch_verdict(hover, 0, None, 1), "airborne")
        self.assertEqual(batch.launch_verdict(hover, 0, None), "airborne")       # no log read: not judged
        self.assertEqual(batch.launch_verdict(hover, 0, None, 0), "no_standing_start")
        with tempfile.TemporaryDirectory() as directory:
            flight = self.make_flight(directory, "hover_r1", hover, ground_launch=0, balloon="none",
                                      standing_start=0)
            f = batch.analyze_flight(flight, hover)
            self.assertEqual((f["launch"], f["standing_start"]), ("no_standing_start", 0))
            verdict = {c: (ok, d) for c, ok, d in batch.judge(hover, batch.scenario_stats([f]), batch.Criteria())}
            self.assertEqual(verdict["launch"], (False, "交接没有按静止起步导引 1 架"))
            self.assertFalse(batch.judge(hover, batch.scenario_stats([f]), batch.Criteria())[0][1])
            # the phase the mission script handed over at is kept and shown
            report = {"phases": {"intercept": {"outcome": "hit", "closest_distance_m": 0.7, "duration_s": 8.5},
                                 "rth": {"outcome": "returned"},
                                 "hover_handover": {"phase_requested_deg": 0.0, "phase_at_handover_deg": 1.4,
                                                    "phase_at_mission_deg": 8.3, "bearing_at_mission_deg": -1.2,
                                                    "hover_s": 9.5}},
                      "error": None, "passed": True}
            g = batch.analyze_flight(self.make_flight(directory, "hover_r2", hover, ground_launch=0,
                                                      balloon="none", report=report), hover)
            self.assertEqual((g["launch"], g["handover_phase_deg"], g["handover_phase_asked_deg"],
                              g["handover_bearing_deg"]), ("airborne", 8.3, 0.0, -1.2))
            meta = dict(scenarios=["hover"], repeats=2, started=1796381000.0, duration_s=100, config="c",
                        host="h", rpc_port=1, out="/tmp/x", events=True)
            # a mission that died between the hold and the acknowledgement leaves only the hold's
            # figures: they are used, and the flight is what it is
            held = batch.analyze_flight(self.make_flight(directory, "hover_r3", hover, ground_launch=0, balloon="none",
                                                         report={"phases": {"intercept": {"outcome": "hit", "closest_distance_m": 0.7, "duration_s": 8.5},
                                                                            "rth": {"outcome": "failed", "error": "no acknowledgement"},
                                                                            "hover_handover": {"phase_at_handover_deg": -2.0, "bearing_at_trigger_deg": 1.0}},
                                                                  "error": "no acknowledgement", "passed": False}), hover)
            self.assertEqual((held["handover_phase_deg"], held["handover_bearing_deg"]), (-2.0, 1.0))
            text = batch.summarize(meta, [g], batch.Criteria())[1]
            self.assertIn("MISSION 时刻气球轨道相位 8°(要求 0°)", text)   # at MISSION, not at the end of the hold
            self.assertIn("悬停交接固定在气球轨道相位 0° 交接", text)
            self.assertIn("气球偏离机头 -1.2°", text)
            self.assertNotIn("MISSION 时刻气球轨道相位", batch.summarize(meta, [f], batch.Criteria())[1])

    def test_airborne_takeoff_point_is_checked_against_the_profile(self):
        with tempfile.TemporaryDirectory() as directory:
            profile = Path(directory) / "profile.yaml"
            profile.write_text("launch_x: -255.0\nlaunch_y: -2.0\nlauncher: true\n")
            hover = batch.SCENARIOS["hover"]
            flight = self.make_flight(directory, "hover_r1", hover, ground_launch=0, balloon="none")
            report = {"phases": {"intercept": {"outcome": "hit", "closest_distance_m": 0.7, "duration_s": 8.5},
                                 "rth": {"outcome": "returned"}}, "error": None, "passed": True,
                      "origin_ned_m": [-254.9, -2.1, -1.4]}
            (flight / "mission" / "report.json").write_text(json.dumps(report))
            f = batch.analyze_flight(flight, hover, profile)
            self.assertEqual(f["origin"], [-254.9, -2.1, -1.4])
            self.assertLess(f["takeoff_offset_m"], 0.2)
            self.assertIsNone(batch.flight_problem(f))
            report["origin_ned_m"] = [-251.29, -0.14, -1.65]          # placed 4.1 m away by the simulator
            (flight / "mission" / "report.json").write_text(json.dumps(report))
            f = batch.analyze_flight(flight, hover, profile)
            self.assertAlmostEqual(f["takeoff_offset_m"], math.hypot(3.71, 1.86), places=2)
            self.assertEqual(batch.flight_problem(f), "took off 4.2 m from the configured point (-251.3, -0.1)")
            self.assertIn("起飞点偏离配置 4.2 m", batch.summarize(
                dict(scenarios=["hover"], repeats=1, started=0, duration_s=1, config="c", host="h",
                     rpc_port=1, out="/tmp/x", events=True), [f], batch.Criteria())[1])
            # a launcher scenario has no configured point, and neither has a profile without one
            self.assertIsNone(batch.analyze_flight(flight, batch.SCENARIOS["fast"], profile)["takeoff_offset_m"])
            profile.write_text("launcher: true\n")
            self.assertIsNone(batch.analyze_flight(flight, hover, profile)["takeoff_offset_m"])
            self.assertEqual(batch.configured_takeoff(Path(directory) / "none.yaml"), None)

    def test_engagement_that_ended_in_the_tumble_is_counted_as_attempted(self):
        # The interceptor struck the balloon and tumbled: the mission raised "safety envelope
        # exceeded" before writing its intercept phase; only its own minimum distance is left.
        hover = batch.SCENARIOS["hover"]
        with tempfile.TemporaryDirectory() as directory:
            flight = self.make_flight(directory, "hover_r3", hover, ground_launch=0, console_outcome=None)
            (flight / "mission" / "report.json").write_text(json.dumps({
                "phases": {"rth": {"outcome": "returned"}},
                "error": "safety envelope exceeded: horiz=93 m height=50 m attitude=(-124.7, -12.7)",
                "passed": False, "stage_reached": "rth", "min_distance": 1.117,
                "origin_ned_m": [-255.0, -2.0, -1.43]}))
            f = batch.analyze_flight(flight, batch.SCENARIOS["hover"], Path(directory) / "none.yaml")
            self.assertTrue(f["intercept_attempted"])
            self.assertEqual((f["outcome"], f["hit"], f["closest_m"]), ("envelope_exceeded", False, 1.117))
            self.assertEqual(batch.flight_label(f), "姿态超出安全包络")
            self.assertIsNotNone(f["pass"])                      # the truth still has the pass
            self.assertTrue(batch.flight_problem(f).startswith("safety envelope exceeded"))
            self.assertIn(f["run"], batch.scenario_stats([f])["problems"])
            self.assertTrue(judged(batch.SCENARIOS["hover"], [f])["rth"][0])   # the return itself was flown
            self.assertFalse(judged(batch.SCENARIOS["hover"], [f])["integrity"][0])
            self.assertEqual(judged(batch.SCENARIOS["hover"], [f])["hit_rate"], (False, "0/1 = 0%(要求 ≥ 100%)"))
            # no MISSION at all: nothing was attempted, the error is reported
            (flight / "mission" / "report.json").write_text(json.dumps({
                "phases": {}, "error": "tracker never locked", "passed": False, "min_distance": None}))
            f = batch.analyze_flight(flight, batch.SCENARIOS["hover"], Path(directory) / "none.yaml")
            self.assertFalse(f["intercept_attempted"])
            self.assertIsNone(f["outcome"])
            self.assertIsNone(f["hit"])
            self.assertEqual(batch.flight_problem(f), "tracker never locked")

    def test_analyze_flight_survives_missing_artifacts(self):
        with tempfile.TemporaryDirectory() as directory:
            flight = Path(directory) / "user_r1"
            flight.mkdir()
            (flight / "console.log").write_text("[mission 12:00:05] FAIL: tracker never locked\n")
            f = batch.analyze_flight(flight, batch.SCENARIOS["user"])
        self.assertFalse(f["intercept_attempted"] or f["hit"])
        self.assertTrue(f["missing_report"])
        self.assertIsNone(f["ground_launch"])
        self.assertEqual(f["launch"], "not_flown")                # nothing was flown: no verdict
        self.assertIsNone(f["pass"])
        self.assertIsNone(f["physics_diverged"])
        self.assertTrue(batch.flight_problem(f))

    def test_analyze_flight_flags_a_diverged_simulator_and_a_dead_balloon(self):
        rows = straight_pass() + [(110.0, 0.0, 0.0, -50.0, 1.0e7, -2.0e6, 3.0e6, 0.0, 0.0, -50.5, 0.0, 0.0, 0.0)]
        self.assertTrue(batch.physics_diverged(rows))
        self.assertFalse(batch.physics_diverged(straight_pass()))
        self.assertTrue(batch.physics_diverged([(1.0, float("nan")) + (0.0,) * 11]))
        with tempfile.TemporaryDirectory() as directory:
            flight = self.make_flight(directory, "user_r1", batch.SCENARIOS["user"], samples=rows, rth="failed",
                                      error="Retry connection over the limit",
                                      console_extra="[mission 12:00:40] balloon script has exited (code 1); no longer supervised during rth\n")
            f = batch.analyze_flight(flight, batch.SCENARIOS["user"])
        self.assertTrue(f["physics_diverged"] and f["balloon_exited"])
        self.assertEqual(f["rth"], "failed")
        self.assertEqual(batch.flight_problem(f), "simulator physics diverged")

    def test_a_divergence_left_over_from_the_previous_flight_is_not_this_flight_s(self):
        """The recorder starts before the mission script resets the simulator. After a flight blew
        the simulator up, the next flight's first truth samples are still at 1e8 m until that
        reset; they are not the next flight's divergence (2026-12-07: two handover flights were
        flagged for the flight before them and failed the scenario)."""
        origin = [-255.0, -2.0, -1.4]

        def flat(t, pos, vel):                                  # a truth row: the target parked 50 m up
            return (t, *pos, *vel, 0.0, 0.0, -50.0, 0.0, 0.0, 0.0)
        stale = [flat(t, (4.4e8, -2.6e8, -3.9e8), (1.4e5, -8.4e4, -1.26e5)) for t in (98.0, 98.5, 99.0)]
        placed = [flat(99.5, tuple(origin), (0.0, 0.0, 0.0))]   # reset: the craft on its takeoff point
        blow = [flat(103.0, (10.0, 0.0, -50.0), (1.0e7, -2.0e6, 3.0e6))]
        with tempfile.TemporaryDirectory() as directory:
            flight = self.make_flight(directory, "hover_r1", batch.SCENARIOS["hover"], ground_launch=0, balloon="none",
                                      samples=stale + placed + straight_pass(start=100.0, end=105.0),
                                      report={"phases": {"intercept": {"outcome": "hit", "closest_distance_m": 0.5, "duration_s": 7.3},
                                                         "rth": {"outcome": "returned"}},
                                              "origin_ned_m": origin, "error": None, "passed": True})
            (flight / "batch.json").write_text(json.dumps(dict(started=98.3)))
            f = batch.analyze_flight(flight, batch.SCENARIOS["hover"])
            self.assertFalse(f["physics_diverged"])
            self.assertIsNone(batch.flight_problem(f))
            # ...while a blow-up of this flight's own, after it started, still is one
            g = batch.analyze_flight(self.make_flight(directory, "hover_r2", batch.SCENARIOS["hover"], ground_launch=0, balloon="none",
                                                      samples=stale + placed + straight_pass(start=100.0, end=105.0) + blow,
                                                      report={"phases": {"intercept": {"outcome": "hit", "closest_distance_m": 0.5, "duration_s": 7.3},
                                                                         "rth": {"outcome": "failed", "error": "x"}},
                                                              "origin_ned_m": origin, "error": "x", "passed": False}),
                                    batch.SCENARIOS["hover"])
            self.assertTrue(g["physics_diverged"])
        # without a takeoff point the flight starts 3 s after the mission script was launched
        rows = stale + placed + straight_pass(start=100.0, end=105.0)
        self.assertFalse(batch.physics_diverged(rows, batch.flight_start(rows, None, 99.0)))
        self.assertTrue(batch.physics_diverged(rows, batch.flight_start(rows, None, None)))
        self.assertEqual(batch.flight_start(rows, origin, None), 99.5)
        # ...and when the launch time lies outside the record, the whole record is judged
        self.assertIsNone(batch.flight_start(rows, None, 1.7e9))

    def test_judge_passes_a_clean_scenario_and_names_what_fails(self):
        acceptance = batch.SCENARIOS["acceptance"]
        flights = [dict(intercept_attempted=True, hit=True, outcome="hit", closest_m=0.55, duration_s=7.3,
                        rth="returned", rth_error=None, error=None, mission_passed=True, timed_out=False,
                        missing_report=False, ground_launch=1, boost_end_s=0.27, boost_end_reason="latch release",
                        balloon_struck=False, balloon_max_offset_m=None, balloon_exited=False, leftovers=[],
                        launch="ground", truth_samples=900, takeoff_offset_m=None,
                        **{"pass": dict(strike=True, closest_m=0.55, miss_m=0.1 + 0.1 * i,
                                        up_m=-0.02, cross_m=0.03, t_closest=1.0)},
                        physics_diverged=False, run=f"acceptance_r{i + 1}", scenario="acceptance")
                   for i in range(3)]
        verdicts = judged(acceptance, flights)
        self.assertEqual({k: v[0] for k, v in verdicts.items()},
                         {"launch": True, "hit_rate": True, "miss": True, "rth": True})
        self.assertEqual(verdicts["launch"], (True, "地面发射(有效) 3 架"))
        self.assertIn("3/3 = 100%", verdicts["hit_rate"][1])

        void = dict(flights[0], ground_launch=0, boost_end_reason=None, boost_end_s=None, launch="no_verdict")
        verdicts = judged(acceptance, [flights[1], void])
        self.assertEqual(verdicts["launch"], (False, "地面发射(有效) 1 架, 没有地面发射判定(无助推) 1 架"))
        self.assertTrue(verdicts["hit_rate"][0])                 # the void flight still hit

        loose = dict(flights[0], **{"pass": dict(flights[0]["pass"], miss_m=1.4)})
        verdicts = judged(acceptance, [loose, flights[1]])
        self.assertFalse(verdicts["miss"][0])
        self.assertTrue(verdicts["miss"][1].startswith("撞前脱靶中位 0.80 m、最大 1.40 m"))

        lost = dict(flights[0], hit=False, outcome="opening_range", **{"pass": None})
        verdicts = judged(acceptance, [lost, flights[1]])
        self.assertFalse(verdicts["hit_rate"][0])
        self.assertEqual(verdicts["hit_rate"][1], "1/2 = 50%(要求 ≥ 100%)")
        self.assertTrue(judged(acceptance, [lost, flights[1]], batch.Criteria(min_hit_rate=0.5))["hit_rate"][0])

        failed = dict(flights[0], rth="failed", rth_error="disarmed before home landing", error="disarmed before home landing")
        verdicts = judged(acceptance, [failed])
        self.assertEqual({k: v[0] for k, v in verdicts.items() if k in ("rth", "integrity")},
                         {"rth": False, "integrity": False})

        nothing = judged(acceptance, [])
        self.assertEqual(nothing["flights"][0], None)

        hover = batch.SCENARIOS["hover"]
        handed = dict(flights[0], scenario="hover", ground_launch=0, launch="airborne", boost_end_s=None, boost_end_reason=None)
        verdicts = judged(hover, [handed])
        self.assertEqual(verdicts["launch"], (True, "静止起步交接 1 架"))
        verdicts = judged(hover, [dict(handed, launch="unexpected_boost")])
        self.assertEqual(verdicts["launch"], (False, "出现了助推 1 架"))
        # a flight that stopped before MISSION is not judged on its launch phase, and must not
        # pass the airborne handover by merely lacking a ground launch
        idle = {**flights[0], "scenario": "hover", "run": "hover_r2", "intercept_attempted": False, "hit": None,
                "outcome": None, "closest_m": None, "pass": None, "ground_launch": 0, "boost_end_s": None,
                "boost_end_reason": None, "launch": "not_flown", "error": "tracker never locked"}
        self.assertEqual(batch.flight_problem(dict(idle, error=None)), "no intercept phase")   # still a problem
        verdicts = judged(hover, [idle])
        self.assertEqual(verdicts["launch"], (None, "没有进入拦截的架次,无法判断发射段"))
        self.assertEqual(verdicts["hit_rate"], (None, "没有进入拦截"))
        self.assertEqual(batch.flight_label(idle), "没有拦截")
        # with a flight that did engage, the launch phase is judged on that one only
        verdicts = judged(hover, [handed, idle])
        self.assertEqual(verdicts["launch"], (True, "静止起步交接 1 架"))
        self.assertEqual(verdicts["hit_rate"], (True, "1/1 = 100%(要求 ≥ 100%)"))   # over engaged flights only
        self.assertEqual(verdicts["integrity"][0], False)                           # the idle flight is a problem

    def test_degraded_landing_is_not_a_return_home(self):
        def flight(rth):
            return dict(scenario="fast", run="fast_r1", intercept_attempted=True, hit=True, outcome="hit",
                        closest_m=0.6, duration_s=7.3, rth=rth, rth_error=None, error=None, failure=None,
                        rth_inhibited=False, mission_passed=False, timed_out=False, missing_report=False,
                        ground_launch=1, boost_end_s=0.27, boost_end_reason="latch release",
                        balloon_struck=False, balloon_max_offset_m=None, balloon_exited=False, leftovers=[],
                        launch="ground", truth_samples=900, origin=None, takeoff_offset_m=None,
                        physics_diverged=False,
                        **{"pass": dict(strike=True, closest_m=0.6, miss_m=0.2, up_m=0.0, cross_m=0.0, t_closest=1.0)})
        landed_elsewhere = dict(flight("degraded-landed"), error="RTH controller lost")
        verdicts = judged(batch.SCENARIOS["fast"], [flight("returned"), landed_elsewhere])
        self.assertEqual(verdicts["rth"], (False, "1/2 返回"))
        self.assertIn("fast_r1", batch.scenario_stats([landed_elsewhere])["problems"])
        self.assertEqual(batch.RTH_LABELS["degraded-landed"], "降级降落(未返航)")
        # a craft that never left the pad is no return attempt at all
        self.assertEqual(batch.scenario_stats([dict(flight("not-launched-home"), intercept_attempted=False,
                                                    hit=None, launch="not_flown")])["rth_attempted"], 0)

    def test_scenario_without_flights_and_timeout_without_report(self):
        base = dict(scenario="hover", run="hover_r1", intercept_attempted=True, hit=True, outcome="hit",
                    closest_m=0.6, duration_s=8.4, rth="returned", rth_error=None, error=None, failure=None,
                    rth_inhibited=False, mission_passed=True, timed_out=False, missing_report=False,
                    ground_launch=0, boost_end_s=None, boost_end_reason=None, balloon_struck=False,
                    balloon_max_offset_m=None, balloon_exited=False, leftovers=[], launch="airborne",
                    truth_samples=900, origin=None, takeoff_offset_m=None, physics_diverged=False,
                    **{"pass": dict(strike=True, closest_m=0.6, miss_m=0.2, up_m=0.0, cross_m=0.0, t_closest=1.0)})
        meta = dict(scenarios=["hover", "fast", "latch"], repeats=1, started=1796381000.0, duration_s=100,
                    config="c", host="h", rpc_port=1, out="/tmp/x", events=True)
        results, text = batch.summarize(meta, [base], batch.Criteria())       # two scenarios: nothing flown
        self.assertEqual(batch.exit_code(results), 2)
        self.assertIn("无法判定(缺少数据):快速无锁(架次: 没有飞);卡扣(架次: 没有飞)", text)
        self.assertFalse(results["complete"])
        # a mission killed at --timeout writes no report: the summary must say "timed out"
        with tempfile.TemporaryDirectory() as directory:
            flight_dir = Path(directory) / "hover_r1"
            flight_dir.mkdir()
            (flight_dir / "console.log").write_text("[mission 12:00:30] RTH t+ 40.1s home 12.0 m\n")
            (flight_dir / "batch.json").write_text(json.dumps(dict(timed_out=True, started=0.0)))
            f = batch.analyze_flight(flight_dir, batch.SCENARIOS["hover"], Path(directory) / "none.yaml")
            self.assertEqual(batch.flight_problem(f), "mission script timed out")
        # no report, but the console has the outcome: it counts
            (flight_dir / "batch.json").write_text(json.dumps(dict(timed_out=False, started=0.0)))
            (flight_dir / "console.log").write_text(
                "[mission 12:00:01] bridge emitted MISSION after simulated AUX4 pulse\n"
                "[mission 12:00:09] missed pass: range reopened to 9.8 m from 1.13 m (visual nan m); ending engagement\n")
            f = batch.analyze_flight(flight_dir, batch.SCENARIOS["hover"], Path(directory) / "none.yaml")
            self.assertEqual((f["outcome"], f["hit"], f["closest_m"]), ("opening_range", False, 1.13))
            self.assertEqual(f["launch"], "unknown")               # no interceptor.log: no launch verdict

    def test_summary_names_passed_and_failed_scenarios_with_their_numbers(self):
        def flight(scenario, **overrides):
            base = dict(scenario=scenario, run=f"{scenario}_r1", intercept_attempted=True, hit=True, outcome="hit",
                        closest_m=0.6, duration_s=7.3, rth="returned", rth_error=None, error=None, mission_passed=True,
                        timed_out=False, missing_report=False, ground_launch=1, boost_end_s=0.27,
                        boost_end_reason="latch release", balloon_struck=False, balloon_max_offset_m=None,
                        balloon_exited=False, leftovers=[], launch="ground", truth_samples=900, physics_diverged=False, takeoff_offset_m=None,
                        **{"pass": dict(strike=True, closest_m=0.6, miss_m=0.12, up_m=-0.03, cross_m=0.02,
                                        t_closest=1.0)})
            base.update(overrides)
            return base
        flights = [flight("acceptance"), flight("latch"), flight("fast"), flight("user"),
                   flight("hover", ground_launch=0, launch="airborne", boost_end_s=None, boost_end_reason=None),
                   flight("user", run="user_r2", hit=False, outcome="opening_range", closest_m=1.3,
                          **{"pass": dict(strike=False, closest_m=1.3, miss_m=1.25, up_m=-0.4, cross_m=1.1,
                                          t_closest=1.0)})]
        meta = dict(scenarios=["acceptance", "latch", "fast", "user", "hover"], repeats=1,
                    started=batch.time.mktime((2026, 12, 4, 18, 30, 0, 0, 0, -1)),
                    duration_s=95, config="profile.yaml", host="127.0.0.1", rpc_port=41451, out="/tmp/b", events=True)
        results, text = batch.summarize(meta, flights, batch.Criteria())
        self.assertEqual(batch.exit_code(results), 1)
        self.assertTrue(results["scenarios"]["acceptance"]["passed"])
        self.assertFalse(results["scenarios"]["user"]["passed"])
        failed = {v["criterion"] for v in results["scenarios"]["user"]["verdicts"] if v["ok"] is False}
        self.assertEqual(failed, {"hit_rate", "miss"})
        self.assertEqual(batch.problem_label("took off 4.2 m from the configured point (-251.3, -0.1)"),
                         "起飞点偏离配置(4.2 m from the configured point (-251.3, -0.1))")
        self.assertEqual(batch.problem_label("safety envelope exceeded: horiz=93 m"),
                         "任务报错(safety envelope exceeded: horiz=93 m)")
        self.assertEqual(batch.problem_label("balloon script exited"), "气球脚本退出")
        for expected in ("# 拦截场景自动测试(2026-12-04 18:30)", "1 个场景未通过:**用户场景**(命中率: 1/2 = 50%(要求 ≥ 100%),撞前脱靶:",
                         "通过:验收(", "悬停交接", "| 用户场景 `user` | 2 | 1/2 | 0.69 / 1.25 m |",
                         "| user_r2 | 脱靶(距离重新拉开) | 1.30 m | 1.25 m |", "没有不能算作正常完成的架次。"):
            self.assertIn(expected, text)
        self.assertNotIn("None", text)

    def test_summary_of_an_uneventful_batch_says_so_and_handles_missing_data(self):
        flights = [dict(scenario="fast", run="fast_r1", intercept_attempted=True, hit=True, outcome="hit",
                        closest_m=0.6, duration_s=None, rth="returned", rth_error=None, error=None, mission_passed=True,
                        timed_out=False, missing_report=False, ground_launch=1, boost_end_s=0.27,
                        boost_end_reason="latch release", balloon_struck=True, balloon_max_offset_m=2.9,
                        balloon_exited=False, leftovers=[], launch="ground", truth_samples=0,
                        physics_diverged=None, **{"pass": None})]
        meta = dict(scenarios=["fast"], repeats=1, started=batch.time.mktime((2026, 12, 4, 18, 0, 0, 0, 0, -1)),
                    duration_s=140, config="c", host="h", rpc_port=1, out="/tmp/x", events=False)
        results, text = batch.summarize(meta, flights, batch.Criteria())
        self.assertEqual(batch.exit_code(results), 2)             # the miss could not be judged
        for expected in ("无法判定", "没有可用的真值", "没有不能算作正常完成的架次", "气球被撞离轨道 2.9 m", "2026-12-04 18:00"):
            self.assertIn(expected, text)

    def test_truth_and_event_readers_tolerate_broken_files(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "truth.csv"
            self.assertEqual(batch.read_truth(path), [])
            path.write_text("a,b\n1,2\n" + "1," + ",".join(["0"] * 17) + "\nnot,numbers\n")
            self.assertEqual(len(batch.read_truth(path)), 1)
            self.assertEqual(batch.read_mission_events(Path(directory) / "none.csv"), [])
            path = Path(directory) / "events.csv"
            path.write_text("t_wall,mission_state\n10,0\n10.5,1\nx,y\n")
            self.assertEqual(batch.read_mission_events(path), [(10.0, False), (10.5, True)])

    def test_mission_processes_are_recognised_by_what_they_are_not_by_mention(self):
        child = batch.mission_child
        self.assertEqual(child(["/usr/bin/python3", "/x/src/test/sitl/airsim_intercept_mission.py", "--config", "p"]),
                         "airsim_intercept_mission.py")
        self.assertEqual(child(["python3", "/x/airsim_balloon_target.py", "--host", "127.0.0.1"]), "airsim_balloon_target.py")
        self.assertEqual(child(["/x/obj/main/betaflight_SITL.elf"]), "betaflight_SITL.elf")
        self.assertEqual(child(["/opt/ros/jazzy/bin/ros2", "launch", "apm_bridge", "sitl.launch.py"]), "ros2 launch apm_bridge")
        self.assertEqual(child(["/usr/bin/python3", "/opt/ros/jazzy/bin/ros2", "launch", "drone_interceptor",
                                "launch_interceptor.py"]), "ros2 launch drone_interceptor")
        self.assertEqual(child(["/ws/install/apm_bridge/lib/apm_bridge/custom_link_bridge_node", "--ros-args", "-r",
                                "__node:=custom_link_bridge"]), "custom_link_bridge_node")
        self.assertEqual(child(["/ws/install/airsim_tracker/lib/airsim_tracker/airsim_tracker_node"]), "airsim_tracker_node")
        self.assertEqual(child(["/ws/install/drone_interceptor/lib/drone_interceptor/interceptor_node"]),
                         "interceptor_node")
        # the interceptor's binary name until 2026-12-28: a stale one of an earlier batch, or of a
        # workspace not yet renamed, is still recognised
        self.assertEqual(child(["/ws/install/drone_interceptor/lib/drone_interceptor/interceptor_node_relative_imm_ukf"]),
                         "interceptor_node_relative_imm_ukf")
        # anything that merely mentions these names is not a mission process
        for argv in (["/bin/bash", "-c", "ps -eo cmd | grep -E 'apm_bridge|betaflight_SITL'"],
                     ["claude", "--add-dir=/ws/src/apm_bridge", "--add-dir=/ws/src/drone_interceptor"],
                     ["vim", "src/test/sitl/airsim_intercept_mission.py"],
                     ["/usr/bin/python3", "-c", "print('betaflight_SITL.elf')"],
                     ["/usr/bin/python3", "/opt/ros/jazzy/bin/ros2", "topic", "list"],
                     ["/opt/ros/jazzy/bin/ros2", "launch", "some_other_pkg", "x.launch.py"],
                     ["/opt/ros/jazzy/bin/ros2", "launch", "apm_bridge_extra", "x.launch.py"],
                     ["/usr/bin/python3", "/x/airsim_intercept_mission_unittest.py"],
                     ["/x/betaflight_SITL.elf.bak"], [], ["ros2"], ["/ws/custom_link_bridge_node_helper"],
                     ["/ws/interceptor_node_helper"],                       # the binary name is matched exactly
                     ["/usr/bin/python3", "/x/tools/airsim_balloon_target.py.bak"],
                     ["python3", "/tmp/airsim_intercept_mission.py_backup"]):
            self.assertIsNone(child(argv), argv)
        self.assertTrue(batch.running(batch.os.getpid()))
        self.assertFalse(batch.running(2 ** 22 + 7))            # beyond pid_max: cannot exist
        self.assertEqual([name for pid, name in batch.mission_processes() if pid == batch.os.getpid()], [])
        self.assertIsInstance(batch.process_argv(batch.os.getpid()), list)
        self.assertEqual(batch.mission_processes(since=time.time() + 3600), [])   # nothing started in the future
        # a child that has exited but is not reaped yet is not running
        child = subprocess.Popen([sys.executable, "-c", "pass"])
        deadline = time.monotonic() + 5
        while batch.running(child.pid) and time.monotonic() < deadline:
            time.sleep(0.02)
        self.assertFalse(batch.running(child.pid))
        child.wait()

    def fake_airsim(self, fail=False, distinct=False):
        """A stand-in for the cosysairsim module: scripted RPC answers, no simulator. With
        `distinct`, the craft and the target answer different numbers."""
        state = {"confirm": 0, "rpc": 0}

        class Vector:
            def __init__(self):
                self.x_val = self.y_val = self.z_val = self.w_val = 1.0

        class Object:
            def __init__(self):
                self.linear_velocity = self.orientation = self.position = Vector()

        class MultirotorClient:
            def __init__(self, ip=None, port=41451, timeout_value=5):
                self.timeout_value = timeout_value

            def confirmConnection(self):
                state["confirm"] += 1

            def getMultirotorState(self, vehicle_name=None):
                state["rpc"] += 1
                return Object()

            def simGetGroundTruthKinematics(self, vehicle_name=None):
                state["rpc"] += 1
                if fail:
                    raise RuntimeError("Request timed out")
                state_value = Object()
                if distinct:
                    value = 2.0 if vehicle_name == "Copter" else 9.0
                    state_value.linear_velocity.x_val = state_value.linear_velocity.y_val = state_value.linear_velocity.z_val = value
                return state_value

            def simGetObjectPose(self, name):
                state["rpc"] += 1
                pose = Object()
                if distinct:
                    value = 1.0 if name == "Copter" else 7.0
                    pose.position.x_val = pose.position.y_val = pose.position.z_val = value
                return pose

        module = types.ModuleType("cosysairsim")
        module.MultirotorClient, module.state = MultirotorClient, state
        return module

    def test_truth_recorder_writes_samples_from_the_thread_that_made_the_client(self):
        with tempfile.TemporaryDirectory() as directory, patch.dict(sys.modules, {"cosysairsim": self.fake_airsim()}):
            path = Path(directory) / "truth.csv"
            recorder = batch.TruthRecorder(path, "127.0.0.1", 41451, hz=200.0)
            recorder.start(timeout=5.0)                        # returns once the first sample is there
            self.assertGreaterEqual(recorder.samples, 1)
            time.sleep(0.1)
            recorder.stop()
            self.assertFalse(recorder.thread.is_alive())
            rows = batch.read_truth(path)
            self.assertEqual(len(rows), recorder.samples)
            self.assertEqual(len(rows[0]), 13)                 # t + craft + target, as read_truth() returns them
            self.assertEqual(rows[0][1:4], (1.0, 1.0, 1.0))
            # a simulator that does not answer: start() gives up within its timeout and says so
            with patch.dict(sys.modules, {"cosysairsim": self.fake_airsim(fail=True)}):
                silent = batch.TruthRecorder(Path(directory) / "silent.csv", "127.0.0.1", 41451, hz=200.0)
                began = time.monotonic()
                with self.assertRaisesRegex(RuntimeError, "no ground truth from 127.0.0.1:41451"):
                    silent.start(timeout=0.4)
                self.assertLess(time.monotonic() - began, 3.0)
                self.assertFalse(silent.thread.is_alive() and not silent.stop_event.is_set())

    def test_reachability_check_is_bounded_and_never_waits_for_ever(self):
        fake = self.fake_airsim()
        with patch.dict(sys.modules, {"cosysairsim": fake}):
            self.assertTrue(batch.simulator_reachable("127.0.0.1", 41451))
        self.assertEqual(fake.state, {"confirm": 0, "rpc": 1})   # one RPC, no confirmConnection()

    def test_mission_state_watcher_records_transitions_only(self):
        watcher = batch.MissionStateWatcher.__new__(batch.MissionStateWatcher)   # no ROS needed
        watcher.lock, watcher.sink = threading.Lock(), None
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "events.csv"
            watcher._on_state(SimpleNamespace(data=True))       # between flights: ignored
            self.assertEqual(batch.read_mission_events(path), [])
            watcher.begin(path)
            for data in (False, True, True, False, False):
                watcher._on_state(SimpleNamespace(data=data))
            watcher.end()
            watcher._on_state(SimpleNamespace(data=True))       # after end(): ignored
            self.assertEqual([state for _, state in batch.read_mission_events(path)], [False, True, False])

    def test_flight_whose_mission_never_started_stays_in_the_summary(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            flight = root / "hover_r2"
            flight.mkdir()
            (flight / "batch.json").write_text(json.dumps(dict(
                scenario="hover", returncode=None, timed_out=False, started=1796381000.0,
                failure="RuntimeError: truth recorder: no ground truth from 127.0.0.1:41451", truth_samples=0)))
            (flight / "truth.csv").write_text(",".join(batch.TRUTH_COLUMNS) + "\n")
            flights = batch.collect_flights(root, ["hover"], Path(directory) / "none.yaml")
            self.assertEqual([f["run"] for f in flights], ["hover_r2"])
            f = flights[0]
            self.assertFalse(f["intercept_attempted"])
            self.assertEqual(batch.flight_problem(f),
                             "mission could not be started (RuntimeError: truth recorder: no ground truth "
                             "from 127.0.0.1:41451)")
            verdicts = judged(batch.SCENARIOS["hover"], flights)
            self.assertEqual(verdicts["integrity"], (False, "有不能算作正常完成的架次: hover_r2"))
            self.assertEqual(verdicts["hit_rate"][0], None)
            results, text = batch.summarize(
                dict(scenarios=["hover"], repeats=2, started=1796381000.0, duration_s=30, config="c", host="h",
                     rpc_port=1, out=directory, events=False), flights, batch.Criteria())
            self.assertFalse(results["complete"])
            self.assertEqual(batch.exit_code(results), 2)
            self.assertIn("| hover_r2 | 没有拦截 |", text)
            self.assertIn("任务脚本没能启动(RuntimeError: truth recorder", text)
            self.assertIn("**有 1 架没能起飞**(hover_r2)", text)
            # ... and an unflown flight makes the batch incomplete even next to a clean one
            good = dict(scenario="hover", run="hover_r1", intercept_attempted=True, hit=True, outcome="hit",
                        closest_m=0.6, duration_s=8.4, rth="returned", rth_error=None, error=None, failure=None,
                        rth_inhibited=False, mission_passed=True, timed_out=False, missing_report=False,
                        ground_launch=0, boost_end_s=None, boost_end_reason=None, balloon_struck=False,
                        balloon_max_offset_m=None, balloon_exited=False, leftovers=[], launch="airborne",
                        truth_samples=900, origin=None, takeoff_offset_m=None, physics_diverged=False,
                        **{"pass": dict(strike=True, closest_m=0.6, miss_m=0.2, up_m=0.0, cross_m=0.0, t_closest=1.0)})
            results, text = batch.summarize(
                dict(scenarios=["hover"], repeats=2, started=1796381000.0, duration_s=100, config="c", host="h",
                     rpc_port=1, out=directory, events=True), [good, f], batch.Criteria())
            self.assertFalse(results["complete"])
            self.assertEqual(batch.exit_code(results), 2)             # not 1: the batch is incomplete
            self.assertEqual(results["scenarios"]["hover"]["stats"]["launch"], {"airborne": 1, "not_flown": 1})
            # a batch that flew everything it was asked for is complete even when a flight failed
            clean = dict(scenario="hover", run="hover_r1", intercept_attempted=True, hit=False, outcome="lost",
                         closest_m=70.0, duration_s=5.4, rth="returned", rth_error=None, error=None, failure=None,
                         rth_inhibited=False, mission_passed=False, timed_out=False, missing_report=False,
                         ground_launch=0, boost_end_s=None, boost_end_reason=None, balloon_struck=False,
                         balloon_max_offset_m=None, balloon_exited=False, leftovers=[], launch="airborne",
                         truth_samples=900, origin=None, takeoff_offset_m=None, physics_diverged=False,
                         **{"pass": None})
            results, text = batch.summarize(
                dict(scenarios=["hover"], repeats=1, started=1796381000.0, duration_s=100, config="c", host="h",
                     rpc_port=1, out=directory, events=True), [clean], batch.Criteria())
            self.assertTrue(results["complete"])
            self.assertEqual(batch.exit_code(results), 2)             # no truth: the miss cannot be judged
            self.assertNotIn("没能起飞", text)
            self.assertNotIn("没有飞完", text)
            # fewer flights than asked for, or an interrupted batch: incomplete
            results, _ = batch.summarize(
                dict(scenarios=["hover"], repeats=2, started=1796381000.0, duration_s=100, config="c", host="h",
                     rpc_port=1, out=directory, events=True), [clean], batch.Criteria())
            self.assertFalse(results["complete"])
            self.assertIn("**本批没有飞完**:计划 2 架,记录到 1 架", batch.render_summary(
                results["meta"], [clean], {k: v["stats"] for k, v in results["scenarios"].items()},
                {k: [(v["criterion"], v["ok"], v["detail"]) for v in v_["verdicts"]] for k, v_ in results["scenarios"].items()},
                batch.Criteria()))


    def test_return_not_flown_is_a_problem_not_a_missing_verdict(self):
        stopped = dict(scenario="fast", run="fast_r1", intercept_attempted=True, hit=True, outcome="hit",
                       closest_m=0.6, duration_s=7.3, rth=None, rth_error=None, error="non-target collision",
                       failure=None, rth_inhibited=True, mission_passed=False, timed_out=False, missing_report=False,
                       ground_launch=1, boost_end_s=0.27, boost_end_reason="latch release", balloon_struck=False,
                       balloon_max_offset_m=None, balloon_exited=False, leftovers=[], launch="ground",
                       truth_samples=900, origin=None, takeoff_offset_m=None, physics_diverged=False,
                       **{"pass": dict(strike=False, closest_m=0.6, miss_m=0.3, up_m=0.0, cross_m=0.0, t_closest=1.0)})
        self.assertEqual(batch.flight_problem(stopped), "non-target collision")   # the mission's own words first
        self.assertEqual(batch.flight_problem(dict(stopped, error=None)),
                         "return not flown (collision emergency stop)")
        self.assertEqual(batch.flight_problem(dict(stopped, error=None, rth_inhibited=False)),
                         "return not flown (no return outcome)")
        verdicts = judged(batch.SCENARIOS["fast"], [stopped])
        self.assertNotIn("rth", verdicts)                      # nothing to judge: the problem already fails it
        self.assertEqual(verdicts["integrity"][0], False)
        self.assertEqual(batch.problem_label("return not flown (collision emergency stop)"),
                         "没有执行返航(collision emergency stop)")

    def test_a_return_that_was_deliberately_not_flown_is_neither_judged_nor_a_problem(self):
        # the mission's --no-return (2026-12-18): the return is recorded as skipped - a clean run
        # whose return says nothing. It is not judged (never passed by silence: a scenario of only
        # such flights cannot be judged on its returns and the batch ends incomplete), and the
        # flights that did return are still counted, with the skipped ones named.
        def flight(run, rth):
            return dict(scenario="fast", run=run, intercept_attempted=True, hit=True, outcome="hit",
                        closest_m=0.6, duration_s=7.3, rth=rth, rth_error=None, error=None, failure=None,
                        rth_inhibited=False, mission_passed=True, timed_out=False, missing_report=False,
                        ground_launch=1, boost_end_s=0.27, boost_end_reason="latch release",
                        balloon_struck=False, balloon_max_offset_m=None, balloon_exited=False, leftovers=[],
                        launch="ground", truth_samples=900, origin=None, takeoff_offset_m=None,
                        physics_diverged=False,
                        **{"pass": dict(strike=True, closest_m=0.6, miss_m=0.2, up_m=0.0, cross_m=0.0,
                                        t_closest=1.0)})
        skipped = [flight("fast_r1", "skipped"), flight("fast_r2", "skipped"), flight("fast_r3", "skipped")]
        for f in skipped:
            self.assertIsNone(batch.flight_problem(f))
        self.assertEqual(batch.RTH_LABELS["skipped"], "跳过(--no-return)")
        stats = batch.scenario_stats(skipped)
        self.assertEqual((stats["rth_attempted"], stats["rth_skipped"]), (0, 3))
        verdicts = judged(batch.SCENARIOS["fast"], skipped)
        self.assertEqual(verdicts["rth"], (None, "返航未飞(3 架 --no-return):未判定"))
        self.assertNotIn("integrity", verdicts)
        verdicts = judged(batch.SCENARIOS["fast"], [skipped[0], flight("fast_r2", "returned")])
        self.assertEqual(verdicts["rth"], (True, "1/1 返回,1 架未飞返航(--no-return)"))
        verdicts = judged(batch.SCENARIOS["fast"], [skipped[0], flight("fast_r2", "failed")])
        self.assertEqual(verdicts["rth"], (False, "0/1 返回,1 架未飞返航(--no-return)"))

    def test_analyze_uses_the_profile_the_batch_was_flown_with(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory) / "batch"
            profile = Path(directory) / "custom.yaml"
            profile.write_text("launch_x: 10.0\nlaunch_y: 20.0\n")
            self.make_flight(str(root), "hover_r1", batch.SCENARIOS["hover"], ground_launch=0, balloon="none")
            (root / "hover_r1" / "mission" / "report.json").write_text(json.dumps({
                "phases": {"intercept": {"outcome": "hit", "closest_distance_m": 0.7, "duration_s": 8.5},
                           "rth": {"outcome": "returned"}}, "error": None, "passed": True,
                "origin_ned_m": [10.0, 20.1, -1.4]}))
            (root / "batch_state.json").write_text(json.dumps(dict(
                scenarios=["hover"], repeats=1, started=1796381000.0, duration_s=100.0, config=str(profile),
                host="127.0.0.1", rpc_port=41451)))
            import contextlib, io
            out = io.StringIO()
            with contextlib.redirect_stdout(out):
                code = batch.main(["--analyze", str(root)])
            results = json.loads((root / "results.json").read_text())
            self.assertEqual(code, 0)
            self.assertLess(results["flights"][0]["takeoff_offset_m"], 0.2)      # not the CLI default profile
            self.assertIn(str(profile), out.getvalue())
            # without a state file the summary still renders
            (root / "batch_state.json").unlink()
            with contextlib.redirect_stdout(io.StringIO()):
                batch.main(["--analyze", str(root)])
            self.assertIn("时间未记录", (root / "summary.md").read_text())

    def test_a_real_process_with_a_mission_script_name_is_found_stopped_and_time_filtered(self):
        self.missions_alive_guard()
        with tempfile.TemporaryDirectory() as directory:
            script = Path(directory) / "airsim_balloon_target.py"
            script.write_text("import time\nwhile True:\n    time.sleep(0.2)\n")
            before = {pid for pid, _ in batch.mission_processes()}   # anything already running
            child = subprocess.Popen([sys.executable, str(script)])
            try:
                deadline = time.monotonic() + 5
                while time.monotonic() < deadline and not any(pid == child.pid for pid, _ in batch.mission_processes()):
                    time.sleep(0.02)
                self.assertIn(child.pid, [pid for pid, _ in batch.mission_processes()])
                self.assertEqual([name for pid, name in batch.mission_processes() if pid == child.pid],
                                 ["airsim_balloon_target.py"])
                self.assertEqual(batch.mission_processes(since=child_start_time(child)), [(child.pid, "airsim_balloon_target.py")])
                self.assertEqual(batch.mission_processes(since=time.time() + 60), [])
                self.assertEqual({pid for pid, _ in batch.mission_processes_running()} - before, {child.pid})
                began = time.monotonic()
                batch.terminate([child.pid])
                child.wait(timeout=5)
                self.assertLess(time.monotonic() - began, 3.0)    # SIGINT was enough: no grace periods burnt
                self.assertFalse(batch.running(child.pid))
            finally:
                if child.poll() is None:
                    child.kill()
                    child.wait()

    def test_fly_runs_the_mission_as_asked_and_leaves_nothing_behind(self):
        # fly() scans the process table and stops what it finds (its own leftovers): hermetic too
        self.missions_alive_guard()
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            (root / "airsim_balloon_target.py").write_text("import time\nwhile True:\n    time.sleep(0.2)\n")
            # The stand-in mission: with --orphan it starts a child that outlives it, with --slow it
            # runs for half a minute; it writes down how it was started.
            (root / "airsim_intercept_mission.py").write_text(textwrap.dedent("""
                import os, subprocess, sys, time
                if "--orphan" in sys.argv:
                    subprocess.Popen([sys.executable, os.path.join(os.path.dirname(__file__), "airsim_balloon_target.py")])
                if "--slow" in sys.argv:
                    time.sleep(30)
                print("DOMAIN", os.environ.get("ROS_DOMAIN_ID"), "SITL_X", os.environ.get("SITL_X"))
                print("ARGS", sys.argv[1:])
            """))
            (root / "profile.yaml").write_text("launcher: true\n")
            opts = SimpleNamespace(config=root / "profile.yaml", host="10.0.0.9", rpc_port=41499, extra=["--orphan"],
                                   ros_domain=79, env={"SITL_X": "1"}, truth_hz=100.0, timeout=20.0)
            fake = self.fake_airsim(distinct=True)
            with self.hermetic_processes(root):
                before = {pid for pid, _ in batch.mission_processes()}
                try:
                    with patch.object(batch, "MISSION", root / "airsim_intercept_mission.py"), \
                            patch.dict(sys.modules, {"cosysairsim": fake}), \
                            contextlib.redirect_stdout(io.StringIO()):
                        flight_dir, state = batch.fly(batch.SCENARIOS["hover"], 1, root / "out", opts, None)
                finally:                  # whatever a regression leaves behind is not left to the next test
                    batch.terminate([pid for pid, _ in batch.mission_processes() if pid not in before])
                console = (flight_dir / "console.log").read_text()
                self.assertIn("DOMAIN 79 SITL_X 1", console)             # the mission's environment
                self.assertNotIn("SITL_X", str(batch.os.environ))        # not the batch's own
                for token in ("--host", "10.0.0.9", "--rpc-port", "41499", "--config", str(root / "profile.yaml"),
                              "--no-launcher", "--workdir", str(flight_dir / "mission"), "--orphan"):
                    self.assertIn(token, console)
                self.assertEqual((state["returncode"], state["timed_out"]), (0, False))
                recorded = json.loads((flight_dir / "batch.json").read_text())
                # the orphan the stand-in left behind was found and stopped
                self.assertEqual([left["name"] for left in recorded["leftovers"]], ["airsim_balloon_target.py"])
                self.assertEqual({pid for pid, _ in batch.mission_processes()} - before, set())   # nothing left of this flight
            rows = batch.read_truth(flight_dir / "truth.csv")
            self.assertGreater(len(rows), 3)
            self.assertEqual(rows[0][1:4], (1.0, 1.0, 1.0))             # craft position ...
            self.assertEqual(rows[0][4:7], (2.0, 2.0, 2.0))             # ... craft velocity ...
            self.assertEqual(rows[0][7:10], (7.0, 7.0, 7.0))            # ... target position ...
            self.assertEqual(rows[0][10:13], (9.0, 9.0, 9.0))           # ... target velocity, all in world NED
            # a mission that runs over --timeout is stopped and said so
            opts.extra, opts.timeout = ["--slow"], 1.0
            began = time.monotonic()
            with self.hermetic_processes(root):
                try:
                    with patch.object(batch, "MISSION", root / "airsim_intercept_mission.py"), \
                            patch.dict(sys.modules, {"cosysairsim": fake}), \
                            contextlib.redirect_stdout(io.StringIO()):
                        slow_dir, state = batch.fly(batch.SCENARIOS["hover"], 2, root / "out", opts, None)
                finally:
                    batch.terminate([pid for pid, _ in batch.mission_processes() if pid not in before])
            self.assertLess(time.monotonic() - began, 8.0)
            self.assertEqual((state["returncode"], state["timed_out"]), (None, True))
            self.assertEqual(batch.flight_problem(batch.analyze_flight(slow_dir, batch.SCENARIOS["hover"], None)),
                             "mission script timed out")

    def test_batch_refuses_to_start_while_a_mission_is_running(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            script = root / "airsim_intercept_mission.py"
            script.write_text("import time\nwhile True:\n    time.sleep(0.2)\n")
            before = {pid for pid, _ in batch.mission_processes()}
            other = subprocess.Popen([sys.executable, str(script), "--config", "x"])
            try:
                deadline = time.monotonic() + 5
                while other.pid not in {pid for pid, _ in batch.mission_processes()} and time.monotonic() < deadline:
                    time.sleep(0.02)
                out = root / "batch"
                err = io.StringIO()
                with patch.dict(sys.modules, {"cosysairsim": self.fake_airsim()}), \
                        contextlib.redirect_stderr(err), contextlib.redirect_stdout(io.StringIO()):
                    code = batch.main(["--scenarios", "hover", "--repeats", "1", "--out", str(out)])
                self.assertEqual(code, 2)
                self.assertIn("mission processes are already running; stop them first", err.getvalue())
                self.assertIn(f"pid {other.pid}: airsim_intercept_mission.py", err.getvalue())
                self.assertFalse((out / "hover_r1").exists())         # nothing was flown
            finally:
                other.kill()
                other.wait()

    def test_env_and_leftover_parsers(self):
        self.assertEqual(batch.parse_env(["A=1", "B=two=words"]), {"A": "1", "B": "two=words"})
        with self.assertRaises(Exception):
            batch.parse_env(["NOVALUE"])
        # this test process is not a mission child; the scan must not pick it up
        self.assertEqual([name for pid, name in batch.leftover_processes(0.0) if pid == batch.os.getpid()], [])
        self.assertIsInstance(batch.process_start_time(batch.os.getpid()), float)


class HandHeldBatchTest(unittest.TestCase):
    """The hand-held-launcher scenario's facts: the sway measured from the batch's own truth and
    the launch conditions the mission recorded, judged against the hand that was asked for."""

    HAND = {"target_up_deg": 9.0, "target_left_deg": 3.5, "roll_deg": 19.0, "tremor_dps": 2.0,
            "seed": 11, "sway_bands": [[.08, .2, .15], [.7, 1.6, .6], [2.5, 6., .25]]}   # the hand of 2026-12-16
    OLD_HAND = {k: v for k, v in HAND.items() if k != "sway_bands"}                   # the hand before it

    def write_truth(self, path, rate_dps=(1.7, 0.0, 0.0), start=0.0, end=6.0, hz=40.0, gap=None):
        """truth.csv rows with the craft turning at `rate_dps` about its own axes (a constant
        body rate), `gap` seconds removed around the middle."""
        import math as m
        rows = [batch.TRUTH_COLUMNS]
        t, dt = start, 1.0 / hz
        while t <= end + 1e-9:
            if gap is None or not (end / 2 - gap / 2 <= t <= end / 2 + gap):
                omega = [m.radians(v) for v in rate_dps]
                speed = m.sqrt(sum(v * v for v in omega))
                half = speed * t / 2
                w = m.cos(half)
                axis = [v / speed * m.sin(half) for v in omega] if speed > 1e-12 else [0.0, 0.0, 0.0]
                rows.append([t, t, 0, 0, -2, 0, 0, 0, w, *axis, 70, 0, -45, 0, 0, 0])
            t += dt
        with open(path, "w", newline="") as f:
            csv.writer(f).writerows(rows)

    def test_the_sway_is_measured_from_the_recorded_attitude(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "truth.csv"
            self.write_truth(path)
            rms = batch.held_sway_dps(path, 6.0)
        self.assertIsNotNone(rms)
        self.assertAlmostEqual(rms[0], 1.7, delta=.05)
        self.assertLess(max(rms[1:]), .05)
        # a hold still: no sway at all
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "truth.csv"
            self.write_truth(path, rate_dps=(0.0, 0.0, 0.0))
            self.assertAlmostEqual(max(batch.held_sway_dps(path, 6.0)), 0.0, places=6)

    def test_sway_needs_enough_samples_and_is_skipped_over_gaps(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "truth.csv"
            self.write_truth(path, start=5.5, end=6.0)          # half a second only
            self.assertIsNone(batch.held_sway_dps(path, 6.0))
            self.write_truth(path, gap=1.0)                     # a 1 s hole in the record
            rms = batch.held_sway_dps(path, 6.0)
            self.assertIsNotNone(rms)
            self.assertAlmostEqual(rms[0], 1.7, delta=.05)      # the hole is skipped, not integrated
            self.assertIsNone(batch.held_sway_dps(Path(directory) / "none.csv", 6.0))

    def report(self, conditions, handheld=None):
        return {"phases": {"intercept": dict({"outcome": "hit", "closest_distance_m": .58,
                                              "duration_s": 7.3}, launch_conditions=conditions),
                           "launcher": {"handheld": self.HAND if handheld is None else handheld},
                           "rth": {"outcome": "returned"}},
                "error": None, "passed": True}

    # The mission's record of a launch from the default hand (2 deg/s): the pilot waited for the
    # balloon to settle within 2.5 deg of where it is held, and the hand swayed as asked.
    CONDITIONS = dict(camera_error_deg=10.1, truth_rpy_deg=[19.2, -50.1, 3.9],
                      tracker_up_deg=8.9, tracker_left_deg=3.4, held_rate_rms_dps=[2.4, 3.0, 2.2],
                      sway_rate_rms_dps=[2.1, 2.3, 1.9],
                      hand_trigger={"waited_s": 1.4, "tolerance_deg": 2.5, "within_tolerance": True})
    NEVER_SETTLED = {"hand_trigger": {"waited_s": 20.0, "tolerance_deg": 2.5, "within_tolerance": False}}
    # an older mission, or a pilot's own trigger: no record of a wait
    UNWAITED = {"hand_trigger": None}
    SECOND = dict(HAND, target_up_deg=7.3, target_left_deg=0.6, roll_deg=0.0)

    def analyze(self, directory, name, conditions=None, handheld=None):
        flight = ScenarioBatchTest.make_flight(
            self, directory, name, batch.SCENARIOS["handheld"],
            report=self.report(self.CONDITIONS if conditions is None else conditions, handheld))
        return batch.analyze_flight(flight, batch.SCENARIOS["handheld"])

    def test_a_held_launch_that_matches_the_hand_counts_as_clean(self):
        with tempfile.TemporaryDirectory() as directory:
            f = self.analyze(directory, "handheld_r1")
        self.assertTrue(f["handheld_requested"])
        self.assertEqual(f["handheld"]["roll_deg"], 19.0)
        self.assertAlmostEqual(f["launch_camera_error_deg"], 10.1)
        self.assertAlmostEqual(f["launch_roll_deg"], 19.2)
        self.assertAlmostEqual(f["launch_tracker_up_deg"], 8.9)
        self.assertEqual(f["launch_hand_trigger"]["within_tolerance"], True)
        self.assertIsNone(batch.flight_problem(f))
        self.assertIn("手持发射", batch.handheld_note(f))
        self.assertIn("+8.9", batch.handheld_note(f))
        self.assertIn("手抖 2.3°/s", batch.handheld_note(f))
        self.assertEqual(batch.handheld_problem(f), None)

    def test_a_phase_pinned_launch_is_judged_by_where_the_balloon_was_at_the_trigger(self):
        # --handheld-phase (2026-12-18): the trigger waits for the balloon to sit in the hand at
        # that orbit angle, whatever the hand's own wait ended as. Its record of the balloon's
        # offset at the trigger is the verdict then, and the phase flown is kept and shown.
        phase = {"hand_trigger": {"waited_s": 20.0, "tolerance_deg": 2.5, "within_tolerance": False,
                                  "phase": {"phase_at_trigger_deg": 1.8, "offset_at_trigger_deg": 1.2,
                                            "passes_let_by": 1}}}
        with tempfile.TemporaryDirectory() as directory:
            f = self.analyze(directory, "handheld_r1", dict(self.CONDITIONS, **phase))
        self.assertEqual(f["launch_hand_trigger"]["within_tolerance"], False)
        self.assertAlmostEqual(f["launch_hand_phase_deg"], 1.8)
        self.assertIsNone(batch.handheld_problem(f))                 # 1.2 deg off the hold at the trigger: settled
        off_hold = {"hand_trigger": {"waited_s": 20.0, "tolerance_deg": 2.5, "within_tolerance": False,
                                     "phase": {"phase_at_trigger_deg": 1.8, "offset_at_trigger_deg": 3.4}}}
        with tempfile.TemporaryDirectory() as directory:
            f = self.analyze(directory, "handheld_r1", dict(self.CONDITIONS, **off_hold))
        self.assertIn("did not settle", batch.handheld_problem(f))    # the phase record says 3.4 deg: not settled
        # the hand's own wait alone, as before: its verdict stands
        with tempfile.TemporaryDirectory() as directory:
            f = self.analyze(directory, "handheld_r1", dict(self.CONDITIONS, **self.NEVER_SETTLED))
        self.assertIsNone(f["launch_hand_phase_deg"])
        self.assertIn("did not settle", batch.handheld_problem(f))

    def test_the_pilots_wait_bounds_the_launch_tightly(self):
        # The pilot fired with the balloon within 2.5 deg of where it is held, so the tracker's
        # angles at the launch cannot be far from the ask: 4 deg is allowed (that, plus what the
        # hand moved them by before the record was taken). A swapped hold, a centred launch of
        # the second real launch's 7.3 deg hold, and a hand that never settled are all told out.
        with tempfile.TemporaryDirectory() as directory:
            f = self.analyze(directory, "handheld_r1", dict(self.CONDITIONS, tracker_up_deg=-8.9))
        self.assertIn("tracker saw the balloon", batch.handheld_problem(f))      # swapped: 17.9 deg
        with tempfile.TemporaryDirectory() as directory:
            f = self.analyze(directory, "handheld_r1", dict(self.CONDITIONS, tracker_up_deg=12.6))
        self.assertIsNone(batch.handheld_problem(f))                            # 3.6 deg: inside 4
        f = self.analyze(directory, "handheld_r2", dict(self.CONDITIONS, tracker_up_deg=13.4))
        self.assertIn("tracker saw the balloon", batch.handheld_problem(f))      # 4.4 deg: not the hand
        with tempfile.TemporaryDirectory() as directory:
            f = self.analyze(directory, "handheld_r1",
                             dict(self.CONDITIONS, camera_error_deg=2.6, tracker_up_deg=1.4,
                                  tracker_left_deg=0.6, truth_rpy_deg=[0.5, -45.0, 1.0]), self.SECOND)
        problem = batch.handheld_problem(f)
        self.assertIn("tracker saw the balloon", problem)                        # launched near the axis
        self.assertIn("deg off the camera axis", problem)                        # 2.6 is under the floor, 3.8
        f = self.analyze(directory, "handheld_r5", dict(self.CONDITIONS, camera_error_deg=3.6,
                                                        truth_rpy_deg=[0.5, -45.0, 1.0]), self.SECOND)
        self.assertIn("deg off the camera axis", batch.handheld_problem(f))     # still under it
        f = self.analyze(directory, "handheld_r6", dict(self.CONDITIONS, camera_error_deg=4.0,
                                                        truth_rpy_deg=[0.5, -45.0, 1.0]), self.SECOND)
        self.assertIsNone(batch.handheld_problem(f))                            # 0.2 over it: fine
        f = self.analyze(directory, "handheld_r2",
                         dict(self.CONDITIONS, camera_error_deg=8.9, tracker_up_deg=8.0,
                              tracker_left_deg=-1.4, truth_rpy_deg=[0.5, -45.0, 1.0]), self.SECOND)
        self.assertIsNone(batch.handheld_problem(f))                            # 0.7 / 2.0 off: the hand
        f = self.analyze(directory, "handheld_r3", dict(self.CONDITIONS, **self.NEVER_SETTLED))
        self.assertIn("did not settle", batch.handheld_problem(f))
        f = self.analyze(directory, "handheld_r4",
                         dict(self.CONDITIONS, **self.NEVER_SETTLED, truth_rpy_deg=[0.5, -45.0, 1.0]),
                         self.SECOND)
        self.assertIn("did not settle", batch.handheld_problem(f))

    def test_without_a_record_of_the_wait_the_wander_of_the_hand_is_allowed(self):
        # An older mission, or a pilot's own trigger, has no record of a wait: the balloon is
        # then anywhere the hand's wander takes it at the launch instant (0.5 + 2 deg per deg/s
        # of tremor, the 99th percentile of the launcher's replay and a little more), and past
        # 10 deg the angles stop witnessing - the rest is still judged.
        rough = dict(self.HAND, tremor_dps=10.0)
        with tempfile.TemporaryDirectory() as directory:
            f = self.analyze(directory, "handheld_r1",
                             dict(self.CONDITIONS, tracker_up_deg=13.0, tracker_left_deg=7.0, **self.UNWAITED))
            self.assertIsNone(batch.handheld_problem(f))                        # 4.0 / 3.5: inside 4.5
            f = self.analyze(directory, "handheld_r2",
                             dict(self.CONDITIONS, tracker_up_deg=14.0, tracker_left_deg=7.0, **self.UNWAITED))
            self.assertIn("tracker saw the balloon", batch.handheld_problem(f))  # 5.0 deg: too far
            f = self.analyze(directory, "handheld_r3",
                             dict(self.CONDITIONS, tracker_up_deg=40.0, sway_rate_rms_dps=[9.8, 10.2, 9.9],
                                  **self.UNWAITED), rough)
            self.assertIsNone(batch.handheld_problem(f))                        # too rough: abstains
            # 4 deg/s would allow 8.5 deg - as much as the second real hold (7.3): it abstains there already
            f = self.analyze(directory, "handheld_r5",
                             dict(self.CONDITIONS, tracker_up_deg=30.0, sway_rate_rms_dps=[4.1, 4.3, 3.9],
                                  **self.UNWAITED), dict(self.HAND, tremor_dps=4.0))
            self.assertIsNone(batch.handheld_problem(f))
            f = self.analyze(directory, "handheld_r6",
                             dict(self.CONDITIONS, tracker_up_deg=14.6, sway_rate_rms_dps=[3.1, 3.3, 2.9],
                                  truth_rpy_deg=[22.6, -50.1, 3.9], **self.UNWAITED),
                             dict(self.HAND, tremor_dps=3.0))
            self.assertIsNone(batch.handheld_problem(f))                        # 3 deg/s: 5.6 up, 3.6 roll: inside 6.5 / 4.4
            f = self.analyze(directory, "handheld_r7",
                             dict(self.CONDITIONS, tracker_up_deg=15.6, sway_rate_rms_dps=[3.1, 3.3, 2.9],
                                  truth_rpy_deg=[22.6, -50.1, 3.9], **self.UNWAITED),
                             dict(self.HAND, tremor_dps=3.0))
            self.assertIn("tracker saw the balloon", batch.handheld_problem(f))  # 6.6 up: outside 6.5
            f = self.analyze(directory, "handheld_r4",
                             dict(self.CONDITIONS, truth_rpy_deg=[40.0, -45.0, 1.0],
                                  sway_rate_rms_dps=[9.8, 10.2, 9.9], **self.UNWAITED), rough)
            self.assertIn("roll 40.0 deg", batch.handheld_problem(f))

    def test_a_launch_of_the_earlier_hand_is_allowed_its_own_wander(self):
        # A record without sway_bands is the hand before 2026-12-16: twice the wander. What that
        # hand held as asked reached 5.9 deg up and 8.1 deg left from the ask at 3 deg/s, so the
        # allowances sized on today's hand (6.5 deg) must not be applied to it.
        old = dict(self.OLD_HAND, tremor_dps=3.0)
        flight = dict(self.CONDITIONS, tracker_up_deg=14.8, tracker_left_deg=11.0, truth_rpy_deg=[24.9, -50.1, 3.9],
                      **self.UNWAITED)
        with tempfile.TemporaryDirectory() as directory:
            f = self.analyze(directory, "handheld_r1", flight, old)
            self.assertIsNone(batch.handheld_problem(f))                        # 5.8 / 7.5 off, roll 5.9 off
            self.assertEqual(batch.hand_wander(old)["image_per_dps"], 2.75)
            f = self.analyze(directory, "handheld_r2", dict(flight, tracker_up_deg=18.5), old)
        self.assertIn("tracker saw the balloon", batch.handheld_problem(f))      # 9.5 deg up: too far even so
        self.assertEqual(batch.hand_wander(self.HAND)["image_per_dps"], 2.0)

    def test_the_record_says_which_hand_flew(self):
        from airsim_launcher import HandHeldLaunch
        bands = HandHeldLaunch(9.0, 3.5, 19.0, 2.0, seed=11).description()
        self.assertEqual({k: bands[k] for k in ("target_up_deg", "target_left_deg", "roll_deg", "tremor_dps", "seed")},
                         {k: self.HAND[k] for k in ("target_up_deg", "target_left_deg", "roll_deg", "tremor_dps", "seed")})
        self.assertEqual(batch.hand_wander(bands)["image_per_dps"], 2.0)         # known to the batch

    def test_an_unsettled_wait_is_reported_after_where_the_balloon_was(self):
        with tempfile.TemporaryDirectory() as directory:
            f = self.analyze(directory, "handheld_r1",
                             dict(self.CONDITIONS, camera_error_deg=2.6, tracker_up_deg=1.4, tracker_left_deg=0.6,
                                  truth_rpy_deg=[0.5, -45.0, 1.0], **self.NEVER_SETTLED), self.SECOND)
        label = batch.problem_label(batch.handheld_problem(f))
        self.assertIn("tracker saw the balloon", label)                         # it leads the line
        self.assertIn("did not settle", batch.handheld_problem(f))               # and is still reported

    def test_the_axis_offset_floor_without_a_wait_follows_the_hand(self):
        # One sample of a swaying hold can be near the axis although the balloon is held off it:
        # at the 7.3 / 0.6 condition and 3 deg/s the replay's lowest 1 in 100 is 4.4 deg, and
        # the floor leaves room below that. A launch held as asked must not be flagged; an
        # auto-aimed one still is.
        steady = dict(self.SECOND, tremor_dps=3.0)
        with tempfile.TemporaryDirectory() as directory:
            f = self.analyze(directory, "handheld_r1",
                             dict(self.CONDITIONS, camera_error_deg=3.2, truth_rpy_deg=[0.4, -50.1, 3.9],
                                  **self.UNWAITED), steady)
            self.assertIsNone(batch.handheld_problem(f))
            f = self.analyze(directory, "handheld_r2",
                             dict(self.CONDITIONS, camera_error_deg=.3, truth_rpy_deg=[0.4, -50.1, 3.9],
                                  **self.UNWAITED), steady)
        self.assertIn("deg off the camera axis", batch.handheld_problem(f))   # an auto-aimed hold

    def test_the_roll_tolerance_follows_the_asked_sway(self):
        # The hand's wander moves the roll (0.5 + 1.3 deg per deg/s of tremor, its 99th percentile
        # and a little more): a fixed tolerance would flag a rough hand that was held as asked.
        rough = dict(self.HAND, tremor_dps=10.0)
        rough_sway = dict(self.CONDITIONS, sway_rate_rms_dps=[9.8, 10.2, 9.9],
                          hand_trigger={"waited_s": 3.0, "tolerance_deg": 4.5, "within_tolerance": True})
        with tempfile.TemporaryDirectory() as directory:
            f = self.analyze(directory, "handheld_r1",
                             dict(rough_sway, truth_rpy_deg=[27.0, -50.1, 3.9]), rough)
        self.assertIsNone(batch.handheld_problem(f))        # 8 deg off, allowed at 10 deg/s
        with tempfile.TemporaryDirectory() as directory:
            f = self.analyze(directory, "handheld_r1", dict(self.CONDITIONS, truth_rpy_deg=[27.0, -50.1, 3.9]))
        self.assertIn("roll 27.0 deg", batch.handheld_problem(f))   # not at the default hand
        with tempfile.TemporaryDirectory() as directory:
            f = self.analyze(directory, "handheld_r2", dict(self.CONDITIONS, truth_rpy_deg=[22.0, -50.1, 3.9]))
        self.assertIsNone(batch.handheld_problem(f))                # 3.0 off, inside 3.1
        with tempfile.TemporaryDirectory() as directory:
            f = self.analyze(directory, "handheld_r3", dict(self.CONDITIONS, truth_rpy_deg=[22.3, -50.1, 3.9]))
        self.assertIn("roll 22.3 deg", batch.handheld_problem(f))   # 3.3 off: 0.2 over it

    def test_a_held_flight_in_another_scenario_is_judged_too(self):
        # The hand is judged from what the launcher recorded, not only from the scenario's name.
        with tempfile.TemporaryDirectory() as directory:
            flight = ScenarioBatchTest.make_flight(
                self, directory, "acceptance_r1", batch.SCENARIOS["acceptance"],
                report=self.report(dict(self.CONDITIONS, camera_error_deg=.4)))
            f = batch.analyze_flight(flight, batch.SCENARIOS["acceptance"])
        self.assertFalse(f["handheld_requested"])
        self.assertEqual(f["handheld"]["roll_deg"], 19.0)   # the launcher reported a hand
        self.assertIn("hand-held launch", batch.flight_problem(f))

    def test_a_launch_that_did_not_leave_the_balloon_off_the_axis_is_flagged(self):
        with tempfile.TemporaryDirectory() as directory:
            f = self.analyze(directory, "handheld_r1", dict(self.CONDITIONS, camera_error_deg=.4))
        self.assertIn("hand-held launch", batch.flight_problem(f))
        self.assertIn("deg off the camera axis", batch.flight_problem(f))
        self.assertIn("手持发射条件不符", batch.problem_label(batch.flight_problem(f)))

    def test_a_launch_without_the_asked_roll_or_sway_is_flagged(self):
        with tempfile.TemporaryDirectory() as directory:
            f = self.analyze(directory, "handheld_r1", dict(self.CONDITIONS, truth_rpy_deg=[0.0, -43.0, 0.0]))
        self.assertIn("roll", batch.flight_problem(f))
        with tempfile.TemporaryDirectory() as directory:
            f = self.analyze(directory, "handheld_r1", dict(self.CONDITIONS, held_rate_rms_dps=[.2, .2, .2],
                                                           sway_rate_rms_dps=[.2, .2, .2]))
        self.assertIn("sway", batch.flight_problem(f))

    def test_a_flight_without_the_hand_record_is_flagged(self):
        with tempfile.TemporaryDirectory() as directory:
            flight = ScenarioBatchTest.make_flight(self, directory, "handheld_r1",
                                                   batch.SCENARIOS["handheld"])
            f = batch.analyze_flight(flight, batch.SCENARIOS["handheld"])
        self.assertIn("not recorded", batch.flight_problem(f))

    def test_the_other_scenarios_are_not_held(self):
        with tempfile.TemporaryDirectory() as directory:
            flight = ScenarioBatchTest.make_flight(self, directory, "acceptance_r1",
                                                   batch.SCENARIOS["acceptance"],
                                                   report=self.report(self.CONDITIONS, handheld={}))
            f = batch.analyze_flight(flight, batch.SCENARIOS["acceptance"])
        self.assertFalse(f["handheld_requested"])
        self.assertIsNone(f["handheld"])                       # no hand asked for, none judged
        self.assertAlmostEqual(f["launch_camera_error_deg"], 10.1)   # the record is still kept
        self.assertIsNone(batch.flight_problem(f))


if __name__ == "__main__":
    unittest.main()
