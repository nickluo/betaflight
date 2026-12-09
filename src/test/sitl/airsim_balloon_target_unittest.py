#!/usr/bin/env python3
"""Offline tests of how airsim_balloon_target.py handles the strike in the simulator's contact
modes (FastPhysicsEngine.SoftTarget.ContactMode, 2026-12-09): the mode read from the settings the
simulator reports, the burst of the "Burst" mode (the engine's record is the proof, the balloon keeps
flying until it comes, the script stays alive until the mission stops it), and that the other modes
fly on as before. No simulator and no ROS: the AirSim client is a fake."""

import contextlib
import io
import threading
import time
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

import airsim_balloon_target as balloon

STANDOFF = (-175.0, 14.57, -51.5)
INTERCEPTOR_START = (50.0, 0.0, 0.0)   # relative to the balloon: 50 m east, level
STRIKE_TIME = 31.2e9                   # ns, the simulator's clock
NO_BURST_LINE = "the settings say Burst but the simulator reported no burst; flying it as after any strike"
BURST_LINE = "balloon burst: struck at t="
STRUCK_LINE = "struck by the interceptor at t="
BACK_LINE = "back on the hover reference"


def vec(x=0.0, y=0.0, z=0.0):
    return SimpleNamespace(x_val=x, y_val=y, z_val=z)


def record(has_collided=False, time_stamp=0, object_name=""):
    return SimpleNamespace(has_collided=has_collided, time_stamp=time_stamp, object_name=object_name)


def burst_record(time_stamp=STRIKE_TIME):
    """What the simulator publishes when the engine has burst the envelope: the balloon's own
    collision with the interceptor."""
    return record(True, time_stamp, balloon.INTERCEPTOR_NAME)


class FakeClient:
    """What the balloon script asks of AirSim while it holds its reference. The balloon hovers at
    STANDOFF (or where `balloon_path` puts it for a given loop); the interceptor closes on the balloon
    by `step` metres per loop of hold_orbit. The balloon's own collision record becomes `collision`
    once it has been read more than `collision_after` times (the simulator publishes the burst a
    moment after the contact) - and, as AirSim hands a collision record out, to the FIRST reader only:
    has_collided is true once. From `refuse_from` reads on, a velocity goal is refused (the balloon
    is parked: its kinematics are locked)."""

    def __init__(self, step=10.0, collision=None, collision_after=None, refuse_from=None, balloon_path=None):
        self.step, self.collision, self.collision_after = step, collision, collision_after
        self.refuse_from = refuse_from
        self.balloon_path = balloon_path or {}
        self.reads, self.loops, self.commands = 0, 0, []
        self.read_times, self.command_times = [], []

    def interceptor_position(self):
        return (STANDOFF[0] + max(0.0, INTERCEPTOR_START[0] - self.step * self.loops),
                STANDOFF[1] + INTERCEPTOR_START[1], STANDOFF[2] + INTERCEPTOR_START[2])

    def simGetObjectPose(self, name):
        if name == balloon.INTERCEPTOR_NAME:
            position = self.interceptor_position()
        elif callable(self.balloon_path):
            position = self.balloon_path(self.loops)
        else:
            position = self.balloon_path.get(self.loops, STANDOFF)
        return SimpleNamespace(position=vec(*position))

    def simGetGroundTruthKinematics(self, vehicle_name=None):
        return SimpleNamespace(linear_velocity=vec())      # a balloon at rest, as after a burst - and as hovering

    def getMultirotorState(self, vehicle_name=None):
        self.loops += 1
        return SimpleNamespace(timestamp=int(1.0e9 + self.loops * 5.0e7),   # 50 ms per loop
                               kinematics_estimated=SimpleNamespace(linear_velocity=vec()))

    def simGetCollisionInfo(self, vehicle_name=None):
        if vehicle_name == balloon.INTERCEPTOR_NAME:
            return record()
        self.reads += 1
        self.read_times.append(time.monotonic())
        if self.collision_after is not None and self.reads <= self.collision_after:
            return record()                     # not published yet
        if self.collision is not None and self.collision.has_collided:
            handed_out, self.collision = self.collision, record()   # once: the next reader gets nothing
            return handed_out
        return record()

    def moveByVelocityAsync(self, vx, vy, vz, duration=.2, vehicle_name=None):
        self.command_times.append((time.monotonic(), self.reads))
        accepted = self.refuse_from is None or self.reads < self.refuse_from   # parked: the goal is refused
        self.commands.append((vx, vy, vz, accepted))
        return SimpleNamespace(get=lambda: accepted)


def target(client, burst, **args):
    """A BalloonTarget as hold_orbit needs it, without a simulator (the constructor connects to one)."""
    t = object.__new__(balloon.BalloonTarget)
    t.client, t.stop, t.burst_mode = client, threading.Event(), burst
    t.args = SimpleNamespace(**{"motion": "hover", "orbit_radius": 5.0, "orbit_speed": 1.5, "cruise": 15.0,
                                "duration": 0.0, **args})
    t.standoff, t.flight_timestamp = STANDOFF, 0
    return t


def hold_orbit_in_a_thread(t, out):
    """hold_orbit() in a thread, its stdout to `out`. -> (thread, list that gets the result)"""
    result = []

    def run():
        with contextlib.redirect_stdout(out):
            result.append(t.hold_orbit())

    thread = threading.Thread(target=run, daemon=True)
    thread.start()
    return thread, result


def wait_for(out, text, timeout=4.0):
    deadline = time.monotonic() + timeout
    while text not in out.getvalue() and time.monotonic() < deadline:
        time.sleep(0.005)
    unittest.TestCase().assertIn(text, out.getvalue())


def stamped_time(text, marker):
    """The seconds that follow `marker` (which ends in 't=') in `text`, the first time it occurs."""
    return float(text.split(marker)[1].split("s")[0])


class BurstModeTest(unittest.TestCase):
    def settings(self, mode=None):
        soft_target = {} if mode is None else {"ContactMode": mode}
        return {"FastPhysicsEngine": {"EnableGroundLock": True, "SoftTarget": soft_target}}

    def test_the_mode_is_read_from_the_settings_the_simulator_reports(self):
        read = balloon.burst_mode_from_settings
        for text in ("Burst", "burst", " Burst ", "BURST", "\tBurst\r\n"):
            self.assertTrue(read(self.settings(text)), repr(text))
        for text in ("Impulse", "Push", "anything else", ""):
            self.assertFalse(read(self.settings(text)), repr(text))
        # ...skipping exactly the blanks the engine skips (FastPhysicsEngine::SoftTarget::parseContactMode):
        # a non-breaking or a vertical tab is not one of them, so the script must not see a burst the
        # engine will refuse (it would wait for a burst record after every strike).
        for text in ("Burst\xa0", "\xa0Burst", "Burst\u2003", "Burst\x0b", "Burst\x0c", "Bu rst", "   "):
            self.assertFalse(read(self.settings(text)), repr(text))
        self.assertFalse(read(self.settings()))          # an engine without the modes
        self.assertFalse(read({"FastPhysicsEngine": {}}))
        self.assertFalse(read({}))
        self.assertFalse(read({"FastPhysicsEngine": "off"}))   # not the documented shape

    def test_the_burst_record_is_the_strike_even_away_from_the_interceptor(self):
        # The engine publishes the burst as the balloon's own collision with the interceptor, so it
        # counts as the strike wherever the interceptor is by then; a record from before this flight,
        # or with something else, does not.
        client = FakeClient(step=0.0)                                               # 50 m away throughout
        t = target(client, True)
        self.assertTrue(t.struck_on_record(burst_record()))
        self.assertFalse(t.struck_on_record(record(True, STRIKE_TIME, "Ground")))
        t.flight_timestamp = STRIKE_TIME
        self.assertFalse(t.struck_on_record(burst_record()))                        # not newer than the flight
        t.flight_timestamp = 0
        self.assertTrue(t.struck_by_interceptor(burst_record(), STANDOFF))
        client.step = 10.0                                                          # now it closes, 10 m per loop
        client.loops = 4                                                            # 10 m short of the balloon
        self.assertFalse(t.struck_by_interceptor(record(), STANDOFF))
        client.loops = 5                                                            # within the strike radius
        self.assertTrue(t.struck_by_interceptor(record(), STANDOFF))


class BurstTest(unittest.TestCase):
    """The Burst contact mode, through hold_orbit(). Loop 1 is consumed by start=; while-iteration m
    reads the record for the m-th time (loops = m + 1, elapsed = m x 0.05 s); the interceptor reaches
    the strike radius on iteration 4 (loops = 5, reads = 4, read_times[3], elapsed = 0.20 s)."""

    def make_target(self, client, burst=True, **args):
        t = target(client, burst, **args)
        watchdog = threading.Timer(8.0, t.stop.set)        # a script that must stay alive is stopped at the end
        watchdog.daemon = True
        watchdog.start()
        self.addCleanup(watchdog.cancel)
        self.addCleanup(t.stop.set)
        return t

    def stop_after_commands(self, t, client, count):
        def stop_later():
            deadline = time.monotonic() + 6.0
            while len(client.commands) < count and time.monotonic() < deadline:
                time.sleep(0.01)
            t.stop.set()

        threading.Thread(target=stop_later, daemon=True).start()

    def test_the_burst_record_in_hand_is_reported_and_the_script_stays_alive(self):
        out = io.StringIO()
        client = FakeClient(collision=burst_record())
        t = self.make_target(client)
        thread, result = hold_orbit_in_a_thread(t, out)
        wait_for(out, BURST_LINE)
        self.assertIn(f"the simulator parked it at {STANDOFF}; no return to the reference, the next flight's "
                      f"reset brings it back", out.getvalue())
        time.sleep(0.3)
        self.assertTrue(thread.is_alive(), "the script must not return while the mission is live")
        self.assertEqual(result, [])
        commands_at_burst = len(client.commands)
        t.stop.set()
        thread.join(3.0)
        self.assertEqual(result, [None])
        self.assertEqual(len(client.commands), commands_at_burst, "nothing is flown after the burst")
        self.assertNotIn(NO_BURST_LINE, out.getvalue())

    def test_the_record_may_arrive_after_the_strike_was_counted_and_the_balloon_keeps_flying(self):
        # The strike is counted from proximity; the burst record comes a few passes later. Those
        # passes fly the balloon: no goal is withheld while the record is waited for.
        out = io.StringIO()
        client = FakeClient(collision=burst_record(), collision_after=12)
        t = self.make_target(client)
        thread, result = hold_orbit_in_a_thread(t, out)
        wait_for(out, BURST_LINE)
        t.stop.set()
        thread.join(3.0)
        self.assertEqual(result, [None])
        struck_read = client.read_times[3]                   # the 4th read counts the strike (interceptor at 0 m)
        flown = [when for when, reads in client.command_times if struck_read < when and reads < 13]
        self.assertGreaterEqual(len(flown), 5, "the balloon was flown between the strike and its record")
        self.assertEqual(stamped_time(out.getvalue(), BURST_LINE), 0.2)   # the strike's time, not the record's
        self.assertNotIn(NO_BURST_LINE, out.getvalue())

    @patch.object(balloon, "BURST_RECORD_WAIT_S", 0.3)
    def test_a_hovering_balloon_the_interceptor_only_passed_is_no_burst(self):
        # Within the strike radius without a contact: the balloon keeps flying its reference the whole
        # time (it used to get no goal for a second and sat still while the reference moved on), then
        # the strike is an ordinary one and no burst is claimed.
        out = io.StringIO()
        client = FakeClient()
        t = self.make_target(client)
        thread, result = hold_orbit_in_a_thread(t, out)
        wait_for(out, NO_BURST_LINE)
        struck_read = client.read_times[3]
        end_of_wait = time.monotonic()
        flown = [when for when, _ in client.command_times if struck_read < when <= end_of_wait]
        self.assertGreaterEqual(len(flown), 20, "goals kept coming during the second after the strike")
        self.assertTrue(all(accepted for *_, accepted in client.commands))
        self.assertEqual(stamped_time(out.getvalue(), STRUCK_LINE), 0.2)
        t.stop.set()
        thread.join(3.0)
        self.assertEqual(result, [None])
        self.assertNotIn(BURST_LINE, out.getvalue())
        self.assertGreaterEqual(end_of_wait - struck_read, 0.25)

    @patch.object(balloon, "BURST_RECORD_WAIT_S", 0.0)
    def test_a_record_from_before_the_flight_is_no_burst(self):
        out = io.StringIO()
        client = FakeClient(collision=burst_record(STRIKE_TIME))
        t = self.make_target(client)
        t.flight_timestamp = STRIKE_TIME + 1
        self.stop_after_commands(t, client, 40)
        with contextlib.redirect_stdout(out):
            self.assertIsNone(t.hold_orbit())
        self.assertGreaterEqual(len(client.commands), 40)
        self.assertIn(NO_BURST_LINE, out.getvalue())
        self.assertNotIn(BURST_LINE, out.getvalue())

    def test_the_mission_s_stop_during_the_wait_ends_the_run_without_a_burst_line(self):
        out = io.StringIO()
        client = FakeClient()
        t = self.make_target(client)
        self.stop_after_commands(t, client, 30)
        with contextlib.redirect_stdout(out):
            self.assertIsNone(t.hold_orbit())
        self.assertGreaterEqual(len(client.commands), 30)
        self.assertIn(STRUCK_LINE, out.getvalue())
        self.assertNotIn(BURST_LINE, out.getvalue())

    def test_a_goal_refused_while_the_burst_may_be_arriving_is_the_parked_balloon_not_an_error(self):
        # The engine parks the balloon before the simulator publishes the record: the goal of the pass
        # in between is refused. That is the burst arriving, not a failure.
        out = io.StringIO()
        client = FakeClient(collision=burst_record(), collision_after=8, refuse_from=8)
        t = self.make_target(client)
        thread, result = hold_orbit_in_a_thread(t, out)
        wait_for(out, BURST_LINE)
        t.stop.set()
        thread.join(3.0)
        self.assertEqual(result, [None])
        self.assertIn(False, [accepted for *_, accepted in client.commands])
        self.assertNotIn(NO_BURST_LINE, out.getvalue())

    def test_a_refused_goal_outside_the_wait_is_an_error(self):
        # Only the moment between a counted strike and its burst record tolerates a refused goal: in
        # the other modes, and after a wait that found no burst, a refused goal is what it always was.
        client = FakeClient()
        client.moveByVelocityAsync = lambda *a, **k: SimpleNamespace(get=lambda: False)
        t = target(client, True)
        with self.assertRaisesRegex(RuntimeError, "failed/cancelled"):
            t.command_velocity((0.0, 0.0, -1.0))
        t.command_velocity((0.0, 0.0, -1.0), required=False)    # no exception
        out = io.StringIO()
        client = FakeClient(refuse_from=5)                      # refused from the strike on: no burst mode
        t = self.make_target(client, burst=False)
        with contextlib.redirect_stdout(out), self.assertRaisesRegex(RuntimeError, "failed/cancelled"):
            t.hold_orbit()
        self.assertIn(STRUCK_LINE, out.getvalue())
        self.assertNotIn(BURST_LINE, out.getvalue())

    @patch.object(balloon, "BURST_RECORD_WAIT_S", 0.0)
    def test_after_a_wait_that_found_no_burst_a_refused_goal_is_an_error_again(self):
        out = io.StringIO()
        client = FakeClient(refuse_from=8)                      # no record: nothing was parked... yet a goal
        t = self.make_target(client)                            # is refused from the 8th read on
        with contextlib.redirect_stdout(out), self.assertRaisesRegex(RuntimeError, "failed/cancelled"):
            t.hold_orbit()
        self.assertEqual(out.getvalue().count(NO_BURST_LINE), 1)   # said once, not on every pass
        self.assertNotIn(BURST_LINE, out.getvalue())

    @patch.object(balloon, "BURST_RECORD_WAIT_S", 0.0)
    def test_a_burst_on_a_later_approach_after_the_wait_ran_out_is_reported_with_its_own_time(self):
        # First approach: within 3 m, nothing bursts, the balloon is thrown off its reference and
        # flies back (struck_at is cleared). Second approach: the real burst. Its line carries this
        # approach's time, and the record read after "back on the reference" is no TypeError.
        out = io.StringIO()
        off = (STANDOFF[0] + 3.0, STANDOFF[1], STANDOFF[2])
        client = FakeClient(collision=burst_record(), collision_after=40, balloon_path={6: off, 7: off})
        t = self.make_target(client)
        thread, result = hold_orbit_in_a_thread(t, out)
        wait_for(out, BURST_LINE)
        t.stop.set()
        thread.join(3.0)
        self.assertEqual(result, [None])
        text = out.getvalue()
        self.assertLess(text.index(STRUCK_LINE), text.index(NO_BURST_LINE))
        self.assertLess(text.index(NO_BURST_LINE), text.index(BACK_LINE))
        self.assertLess(text.index(BACK_LINE), text.index(BURST_LINE))
        self.assertGreater(stamped_time(text, BURST_LINE), stamped_time(text, STRUCK_LINE) + 0.5)

    def test_duration_still_ends_a_burst_run(self):
        # A hand run's --duration is a time limit: once it has passed, the script ends even after a
        # burst (the mission never passes it: it stops the script instead). And when the record came
        # after proximity was counted, remaining time uses the current elapsed time without double-counting.
        out = io.StringIO()
        client = FakeClient(collision=burst_record())
        t = self.make_target(client, duration=0.3)           # the record at the first pass: t = 0.05 s
        thread, result = hold_orbit_in_a_thread(t, out)
        thread.join(4.0)
        self.assertEqual(result, [None])                     # ended by the duration: 0.25 s after the burst
        self.assertIn(BURST_LINE, out.getvalue())
        t2 = self.make_target(FakeClient(), duration=1.0)
        started = time.monotonic()
        with contextlib.redirect_stdout(io.StringIO()):
            self.assertTrue(t2.burst_confirmed(0.2, elapsed=1.1))   # already past duration -> exits immediately
        self.assertLess(time.monotonic() - started, 0.2)

    @patch.object(balloon, "BURST_RECORD_WAIT_S", 0.0)
    def test_a_burst_after_wait_expiry_without_leaving_the_envelope_uses_current_time(self):
        # Near-miss stays within 2 m (struck_at stays non-None) until wait expires (burst_wait_until is None),
        # then a later real burst record logs the current elapsed time rather than stale struck_at.
        out = io.StringIO()
        client = FakeClient(collision=burst_record(), collision_after=20)
        t = self.make_target(client)
        thread, result = hold_orbit_in_a_thread(t, out)
        wait_for(out, BURST_LINE)
        t.stop.set()
        thread.join(3.0)
        self.assertEqual(result, [None])
        text = out.getvalue()
        self.assertIn(NO_BURST_LINE, text)
        self.assertNotIn(BACK_LINE, text)
        self.assertGreater(stamped_time(text, BURST_LINE), stamped_time(text, STRUCK_LINE) + 0.5)

    def test_other_modes_keep_flying_the_reference_after_the_strike(self):
        out = io.StringIO()
        client = FakeClient(collision=burst_record())       # the record of a hit, as any mode gives it
        t = self.make_target(client, burst=False)
        self.stop_after_commands(t, client, 200)
        with contextlib.redirect_stdout(out):
            self.assertIsNone(t.hold_orbit())
        self.assertGreaterEqual(len(client.commands), 200)
        self.assertIn(STRUCK_LINE, out.getvalue())
        self.assertNotIn(BURST_LINE, out.getvalue())
        self.assertNotIn(NO_BURST_LINE, out.getvalue())
        self.assertNotIn("left motion envelope", out.getvalue())
        self.assertNotIn("motion collision", out.getvalue())

    def test_a_non_interceptor_collision_before_strike_still_aborts_in_burst_mode(self):
        client = FakeClient(step=0.0, collision=record(True, STRIKE_TIME, "Tree"))
        t = self.make_target(client)
        with self.assertRaisesRegex(RuntimeError, "balloon motion collision with Tree"):
            t.hold_orbit()

    @patch.object(balloon, "BURST_RECORD_WAIT_S", 0.2)
    def test_orbit_pass_without_contact_keeps_flying_the_reference(self):
        # An orbiting balloon in Burst mode passed within 3 m without touching: no velocity goal
        # is withheld, so the balloon keeps moving on its orbit without logging "back on the orbit reference".
        out = io.StringIO()
        client = FakeClient(step=5.0, balloon_path=lambda loops: balloon.orbit_start_reference(
            STANDOFF, 5.0, 2.5, max(0.0, (loops - 1) * 0.05))[0])
        t = self.make_target(client, motion="orbit", orbit_radius=5.0, orbit_speed=2.5)
        t.fly_leg = lambda goal: None
        thread, result = hold_orbit_in_a_thread(t, out)
        wait_for(out, NO_BURST_LINE)
        t.stop.set()
        thread.join(3.0)
        self.assertEqual(result, [None])
        self.assertIn(STRUCK_LINE, out.getvalue())
        self.assertNotIn("back on the orbit reference", out.getvalue())
        self.assertNotIn(BURST_LINE, out.getvalue())

    def test_run_parks_and_closes_client_after_a_burst(self):
        client = FakeClient(collision=burst_record())
        client.client = SimpleNamespace(close=Mock())
        t = self.make_target(client, reset=True)
        t.reset_to_spawn = Mock()
        t.fly_to_standoff = Mock()
        out = io.StringIO()
        with contextlib.redirect_stdout(out), patch.object(balloon, "park_target") as park_mock:
            thread = threading.Thread(target=t.run, daemon=True)
            thread.start()
            wait_for(out, BURST_LINE)
            t.stop.set()
            thread.join(3.0)
        park_mock.assert_called_once_with(client)
        client.client.close.assert_called_once_with()

    def test_constructor_survives_unreadable_settings_and_reads_burst_from_settings(self):
        client = Mock()
        client.simGetVehiclePose.return_value = SimpleNamespace(position=vec())
        client.simGetObjectPose.return_value = SimpleNamespace(position=vec(8.0, 0.0, -1.5))
        client.isApiControlEnabled.side_effect = [True, False]
        client.simGetGroundTruthKinematics.return_value = SimpleNamespace(linear_velocity=vec())
        args = SimpleNamespace(host="127.0.0.1", rpc_port=41451, x=60.0, y=36.0, z=-45.0)
        with patch.object(balloon.airsim, "MultirotorClient", return_value=client), \
                patch.object(balloon, "park_target"):
            client.getSettingsString.return_value = "not json"
            out = io.StringIO()
            with contextlib.redirect_stdout(out):
                t = balloon.BalloonTarget(args)
            self.assertFalse(t.burst_mode)
            self.assertIn("could not read the simulator's settings", out.getvalue())
            client.getSettingsString.return_value = "null"
            out2 = io.StringIO()
            with contextlib.redirect_stdout(out2):
                t_null = balloon.BalloonTarget(args)
            self.assertFalse(t_null.burst_mode)
            self.assertIn("could not read the simulator's settings", out2.getvalue())
            client.getSettingsString.return_value = '{"FastPhysicsEngine":{"SoftTarget":{"ContactMode":"Burst"}}}'
            t2 = balloon.BalloonTarget(args)
            self.assertTrue(t2.burst_mode)


if __name__ == "__main__":
    unittest.main(verbosity=2)
