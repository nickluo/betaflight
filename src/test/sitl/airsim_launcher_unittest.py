#!/usr/bin/env python3
"""Offline Camera8 launcher and monotonic-vision regression checks."""

import math
import itertools
from types import SimpleNamespace
import unittest
from unittest.mock import MagicMock, Mock, patch

import cosysairsim as airsim
import numpy as np
from builtin_interfaces.msg import Time

from airsim_launcher import (AirsimLauncher, HandHeldLaunch, held_attitude, held_angles,
                             image_position, launcher_angles, move_actor, quaternion_rpy, rotate)
from airsim_tracker.airsim_tracker_node import AirSimTrackerNode
from airsim_tracker.target_los import TargetLosEstimator


class LauncherTest(unittest.TestCase):
    def test_plus_ten_aim_aligns_camera_through_platform_pitch(self):
        position, target = (8, 0, -2), (78, 0, -47)
        yaw, pitch, elevation = launcher_angles(position, target, 10)
        camera_axis = rotate(quaternion_rpy(0, pitch, yaw),
                             rotate(quaternion_rpy(0, math.radians(80), 0), (1, 0, 0)))
        delta = tuple(t-p for p, t in zip(position, target))
        expected = tuple(v/math.hypot(*delta) for v in delta)
        np.testing.assert_allclose(camera_axis, expected, atol=1e-8)
        self.assertAlmostEqual(pitch, elevation-math.radians(80))

    def test_unreachable_launcher_tilt_is_rejected(self):
        with self.assertRaisesRegex(RuntimeError, "beyond 65"):
            launcher_angles((0, 0, 0), (70, 0, 0), 10)

    def test_verified_unchanged_ue_transform_is_not_an_actuator_failure(self):
        client = Mock()
        pose = airsim.Pose(airsim.Vector3r(1, 2, 3), quaternion_rpy(0, .5, 0))
        client.simSetObjectPose.return_value = False
        client.simGetObjectPose.return_value = pose
        move_actor(client, "BFLauncher_Tray", pose)

    def test_failed_ue_transform_cannot_be_hidden_as_a_noop(self):
        client = Mock()
        client.simSetObjectPose.return_value = False
        client.simGetObjectPose.return_value = airsim.Pose(airsim.Vector3r(20, 0, 0))
        with self.assertRaisesRegex(RuntimeError, "did not reach"):
            move_actor(client, "BFLauncher_Tray", airsim.Pose(airsim.Vector3r()))

    def make_launcher(self):
        client = Mock()
        client.simListSceneObjects.return_value = []
        client.simListAssets.return_value = ["EditorCube"]
        client.simGetObjectPose.return_value = airsim.Pose(
            airsim.Vector3r(0, 0, 0), quaternion_rpy(0, 0, math.pi/2))
        client.simGetVehiclePose.return_value = airsim.Pose(airsim.Vector3r())
        client.simSpawnObject.side_effect = lambda name, *args: name
        client.simRunConsoleCommand.return_value = True
        return AirsimLauncher(client, "127.0.0.1", 41451), client

    def test_spawn_is_relative_to_camera_heading_and_mesh_size_is_normalized(self):
        launcher, client = self.make_launcher()
        self.assertAlmostEqual(launcher.ground_xy[0], 0)
        self.assertAlmostEqual(launcher.ground_xy[1], 8)
        launcher.build(0)
        call = client.simSpawnObject.call_args_list[0]
        self.assertEqual(call.args[1], "EditorCube")
        self.assertAlmostEqual(call.args[3].x_val, 2.2/2.56)
        self.assertTrue(launcher.pinned)
        client.simRunConsoleCommand.assert_called_with("airsim.LauncherLock.Copter 1")

    def test_release_restores_physics_before_reporting_released(self):
        launcher, client = self.make_launcher()
        launcher.build(0)
        launcher.release()
        client.simRunConsoleCommand.assert_called_with("airsim.LauncherLock.Copter 0")
        self.assertFalse(launcher.pinned)
        self.assertTrue(launcher.released)

    def test_missing_physical_constraint_prevents_mounted_operation(self):
        launcher, client = self.make_launcher()
        client.simRunConsoleCommand.return_value = False
        with self.assertRaisesRegex(RuntimeError, "no virtual launcher constraint"):
            launcher.build(0)
        client.simSetKinematics.assert_not_called()

    def test_stowed_landing_saddle_is_centered_under_launch_home(self):
        launcher, client = self.make_launcher()
        launcher.build(0)
        # Saddle rests flush on Tray top (pivot_z - 0.06 m) and reaches -0.61 m along tray normal
        saddle_spawn = next(c for c in client.simSpawnObject.call_args_list if c.args[0] == "BFLauncher_Saddle")
        saddle_z = saddle_spawn.args[2].position.z_val
        saddle_h = saddle_spawn.args[3].z_val * launcher.mesh_edge_m
        self.assertAlmostEqual(saddle_z + saddle_h / 2.0, launcher.pivot[2] - 0.06, places=6)
        self.assertAlmostEqual(saddle_z - saddle_h / 2.0, launcher.pivot[2] - 0.61, places=6)
        launcher.position = (.4, 8.2, -2)
        launcher.stow()
        name, pose = client.simSetObjectPose.call_args.args[:2]
        self.assertEqual(name, "BFLauncher_Saddle")
        self.assertEqual((pose.position.x_val, pose.position.y_val), launcher.position[:2])
        self.assertAlmostEqual(pose.position.z_val + saddle_h / 2.0, launcher.pivot[2] - 0.06, places=6)
        self.assertAlmostEqual(pose.position.z_val - saddle_h / 2.0, launcher.pivot[2] - 0.61, places=6)
        self.assertEqual(pose.orientation.x_val, 0)
        self.assertEqual(pose.orientation.y_val, 0)
        self.assertTrue(launcher.stowed)

    def test_spawn_frame_is_remeasured_after_reset_fall_settles(self):
        launcher, client = self.make_launcher()
        client.simGetVehiclePose.return_value = airsim.Pose(airsim.Vector3r(8, 4, -.2))
        client.simGetObjectPose.return_value = airsim.Pose(airsim.Vector3r(8, 4, 0))
        launcher.refresh_spawn_offset()
        self.assertAlmostEqual(launcher.spawn_offset[2], .2)
        client.simGetObjectPose.return_value = airsim.Pose(airsim.Vector3r(8, 4, -.2))
        launcher.refresh_spawn_offset()
        self.assertEqual(launcher.spawn_offset, (0, 0, 0))

    @patch("airsim_launcher.time.monotonic", side_effect=itertools.count(1, .05))
    def test_launcher_tracks_moving_target_without_changing_fixed_camera_aim(self, _clock):
        launcher, client = self.make_launcher()
        launcher.build(0)
        for y in range(120):
            launcher.aim_at((70, 8 + y * .02, -45))
        first_yaw, first_pitch = launcher.yaw, launcher.pitch
        for y in range(120):
            launcher.aim_at((70, 12 - y * .02, -43))
        self.assertNotEqual(launcher.yaw, first_yaw)
        self.assertNotEqual(launcher.pitch, first_pitch)
        desired, *_ = launcher_angles(launcher.position, (70, 9.62, -43), 10)
        self.assertLess(abs(launcher.yaw - desired), .05)
        self.assertEqual(launcher.aim_pitch_deg, 10)
        q_aim = quaternion_rpy(0, launcher.pitch, launcher.yaw)
        tray_calls = [c.args[1] for c in client.simSetObjectPose.call_args_list if c.args[0] == "BFLauncher_Tray"]
        saddle_calls = [c.args[1] for c in client.simSetObjectPose.call_args_list if c.args[0] == "BFLauncher_Saddle"]
        self.assertGreater(len(tray_calls), 0)
        self.assertEqual(len(tray_calls), len(saddle_calls))
        expected_saddle = tuple(p + d for p, d in zip(launcher.pivot, rotate(q_aim, (0, 0, -launcher.SADDLE_OFFSET))))
        np.testing.assert_allclose(
            (saddle_calls[-1].position.x_val, saddle_calls[-1].position.y_val, saddle_calls[-1].position.z_val),
            expected_saddle, atol=1e-6)
        np.testing.assert_allclose(
            (saddle_calls[-1].orientation.x_val, saddle_calls[-1].orientation.y_val,
             saddle_calls[-1].orientation.z_val, saddle_calls[-1].orientation.w_val),
            (q_aim.x_val, q_aim.y_val, q_aim.z_val, q_aim.w_val), atol=1e-6)
        launcher.release()
        client.simSetKinematics.reset_mock()
        with self.assertRaisesRegex(RuntimeError, "after release"):
            launcher.aim_at((70, 20, -45))
        client.simSetKinematics.assert_not_called()


class HandHeldTest(unittest.TestCase):
    @staticmethod
    def direction(elevation_deg, bearing_deg=0.0):
        e, b = math.radians(elevation_deg), math.radians(bearing_deg)
        return (math.cos(e) * math.cos(b), math.cos(e) * math.sin(b), -math.sin(e))

    def test_a_steady_hand_reduces_to_the_auto_aim(self):
        for elevation, bearing in ((37.0, 0.0), (20.0, 40.0), (55.0, -170.0)):
            with self.subTest(elevation=elevation, bearing=bearing):
                target = self.direction(elevation, bearing)
                yaw, pitch, _ = launcher_angles((0, 0, 0), target, 10)
                hand = HandHeldLaunch(0, 0, 0, 0, seed=1)
                held = held_angles((0, 0, 0), target, 10, hand)
                self.assertAlmostEqual(math.degrees(held[0]), math.degrees(yaw), places=6)
                self.assertAlmostEqual(math.degrees(held[1]), math.degrees(pitch), places=6)
                self.assertEqual(held[2], 0)

    def test_the_balloon_sits_where_the_hand_holds_it_in_the_image(self):
        target = self.direction(37.0)
        for up, left, roll in ((9.0, 3.5, 0), (9.0, 3.5, 19), (7.3, 0.6, 0), (0, 0, 19),
                               (-5, -4, 30), (9.0, 3.5, -19)):
            with self.subTest(up=up, left=left, roll=roll):
                yaw, pitch, held_roll = held_attitude(target, 10, math.radians(up), math.radians(left),
                                                      math.radians(roll))
                self.assertAlmostEqual(math.degrees(held_roll), roll, places=9)
                shown = image_position(yaw, pitch, held_roll, target, 10)
                self.assertAlmostEqual(math.degrees(shown[0]), up, places=6)
                self.assertAlmostEqual(math.degrees(shown[1]), left, places=6)

    def test_the_held_pitch_is_the_representation_near_level_at_every_balloon_height(self):
        # Ry(theta + 2*pi) is the same rotation, but a pitch of +302 deg is no pitch: the tilt
        # guard and the 20 deg/s ramp need the representative next to the level attitude. The
        # wrap used to begin at up = atan(cos(left)*tan(aim_pitch)) = 9.98 deg, one degree above
        # the first real launch.
        tolerance = None
        for elevation in (25.0, 31.4, 38.0):
            for up in (9.0, 9.9, 10.0, 10.5, 12.0, 13.0):
                for left in (3.5, -6.0):
                    with self.subTest(elevation=elevation, up=up, left=left):
                        target = self.direction(elevation)
                        want_up, want_left = math.radians(up), math.radians(left)
                        raw_yaw, raw_pitch, raw_roll = held_attitude(
                            target, 10, want_up, want_left, math.radians(19))
                        self.assertLess(abs(math.degrees(raw_pitch)), 90)   # near level
                        shown = image_position(raw_yaw, raw_pitch, raw_roll, target, 10)
                        self.assertAlmostEqual(math.degrees(shown[0]), up, places=6)
                        self.assertAlmostEqual(math.degrees(shown[1]), left, places=6)
                        # and the launcher accepts it while its tilt stays inside the limit
                        tilt = math.degrees(math.acos(math.cos(raw_pitch) * math.cos(raw_roll)))
                        hand = HandHeldLaunch(up, left, 19, 0, seed=1)
                        if tilt <= 65:
                            yaw, pitch, roll = held_angles((0, 0, 0), target, 10, hand)
                            self.assertAlmostEqual(math.degrees(pitch), math.degrees(raw_pitch), places=6)

    def test_the_tilt_guard_is_the_launchers_tilt_not_its_pitch(self):
        # Roll adds to the tilt (acos(cos pitch * cos roll)): a pitch just inside the limit is
        # outside it once the craft is rolled, and the arming check (small_angle) sees the tilt.
        hand = HandHeldLaunch(9, 0, 30, 0, seed=1)
        with self.assertRaisesRegex(RuntimeError, "tilt of .* beyond 65"):
            held_angles((0, 0, 0), self.direction(21.0), 10, hand)

    def test_roll_swings_the_camera_across_the_balloon_so_the_craft_is_turned(self):
        # One axis above the nose: rolling the craft aims the camera sideways, and holding the
        # balloon at the same place in the image then needs the craft itself yawed and pitched.
        target = self.direction(37.0)
        level = held_attitude(target, 10, 0, 0, 0)
        rolled = held_attitude(target, 10, 0, 0, math.radians(19))
        self.assertLess(math.degrees(rolled[0]), math.degrees(level[0]) - 10)
        self.assertGreater(math.degrees(rolled[1]), math.degrees(level[1]) + 1)

    def test_a_roll_the_camera_axis_cannot_reach_with_the_balloon_there_away_is_refused(self):
        with self.assertRaisesRegex(RuntimeError, "cannot show a balloon"):
            held_attitude(self.direction(60.0), 10, 0, 0, math.radians(60))

    def test_sway_is_the_rms_rate_asked_for_per_axis_and_reproducible(self):
        hand = HandHeldLaunch(tremor_dps=3.0, seed=7)
        replay = HandHeldLaunch(tremor_dps=3.0, seed=7)
        self.assertEqual(hand.terms, replay.terms)
        self.assertNotEqual(hand.terms, HandHeldLaunch(tremor_dps=3.0, seed=8).terms)
        n, span, dt = 40000, 120.0, 120.0 / 40000
        squares = [0.0, 0.0, 0.0]
        previous = hand.sway(0.0)
        for i in range(1, n + 1):
            sway = hand.sway(i * dt)
            for k in range(3):
                squares[k] += ((sway[k] - previous[k]) / dt) ** 2
            previous = sway
        for k in range(3):
            self.assertAlmostEqual(math.degrees(math.sqrt(squares[k] / n)), 3.0, delta=.15)

    def test_a_steady_hand_has_no_sway_and_every_flight_gets_a_new_seed(self):
        steady = HandHeldLaunch(tremor_dps=0)
        for t in (0, .37, 4.1):
            self.assertEqual(steady.sway(t), (0, 0, 0))
        first, second = HandHeldLaunch(), HandHeldLaunch()
        self.assertNotEqual(first.seed, second.seed)
        self.assertEqual(first.description()["target_up_deg"], 9.0)
        self.assertAlmostEqual(first.target_offset_deg(), math.hypot(9.0, 3.5))

    def test_no_value_is_the_first_real_launch(self):
        # the mission's options default to None so it can tell an option set without
        # --handheld-launcher from one left alone; None must still mean the defaults
        hand = HandHeldLaunch(None, None, None, None, None)
        self.assertEqual((hand.target_up_deg, hand.target_left_deg, hand.roll_deg, hand.tremor_dps),
                         (9.0, 3.5, 19.0, 2.0))
        self.assertIsNotNone(hand.seed)


class HandHeldLauncherTest(unittest.TestCase):
    """The launcher itself, held: what it commands the craft and the platform."""

    @staticmethod
    def make_held(seed=3, tremor=0.0):
        client = Mock()
        client.simListSceneObjects.return_value = []
        client.simListAssets.return_value = ["EditorCube"]
        client.simGetObjectPose.return_value = airsim.Pose(
            airsim.Vector3r(0, 0, 0), quaternion_rpy(0, 0, 0))
        client.simGetVehiclePose.return_value = airsim.Pose(airsim.Vector3r())
        client.simSpawnObject.side_effect = lambda name, *args: name
        client.simRunConsoleCommand.return_value = True
        hand = HandHeldLaunch(9.0, 3.5, 19.0, tremor, seed=seed)
        launcher = AirsimLauncher(client, "127.0.0.1", 41451, aim_pitch_deg=10.0, handheld=hand)
        launcher.build(0)
        return launcher, client, hand

    @staticmethod
    def held_pose(client, launcher, target):
        """(what the last command shows the balloon, the craft's (roll, pitch, yaw)) of the craft."""
        state = client.simSetKinematics.call_args.args[0]
        q = state.orientation
        roll = math.atan2(2 * (q.w_val*q.x_val + q.y_val*q.z_val), 1 - 2*(q.x_val**2 + q.y_val**2))
        pitch = math.asin(max(-1.0, min(1.0, 2 * (q.w_val*q.y_val - q.z_val*q.x_val))))
        yaw = math.atan2(2 * (q.w_val*q.z_val + q.x_val*q.y_val), 1 - 2*(q.y_val**2 + q.z_val**2))
        local = (state.position.x_val, state.position.y_val, state.position.z_val)
        world = tuple(p + o for p, o in zip(local, launcher.spawn_offset))
        direction = tuple(t - p for t, p in zip(target, world))
        shown = image_position(yaw, pitch, roll, direction, 10)          # (yaw, pitch, roll)
        return shown, (roll, pitch, yaw)

    @patch("airsim_launcher.time.monotonic", side_effect=itertools.count(1, .025))
    def test_the_held_craft_is_rolled_and_the_balloon_kept_off_the_axis(self, _clock):
        launcher, client, hand = self.make_held(seed=3)
        target = (70.0, 9.62, -43.0)
        for _ in range(400):                     # the platform turns at 20 deg/s: let it arrive,
            launcher.aim_at(target)              # and leave the 5 s rms window entirely to it
        shown, angles = self.held_pose(client, launcher, target)
        self.assertAlmostEqual(math.degrees(shown[0]), 9.0, delta=.05)
        self.assertAlmostEqual(math.degrees(shown[1]), 3.5, delta=.05)
        self.assertAlmostEqual(math.degrees(angles[0]), 19.0, places=3)
        self.assertAlmostEqual(launcher.target_offset_deg(), math.hypot(9.0, 3.5))
        self.assertAlmostEqual(max(launcher.held_rate_rms_dps()), 0.0, places=6)
        self.assertAlmostEqual(max(launcher.sway_rate_rms_dps()), 0.0, places=6)

    @patch("airsim_launcher.time.monotonic", side_effect=itertools.count(1, .025))
    def test_the_sway_shows_in_the_commands_the_craft_receives(self, _clock):
        launcher, client, _hand = self.make_held(seed=3, tremor=3.0)
        for _ in range(400):                     # 10 s: the sway's rms over the 5 s window
            launcher.aim_at((70.0, 9.62, -43.0))
        # the hand turns the craft 3 deg/s rms per axis; with the craft pitched up, body rate
        # axes carry it differently, so the three together are what is compared
        for rates in (launcher.held_rate_rms_dps(), launcher.sway_rate_rms_dps()):
            self.assertAlmostEqual(math.sqrt(sum(r*r for r in rates)), 3 * math.sqrt(3), delta=1.2)
            self.assertGreater(min(rates), 1.0)

    def test_the_sway_starts_where_the_hand_is_not_with_a_jump(self):
        # The sway is a displacement from where the hand holds the launcher: the first command
        # must not jump the craft from build()'s level pose by sway(0) (up to ~4 deg, ~80 deg/s
        # as a one-frame rate into the FC's IMU).
        first = []
        for seed in (3, 5, 7):
            launcher, client, _hand = self.make_held(seed=seed, tremor=3.0)
            launcher.aim_at((70.0, 9.62, -43.0))
            first.append(math.degrees(launcher.commanded[0]))
            state = client.simSetKinematics.call_args.args[0]
            rate = math.degrees(math.sqrt(
                state.angular_velocity.x_val ** 2 + state.angular_velocity.y_val ** 2
                + state.angular_velocity.z_val ** 2))
            self.assertLess(rate, 40.0)               # the 20 deg/s arrival, not a 100 deg/s step
        # the same first command whatever the hand's phases: the ramp only
        for roll in first:
            self.assertAlmostEqual(roll, 1.0, places=6)

    @patch("airsim_launcher.time.monotonic", side_effect=itertools.count(1, .025))
    def test_the_sway_never_takes_the_craft_past_the_tilt_limit(self, _clock):
        # small_angle is 65 and the arming checks see the swayed attitude: one instant past it
        # can refuse the arming. Near the limit the hand's sway is clipped there, and inside it
        # it is left alone.
        launcher, client, _hand = self.make_held(seed=7, tremor=3.0)
        target = (70.0, 9.62, -36.0)                  # base tilt ~63.9 deg at this geometry
        tilts = []
        for _ in range(600):                          # 15 s: every sway phase
            launcher.aim_at(target)
            state = client.simSetKinematics.call_args.args[0]
            q = state.orientation
            roll = math.atan2(2 * (q.w_val*q.x_val + q.y_val*q.z_val), 1 - 2*(q.x_val**2 + q.y_val**2))
            pitch = math.asin(max(-1.0, min(1.0, 2 * (q.w_val*q.y_val - q.z_val*q.x_val))))
            tilts.append(math.degrees(math.acos(max(-1.0, min(1.0, math.cos(pitch) * math.cos(roll))))))
        self.assertLessEqual(max(tilts), 65.0 + 1e-9)
        self.assertGreater(max(tilts), 63.0)          # it does reach the limit, not an idle test
        self.assertLess(min(tilts), 60.0)             # and the sway is not clipped away inside

    @patch("airsim_launcher.time.monotonic", side_effect=itertools.count(1, .025))
    def test_the_sway_is_centred_on_where_the_hand_holds(self, _clock):
        # The hold's mean is the ask: the sway is the hand's motion, not its displacement from
        # wherever the slow band stood at the first command (which used to sit as an offset of a
        # degree or two under a whole hold, so a launch asked 7.3 deg up could be made at 3).
        seed = next(s for s in range(1, 200) if abs(math.degrees(HandHeldLaunch(9, 3.5, 19, 3, seed=s).sway(0)[1])) > 1.5)
        launcher, client, hand = self.make_held(seed=seed, tremor=3.0)
        means, peak = [0.0, 0.0], 0.0
        for _ in range(4800):                     # two minutes at 25 ms
            launcher.aim_at((70.0, 9.62, -43.0))
            roll, pitch = launcher.commanded[0] - launcher.roll, launcher.commanded[1] - launcher.pitch
            means[0] += roll
            means[1] += pitch
            peak = max(peak, abs(pitch))
        self.assertGreater(math.degrees(peak), 1.5)                  # the hand does sway ...
        self.assertLess(abs(math.degrees(means[0] / 4800)), .2)      # ... about where it holds: roll
        self.assertLess(abs(math.degrees(means[1] / 4800)), .2)      # ... and pitch (1.5 deg off when anchored)

    @patch("airsim_launcher.time.monotonic", side_effect=itertools.count(1, .025))
    def test_the_platform_actors_follow_the_held_pose(self, _clock):
        launcher, client, hand = self.make_held(seed=5)
        for _ in range(20):
            launcher.aim_at((70.0, 9.62, -43.0))
        state = client.simSetKinematics.call_args.args[0]
        poses = {c.args[0]: c.args[1] for c in client.simSetObjectPose.call_args_list}
        tray, saddle = poses["BFLauncher_Tray"], poses["BFLauncher_Saddle"]
        q = state.orientation
        for pose in (tray, saddle):
            self.assertAlmostEqual(pose.orientation.x_val, q.x_val, places=9)
            self.assertAlmostEqual(pose.orientation.w_val, q.w_val, places=9)
        # the saddle hangs below the pivot along the held tray's own normal
        _, angles = self.held_pose(client, launcher, (70.0, 9.62, -43.0))
        offset = rotate(quaternion_rpy(*angles), (0, 0, -launcher.SADDLE_OFFSET))
        np.testing.assert_allclose(
            (saddle.position.x_val, saddle.position.y_val, saddle.position.z_val),
            tuple(p + d for p, d in zip(launcher.pivot, offset)), atol=1e-6)

    def test_description_reports_the_hand(self):
        launcher, _client, _hand = self.make_held(seed=11)
        described = launcher.description()
        self.assertEqual(described["handheld"]["target_up_deg"], 9.0)
        self.assertEqual(described["handheld"]["seed"], 11)
        self.assertEqual(described["roll_deg"], 0.0)

    def test_an_auto_aiming_launcher_has_no_hand(self):
        client = Mock()
        client.simListSceneObjects.return_value = []
        client.simListAssets.return_value = ["EditorCube"]
        client.simGetObjectPose.return_value = airsim.Pose(airsim.Vector3r())
        client.simGetVehiclePose.return_value = airsim.Pose(airsim.Vector3r())
        client.simSpawnObject.side_effect = lambda name, *args: name
        client.simRunConsoleCommand.return_value = True
        launcher = AirsimLauncher(client, "127.0.0.1", 41451)
        self.assertIsNone(launcher.handheld)
        self.assertEqual(launcher.target_offset_deg(), 0)
        self.assertIsNone(launcher.description()["handheld"])


class MonotonicDetectionTest(unittest.TestCase):
    def test_capture_time_publication_does_not_use_latest_gimbal_prediction(self):
        tracker = SimpleNamespace(PUBLISH_PREDICTION=False)
        rotation = np.eye(3)
        stamp, actual = AirSimTrackerNode.prediction_reference(tracker, 10, rotation)
        self.assertEqual(stamp, 10)
        self.assertIs(actual, rotation)

    def test_prediction_mode_keeps_existing_fresh_gimbal_reference(self):
        rotation = np.eye(3)
        tracker = SimpleNamespace(
            PUBLISH_PREDICTION=True, camera_lock=MagicMock(), camera_history=[(9.9, rotation)],
            get_clock=Mock(return_value=SimpleNamespace(
                now=Mock(return_value=SimpleNamespace(nanoseconds=10_000_000_000)))))
        stamp, actual = AirSimTrackerNode.prediction_reference(tracker, 9.8, np.eye(3))
        self.assertEqual(stamp, 9.9)
        self.assertIs(actual, rotation)

    def make_tracker(self):
        return SimpleNamespace(
            last_detection_stamp_ns=0, detection_publisher=Mock(), los_publisher=Mock(),
            get_logger=Mock(return_value=Mock()),
            los_estimator=TargetLosEstimator(1000, (768, 480)))

    def test_duplicate_or_older_predictions_do_not_reset_valid_los(self):
        tracker = self.make_tracker()
        publish = AirSimTrackerNode.publish_detections
        publish(tracker, (760, 472, 16, 16), Time(sec=10), np.eye(3))
        first = tracker.los_estimator.previous
        for sec in (10, 9):
            publish(tracker, (760, 472, 16, 16), Time(sec=sec), np.eye(3))
        self.assertEqual(tracker.detection_publisher.publish.call_count, 1)
        self.assertIs(tracker.los_estimator.previous, first)
        publish(tracker, (760, 472, 16, 16), Time(sec=11), np.eye(3))
        self.assertEqual(tracker.detection_publisher.publish.call_count, 2)
        self.assertEqual(tracker.los_publisher.publish.call_args.args[0].header.frame_id, "camera_flu")

    def test_newer_real_loss_still_invalidates_los(self):
        tracker = self.make_tracker()
        publish = AirSimTrackerNode.publish_detections
        publish(tracker, (760, 472, 16, 16), Time(sec=10), np.eye(3))
        publish(tracker, None, Time(sec=11), None)
        self.assertIsNone(tracker.los_estimator.previous)
        self.assertEqual(tracker.los_publisher.publish.call_args.args[0].header.frame_id, "")


if __name__ == "__main__":
    unittest.main()
