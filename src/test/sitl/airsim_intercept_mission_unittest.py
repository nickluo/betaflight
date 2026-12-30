#!/usr/bin/env python3
"""Offline mission regressions; run in the sourced ROS 2/AirSim environment."""

import argparse
import contextlib
import copy
import io
import math
import itertools
import sys
import tempfile
import time
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import ANY, MagicMock, Mock, call, patch

import yaml
import cosysairsim as airsim
import airsim_balloon_target as balloon
import airsim_intercept_mission as mission

# Collision records for the balloon's hold loop (the test balloons start flying at t = 100 s).
NO_COLLISION = SimpleNamespace(has_collided=False, time_stamp=0)
INTERCEPTOR_STRIKE = SimpleNamespace(has_collided=True, time_stamp=101, object_name="Copter")


class FakeBalloon:
    """ManagedProcess stand-in for the balloon script: exits after `exit_after` liveness queries
    (never when None); exited() answers without raising, check_running() raises once it is dead."""

    def __init__(self, exit_after=None):
        self.exit_after, self.queries, self.log_path = exit_after, 0, None

    def exited(self):
        self.queries += 1
        return 1 if self.exit_after is not None and self.queries > self.exit_after else None

    def check_running(self):
        if self.exited() is not None:
            raise RuntimeError("balloon exited early (code 1)")


class InterceptMissionTest(unittest.TestCase):
    def make_mission(self):
        # 空命名空间: 任务对象自己的属性不依赖 argparse 的可选覆盖项 (2026-12-14 起没有)。
        return mission.InterceptMission(SimpleNamespace())

    def test_yaml_config_loads_typed_values_and_rejects_unknown_options(self):
        parser = argparse.ArgumentParser()
        parser.add_argument("--guidance-speed", dest="guidance_speed", type=float, default=20)
        parser.add_argument("--launcher", action=argparse.BooleanOptionalAction, default=False)
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "mission.yaml"
            path.write_text("guidance_speed: 40\nlauncher: true\n")
            values = mission.load_yaml_config(path, parser)
        self.assertEqual(values, {"guidance_speed": 40.0, "launcher": True})
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "bad.yaml"
            path.write_text("unknown_option: true\n")
            with self.assertRaisesRegex(ValueError, "unknown YAML config option"):
                mission.load_yaml_config(path, parser)

    def test_yaml_defaults_are_overridden_by_explicit_cli_values(self):
        parser = argparse.ArgumentParser()
        parser.add_argument("--guidance-speed", dest="guidance_speed", type=float, default=20)
        parser.add_argument("--launcher", action=argparse.BooleanOptionalAction, default=False)
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "mission.yaml"
            path.write_text("guidance_speed: 40\nlauncher: true\n")
            parser.set_defaults(**mission.load_yaml_config(path, parser))
        args = parser.parse_args(["--guidance-speed", "12", "--no-launcher"])
        self.assertEqual(args.guidance_speed, 12.0)
        self.assertFalse(args.launcher)

    def parse_config(self, text, overrides=()):
        with tempfile.TemporaryDirectory() as directory:
            directory = Path(directory)
            binary, eeprom = directory / "sitl.elf", directory / "eeprom.bin"
            binary.touch()
            eeprom.touch()
            config = directory / "mission.yaml"
            config.write_text(f"binary: {binary}\neeprom: {eeprom}\n{text}")
            return mission.parse_arguments(["--config", str(config), *overrides])

    def test_yaml_entrypoint_merges_all_types_and_cli_boolean_overrides(self):
        args = self.parse_config(
            "launcher: true\ninteractive: true\naim_only: true\nlauncher_overview: true\n"
            "guidance_speed: 40\nballoon_motion: orbit\nballoon_orbit_radius: 10\n"
            "balloon_orbit_speed: 5\nros_ws: ~/workspace/fpv_ws\nimg_w: 1024\n"
            "balloon_script: null\nworkdir: null\n"
            "pitch_aim: null\njoystick_args: '--invert pitch'\n",
            ["--no-launcher", "--no-interactive", "--no-launcher-overview",
             "--guidance-speed", "12", "--img-w", "800"])
        self.assertFalse(args.launcher)
        self.assertFalse(args.interactive)
        self.assertFalse(args.launcher_overview)
        self.assertTrue(args.aim_only)
        self.assertEqual(args.guidance_speed, 12)
        self.assertEqual(args.img_w, 800)
        self.assertEqual(args.balloon_motion, "orbit")
        self.assertEqual(args.balloon_orbit_speed, 5)
        self.assertEqual(args.ros_ws, (Path.home() / "workspace/fpv_ws").resolve())
        self.assertIsNone(args.balloon_script)
        self.assertIsNone(args.workdir)
        self.assertIsNone(args.pitch_aim)
        self.assertEqual(args.joystick_args, "--invert pitch")
        self.assertEqual(args.rpc_port, 41451)

    def test_yaml_schema_errors_fail_without_starting_a_mission(self):
        invalid = ["launcher: 'false'", "img_w: 2.5", "img_h: true", "host: 123",
                   "guidance_speed: false", "guidance_speed: .nan", "rpc_wait: null",
                   "balloon_motion: wobble", "joystick_args: []", "config: other.yaml",
                   "help: true", "99: bad", "eeprom: null", "guidance_speed: nope"]
        for text in invalid:
            with self.subTest(text=text), contextlib.redirect_stderr(io.StringIO()), \
                    self.assertRaises(SystemExit) as error, patch.object(mission, "InterceptMission") as run:
                self.parse_config(text)
            self.assertEqual(error.exception.code, 2)
            run.assert_not_called()

    def test_yaml_empty_mapping_and_bad_documents(self):
        parser = argparse.ArgumentParser()
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "mission.yaml"
            for text in ("", "# empty\n", "{}"):
                path.write_text(text)
                self.assertEqual(mission.load_yaml_config(path, parser), {})
            for text in ("- not-a-mapping", "hello", "value: [unterminated"):
                path.write_text(text)
                with self.subTest(text=text), self.assertRaises(ValueError):
                    mission.load_yaml_config(path, parser)
            with self.assertRaisesRegex(ValueError, "cannot read YAML"):
                mission.load_yaml_config(path.with_name("missing.yaml"), parser)

    def test_no_config_preserves_cli_defaults_and_required_binary(self):
        with tempfile.TemporaryDirectory() as directory:
            binary = Path(directory) / "sitl.elf"
            binary.touch()
            args = mission.parse_arguments(["--binary", str(binary), "--eeprom", str(binary)])
        self.assertEqual(args.guidance_speed, 20)
        self.assertEqual(args.balloon_motion, "hover")
        self.assertFalse(args.launcher)
        self.assertFalse(args.interactive)
        self.assertIsNone(args.config)
        with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit) as error:
            mission.parse_arguments([])
        self.assertEqual(error.exception.code, 2)

    def test_packaged_yaml_loads_with_cli_overrides(self):
        config = Path(mission.__file__).with_suffix(".yaml")
        with tempfile.TemporaryDirectory() as directory:
            binary = Path(directory) / "sitl.elf"
            binary.touch()
            args = mission.parse_arguments([
                "--guidance-speed", "10", "--config", str(config), "--binary", str(binary),
                "--eeprom", str(binary), "--no-interactive", "--aim-only"])
        self.assertEqual(args.guidance_speed, 10)
        self.assertEqual(args.balloon_orbit_speed, 5)
        self.assertTrue(args.launcher)
        self.assertFalse(args.interactive)
        self.assertTrue(args.aim_only)
        self.assertIsNone(args.pitch_aim)        # the bridge yaml's: not passed, not calibrated

    def test_yaml_uses_existing_range_and_mode_validation(self):
        # A YAML value goes through the same checks as a command-line one. The limits are the
        # parser's: closing speed up to 80 m/s (commit 59b9397b4), orbit radius up to 100 m and orbit
        # speed up to 50 m/s (commit 6c067f863); beyond them the run is refused with exit code 2
        # before anything starts.
        def exit_code(text):
            with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit) as error:
                self.parse_config(text)
            return error.exception.code

        for text in ("guidance_speed: 81", "guidance_speed: 0", "balloon_orbit_speed: 51",
                     "balloon_orbit_radius: 101", "rpc_wait: 0",
                     "interactive: true\naim_only: true", "launcher: true\npitch_aim: -5"):
            with self.subTest(text=text):
                self.assertEqual(exit_code(text), 2)
        # ...and the limits themselves, and the values between the old and the new ones, are accepted
        for text, key, value in (("guidance_speed: 80", "guidance_speed", 80.0),
                                 ("guidance_speed: 41", "guidance_speed", 41.0),
                                 ("balloon_orbit_speed: 50", "balloon_orbit_speed", 50.0),
                                 ("balloon_orbit_speed: 6", "balloon_orbit_speed", 6.0),
                                 ("balloon_orbit_radius: 100", "balloon_orbit_radius", 100.0)):
            with self.subTest(text=text):
                self.assertEqual(getattr(self.parse_config(text), key), value)
        # ...and with a launcher, a pitch_aim equal to the bridge yaml's is accepted and dropped
        # (the yaml's value is the one the launcher is laid out for: not passed, not calibrated)
        yaml_pitch_aim = mission.bridge_gimbal_pitch_aim(Path(mission.__file__).resolve().parents[3] / ".." / "fpv_ws")
        self.assertIsNotNone(yaml_pitch_aim, "the bridge yaml must be readable for this check")
        args = self.parse_config(f"launcher: true\npitch_aim: {yaml_pitch_aim}")
        self.assertIsNone(args.pitch_aim)
        self.assertTrue(args.launcher)

    def test_yaml_path_expansion_precedes_file_validation(self):
        with tempfile.TemporaryDirectory(dir=Path.home()) as directory:
            directory = Path(directory)
            binary = directory / "sitl.elf"
            binary.touch()
            shorthand = f"~/{directory.name}/sitl.elf"
            config = directory / "mission.yaml"
            config.write_text(f"binary: {shorthand}\neeprom: {shorthand}\n")
            args = mission.parse_arguments(["--config", f"~/{directory.name}/mission.yaml"])
        self.assertEqual(args.binary, binary.resolve())
        self.assertEqual(args.eeprom, binary.resolve())

    def test_main_runs_with_merged_yaml_parameters(self):
        with tempfile.TemporaryDirectory() as directory:
            binary = Path(directory) / "sitl.elf"
            binary.touch()
            config = Path(directory) / "mission.yaml"
            config.write_text(f"binary: {binary}\neeprom: {binary}\nguidance_speed: 40\n")
            with patch.object(sys, "argv", ["mission", "--config", str(config),
                                           "--guidance-speed", "25"]), \
                    patch.object(mission, "InterceptMission") as runner:
                runner.return_value.run.return_value = 0
                self.assertEqual(mission.main(), 0)
                self.assertEqual(runner.call_args.args[0].guidance_speed, 25)
                runner.return_value.run.assert_called_once_with()

    def test_mission_provisions_the_verified_sitl_rate_profile(self):
        self.assertIn("profile 0", mission.SITL_CONFIG_BASE)
        self.assertIn("set simplified_pids_mode = OFF", mission.SITL_CONFIG_BASE)
        for axis, gains in (("roll", (37, 62, 22, 95)),
                            ("pitch", (32, 57, 22, 84)),
                            ("yaw", (10, 0, 0, 8))):
            for term, gain in zip("pidf", gains):
                self.assertIn(f"set {term}_{axis} = {gain}", mission.SITL_CONFIG_BASE)

    def test_mission_and_standalone_rescue_share_simulator_profile(self):
        for line in mission.SIM_RESCUE_CONFIG:
            self.assertIn(line, mission.SITL_CONFIG_BASE)

    def test_controller_profile_is_independent_of_balloon_motion(self):
        base = dict(guidance_speed=20.0)
        hover = {"balloon_motion": "hover", **base}
        orbit = {"balloon_motion": "orbit", **base}

        def parameters():
            return {"controller": {"v_pn_ref": 12.0, "terminal_speed_floor": 11.0,
                                   "visual_speed_floor": 2.6, "lateral_decay_floor": .4},
                    "estimation": {}, "control": {}, "physics": {}}
        hover_params, orbit_params = parameters(), parameters()
        mission.apply_interceptor_profile(hover_params, SimpleNamespace(**hover))
        mission.apply_interceptor_profile(orbit_params, SimpleNamespace(**orbit))
        self.assertEqual(hover_params, orbit_params)
        self.assertEqual(hover_params["controller"]["terminal_speed_floor"], 11.0)
        self.assertEqual(hover_params["controller"]["visual_speed_floor"], 2.6)
        self.assertEqual(hover_params["controller"]["v_des"], 20.0)

    def test_rate_profile_is_verified_from_firmware_not_only_cli_text(self):
        test = self.make_mission()
        test.msp_request = Mock(return_value=bytes([37, 62, 22, 32, 57, 22, 10, 0, 0]))
        test.verify_rate_profile()
        self.assertEqual(test.report["flight_controller_rate_pid"]["yaw"], {"p": 10, "i": 0, "d": 0})
        test.msp_request.return_value = bytes([45, 80, 30, 47, 84, 34, 45, 80, 0])
        with self.assertRaisesRegex(RuntimeError, "rate profile did not load"):
            test.verify_rate_profile()

    def test_fc_cli_lines_are_provisioned_after_the_mission_configuration(self):
        test = self.make_mission()
        test.launcher, test.geo_origin = None, None
        self.assertEqual(test.fc_config_lines(), list(mission.SITL_CONFIG_BASE))
        test.args = SimpleNamespace(fc_cli=["feature -AIRMODE", "set blackbox_device = VIRTUAL"])
        lines = test.fc_config_lines()
        self.assertEqual(lines[:len(mission.SITL_CONFIG_BASE)], list(mission.SITL_CONFIG_BASE))
        self.assertEqual(lines[len(mission.SITL_CONFIG_BASE):],
                         ["feature -AIRMODE", "set blackbox_device = VIRTUAL"])

    def test_fc_cli_repeats_keep_their_order_and_are_whitespace_normalised(self):
        self.assertEqual(mission.normalize_fc_cli(["  set   p_yaw = 28 ", "feature   -AIRMODE",
                                                   "set i_yaw=46"]),
                         ["set p_yaw = 28", "feature -AIRMODE", "set i_yaw=46"])
        self.assertEqual(mission.normalize_fc_cli("feature -AIRMODE"), ["feature -AIRMODE"])
        self.assertEqual(mission.normalize_fc_cli([]), [])

    def test_fc_cli_rejects_anything_but_configuration_lines(self):
        for bad in ("", "   ", "defaults", "save", "reboot", "get p_roll", "diff", "status",
                    "profile 1", "# feature -AIRMODE", ["set p_yaw = 28", "defaults"]):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                mission.normalize_fc_cli(bad)
        with tempfile.TemporaryDirectory() as directory, \
                contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit) as error, \
                patch.object(mission, "InterceptMission") as run:
            binary = Path(directory) / "sitl.elf"
            binary.touch()
            mission.parse_arguments(["--binary", str(binary), "--eeprom", str(binary),
                                     "--fc-cli", "defaults"])
        self.assertEqual(error.exception.code, 2)
        run.assert_not_called()

    def test_fc_cli_changes_the_rate_profile_the_mission_verifies(self):
        with tempfile.TemporaryDirectory() as directory:
            binary = Path(directory) / "sitl.elf"
            binary.touch()
            args = mission.parse_arguments(
                ["--binary", str(binary), "--eeprom", str(binary),
                 "--fc-cli", "set p_yaw = 28", "--fc-cli", "set i_yaw=46"])
            self.assertEqual(args.fc_cli, ["set p_yaw = 28", "set i_yaw=46"])
        self.assertEqual(mission.expected_rate_pid(mission.SITL_CONFIG_BASE),
                         [37, 62, 22, 32, 57, 22, 10, 0, 0])
        self.assertEqual(mission.expected_rate_pid([*mission.SITL_CONFIG_BASE, *args.fc_cli]),
                         [37, 62, 22, 32, 57, 22, 28, 46, 0])   # the later line wins
        test = self.make_mission()
        test.args = args
        test.msp_request = Mock(return_value=bytes([37, 62, 22, 32, 57, 22, 28, 46, 0]))
        test.verify_rate_profile()
        self.assertEqual(test.report["flight_controller_rate_pid"]["yaw"], {"p": 28, "i": 46, "d": 0})
        test.msp_request = Mock(return_value=bytes([37, 62, 22, 32, 57, 22, 10, 0, 0]))
        with self.assertRaisesRegex(RuntimeError, "rate profile did not load"):
            test.verify_rate_profile()

    def test_yaml_fc_cli_takes_a_line_or_a_list_and_cli_lines_are_added(self):
        args = self.parse_config("fc_cli: 'feature -AIRMODE'\n")
        self.assertEqual(args.fc_cli, ["feature -AIRMODE"])
        args = self.parse_config("fc_cli: ['feature -AIRMODE', 'set p_yaw = 28']\n",
                                 ["--fc-cli", "set blackbox_device = VIRTUAL"])
        self.assertEqual(args.fc_cli, ["feature -AIRMODE", "set p_yaw = 28",
                                       "set blackbox_device = VIRTUAL"])
        for text in ("fc_cli: 28", "fc_cli: [28]", "fc_cli: ['ok', 28]", "fc_cli: ['defaults']",
                     "fc_cli: ''"):
            with self.subTest(text=text), contextlib.redirect_stderr(io.StringIO()), \
                    self.assertRaises(SystemExit) as error, patch.object(mission, "InterceptMission") as run:
                self.parse_config(text)
            self.assertEqual(error.exception.code, 2)
            run.assert_not_called()

    def test_arm_switch_stays_low_until_firmware_checks_clear(self):
        test = self.make_mission()
        test.rc = Mock()
        test.ros_iface = Mock()
        calls = []

        def wait(description, predicate, **kwargs):
            calls.append(description)
            if len(calls) == 1:
                self.assertEqual(test.rc.set.call_args.kwargs["arm"], mission.joystick.RC_MIN_US)
                self.assertFalse(predicate({"flags": 0x200}))
                self.assertFalse(predicate({"flags": 1 << 29}))
                self.assertTrue(predicate({"flags": 0}))
            else:
                self.assertEqual(test.rc.set.call_args.kwargs["arm"], mission.joystick.RC_MAX_US)
                self.assertTrue(predicate({"modes": [0]}))
            return {"modes": [0]}

        test.wait = wait
        test.arm_fc()
        self.assertEqual(len(calls), 2)
        self.assertTrue(test.armed_once)
        test.ros_iface.trigger_seen.assert_called_once_with("ON", ANY)

    @patch.object(mission.time, "sleep")
    @patch.object(mission.time, "monotonic", side_effect=[0, 10, 5, 80])
    def test_arm_without_bridge_auto_on_trigger_fails(self, _clock, _sleep):
        test = self.make_mission()
        test.rc = Mock()
        test.ros_iface = Mock()
        test.ros_iface.trigger_seen.return_value = False
        test.wait = Mock(return_value={"modes": [0]})
        with self.assertRaisesRegex(RuntimeError, "auto-publish /fpv/tracker_trigger ON"):
            test.arm_fc()
        test.ros_iface.trigger_seen.assert_called_with("ON", ANY)

    @patch.object(mission.time, "sleep")
    @patch.object(mission.socket, "create_connection")
    @patch.object(mission.airsim, "MultirotorClient")
    def test_rpc_startup_retries_with_fresh_client(self, client_class, connect, _sleep):
        first, ready = Mock(), Mock()
        client_class.side_effect = [first, ready]
        connect.side_effect = [ConnectionRefusedError("not listening"), MagicMock()]
        ready.listVehicles.return_value = [mission.VEHICLE, mission.TARGET]
        client = mission.connect_airsim("127.0.0.1", 41451, 5)
        self.assertIs(client, ready)
        first.client.close.assert_called_once()
        client_class.assert_called_with(ip="127.0.0.1", port=41451, timeout_value=5)

    @patch.object(mission.time, "sleep")
    @patch.object(mission.time, "monotonic", side_effect=[0, 0, 2])
    @patch.object(mission.socket, "create_connection", side_effect=ConnectionRefusedError("not listening"))
    @patch.object(mission.airsim, "MultirotorClient")
    def test_rpc_startup_timeout_names_endpoint_and_reason(self, client_class, *_mocks):
        with self.assertRaisesRegex(RuntimeError, "41451 not ready.*not listening"):
            mission.connect_airsim("127.0.0.1", 41451, 1)
        client_class.return_value.client.close.assert_called_once()

    @patch.object(mission.socket, "create_connection")
    @patch.object(mission.airsim, "MultirotorClient")
    def test_wrong_airSim_world_is_not_retried_as_a_connection_error(self, client_class, _connect):
        client_class.return_value.listVehicles.return_value = ["Copter"]
        with self.assertRaisesRegex(RuntimeError, "missing required vehicles"):
            mission.connect_airsim("127.0.0.1", 41451, 1)
        self.assertEqual(client_class.call_count, 1)

    def test_child_failure_surfaces_balloon_error_and_log_path(self):
        process = mission.ManagedProcess("balloon", [])
        process.process = Mock(returncode=1)
        process.process.poll.return_value = 1
        process.log_path = Mock()
        process.log_path.exists.return_value = True
        process.log_path.read_text.return_value = "Traceback\nRuntimeError: balloon collision with Tree"
        with self.assertRaisesRegex(RuntimeError, "balloon collision with Tree"):
            process.wait_for_log("standoff reached", 5)

    def test_target_process_exit_cannot_be_mistaken_for_static_target(self):
        test = self.make_mission()
        test.balloon = Mock()
        test.balloon.check_running.side_effect = RuntimeError("balloon motion collision")
        test.gt = Mock()
        with self.assertRaisesRegex(RuntimeError, "balloon motion collision"):
            test.sample()
        test.gt.assert_not_called()

    @patch.object(mission, "ManagedProcess")
    def test_runner_passes_motion_parameters_and_rotates_center_with_camera(self, process_class):
        test = self.make_mission()
        test.args = SimpleNamespace(
            host="127.0.0.1", rpc_port=41451, balloon_script=Path("airsim_balloon_target.py"),
            balloon_x=70, balloon_y=0, balloon_z=-45, balloon_motion="orbit",
            balloon_orbit_radius=5, balloon_orbit_speed=1.5)
        test.origin = (100, 200, -3)
        test.workdir = Path("/tmp/not-created-by-unit-test")
        test.launcher = SimpleNamespace(heading=math.pi / 2)
        test.gt = Mock(return_value={"pos": (105, 270, -48), "vel": (1.5, 0, 0)})
        test.launch_balloon()
        argv = process_class.call_args.args[1]
        for flag, value in (("--motion", "orbit"), ("--orbit-radius", "5"),
                            ("--orbit-speed", "1.5")):
            self.assertEqual(argv[argv.index(flag) + 1], value)
        self.assertAlmostEqual(float(argv[argv.index("--x") + 1]), 100)
        self.assertAlmostEqual(float(argv[argv.index("--y") + 1]), 270)
        process_class.return_value.wait_for_log.assert_called_once_with("target ready", 120)
        self.assertEqual(test.report["phases"]["balloon"]["ready_speed_m_s"], 1.5)

    def test_managed_process_reports_its_exit_code_without_raising(self):
        process = mission.ManagedProcess("balloon", [])
        self.assertIsNone(process.exited())
        process.process = Mock()
        process.process.poll.return_value = None
        self.assertIsNone(process.exited())
        process.process.poll.return_value = 1
        process.process.returncode = 1
        self.assertEqual(process.exited(), 1)
        process.log_path = None
        with self.assertRaisesRegex(RuntimeError, "balloon exited early"):
            process.check_running()

    def test_stale_ros_graph_cannot_hide_a_crashed_node(self):
        process = mission.ManagedProcess("interceptor", [])
        process.process = Mock()
        process.process.poll.return_value = None
        process.log_path = Mock()
        process.log_path.exists.return_value = True
        process.log_path.read_text.return_value = "[ERROR] process has died: invalid parameter type"
        with self.assertRaisesRegex(RuntimeError, "ROS node died"):
            process.wait_for_log("Interceptor node ready", 5)

    def test_camera_view_guard_converts_enu_to_ned(self):
        # ENU heading 90 deg points north; pitch -30 deg points 30 deg up.
        q = mission.quaternion_rpy(0, math.radians(-30), math.pi / 2)
        orientation = (q.x_val, q.y_val, q.z_val, q.w_val)
        target = (math.cos(math.pi / 6), 0, -math.sin(math.pi / 6))
        self.assertAlmostEqual(mission.camera_target_error_degrees(orientation, target), 0, places=5)
        self.assertAlmostEqual(mission.camera_target_error_degrees(orientation, (-1, 0, 0)), 150)

    @patch.object(mission.rclpy, "shutdown")
    @patch.object(mission.time, "sleep")
    @patch.object(mission, "park_target", side_effect=RuntimeError("cannot release target"))
    def test_cleanup_failure_makes_report_fail(self, _park, _sleep, _shutdown):
        test = self.make_mission()
        test.stage = "balloon"
        test.report["passed"] = True
        test.world_ready = True
        test.balloon = Mock()
        test.client = Mock()
        test.teardown()
        self.assertFalse(test.report["passed"])
        self.assertIn("cannot release target", test.report["error"])
        test.client.client.close.assert_called_once()

    @patch.object(mission.rclpy, "shutdown")
    @patch.object(mission.control, "stop_process")
    @patch.object(mission.time, "sleep")
    def test_cleanup_confirms_rc_disarm_before_stopping_sitl(self, _sleep, stop, _shutdown):
        test = self.make_mission()
        test.rc = Mock()
        test.sitl = Mock()
        test.sitl.poll.return_value = None
        test.modes = Mock(side_effect=[([0], 0), ([], 0)])
        test.teardown()
        test.rc.set.assert_called_once_with(
            arm=1000, throttle=1000, yaw=1500, trigger=1000, switch3=1000)
        self.assertEqual(test.modes.call_count, 2)
        stop.assert_called_once_with(test.sitl)
        self.assertIsNone(test.report["error"])

    @patch.object(mission.rclpy, "shutdown")
    @patch.object(mission.control, "stop_process")
    @patch.object(mission.time, "sleep")
    def test_cleanup_rc_disarm_timeout_is_not_hidden(self, _sleep, _stop, _shutdown):
        test = self.make_mission()
        test.rc = Mock()
        test.sitl = Mock()
        test.sitl.poll.return_value = None
        test.modes = Mock(return_value=([0], 0))
        with patch.object(mission.time, "monotonic", side_effect=itertools.count(1)):
            test.teardown()
        self.assertFalse(test.report["passed"])
        self.assertIn("cleanup RC disarm", test.report["error"])

    @patch.object(mission.rclpy, "shutdown")
    @patch.object(mission.time, "sleep")
    def test_cleanup_cuts_rc_of_a_flying_craft_when_the_balloon_script_died(self, _sleep, _shutdown):
        # 2026-12-04: the balloon script raised after a strike; sample() re-raised inside the
        # suppressed airborne check, cleanup took the grounded branch and disarmed the craft
        # at 50 m. The liveness check must not decide whether a craft is flying.
        test = self.make_mission()
        test.armed_once = True
        test.origin = (100, -30, -3)
        test.balloon = Mock()
        test.balloon.check_running.side_effect = RuntimeError("balloon exited early (code 1)")
        test.balloon.exited.return_value = 1
        test.rc = Mock()
        test.rc.error = None
        aloft = {"pos": (100, -30, -53), "vel": (0, 0, 0), "rpy": (0, 0, 0)}
        target = {"pos": (170, -30, -43), "vel": (0, 0, 0), "rpy": (0, 0, 0)}
        down = {"pos": (100.1, -30.1, -3), "vel": (0, 0, 0), "rpy": (0, 0, 0)}
        test.gt = Mock(side_effect=[aloft, aloft, target, down, target])
        test.modes = Mock(side_effect=[([0, 58], 0), ([0, 58], 0), ([], 0)])
        test.trajectory = None
        test.t0 = 0
        test.sample = Mock(side_effect=mission.InterceptMission.sample.__get__(test))   # the real one
        order = Mock()
        order.attach_mock(test.rc, "rc")
        order.attach_mock(test.sample, "sample")
        with patch.object(mission, "log") as logged:
            test.teardown()
        calls = [c[0] for c in order.mock_calls]
        self.assertLess(calls.index("rc.close"), calls.index("sample"))   # RC cut first ...
        self.assertEqual(calls, ["rc.close", "sample", "sample", "rc.close"])   # ... then the landing wait
        test.rc.set.assert_not_called()                   # no ARM-low cleanup on a flying craft
        self.assertTrue(any("craft airborne" in str(call) for call in logged.call_args_list))
        self.assertFalse(test.balloon_required)
        self.assertIsNone(test.report["error"])

    @patch.object(mission.rclpy, "shutdown")
    @patch.object(mission.control, "stop_process")
    @patch.object(mission.time, "sleep")
    def test_cleanup_treats_a_disarmed_craft_as_not_flying(self, _sleep, _stop, _shutdown):
        test = self.make_mission()
        test.armed_once = True
        test.origin = (100, -30, -3)
        test.rc = Mock()
        test.sitl = Mock()
        test.sitl.poll.return_value = None
        test.gt = Mock(return_value={"pos": (100, -30, -53), "vel": (0, 0, 0), "rpy": (0, 0, 0)})
        test.modes = Mock(return_value=([], 0))           # disarmed: the motors are not spinning
        with patch.object(mission, "log") as logged:
            test.teardown()
        self.assertFalse(any("craft airborne" in str(call) for call in logged.call_args_list))
        test.rc.set.assert_called_once_with(
            arm=1000, throttle=1000, yaw=1500, trigger=1000, switch3=1000)
        self.assertIsNone(test.report["error"])

    @patch.object(mission.rclpy, "shutdown")
    @patch.object(mission.control, "stop_process")
    @patch.object(mission.time, "sleep")
    def test_cleanup_disarms_at_once_when_the_simulator_has_diverged(self, _sleep, _stop, _shutdown):
        """Armed, 50 m up and at 3e7 m/s is not a flying craft: no RC cut and no 90 s wait for a
        failsafe landing that cannot happen (2026-12-07: two flights spent those 90 s on 1e8 m)."""
        test = self.make_mission()
        test.armed_once = True
        test.origin = (100, -30, -3)
        test.rc = Mock()
        test.sitl = Mock()
        test.sitl.poll.return_value = None
        test.gt = Mock(return_value={"pos": (1.0e8, -2.6e8, -53.0), "vel": (3.0e7, -2.0e7, 1.0e7),
                                    "rpy": (0, 0, 0)})
        test.modes = Mock(side_effect=[([0], 0), ([], 0)])
        with patch.object(mission, "log") as logged:
            test.teardown()
        self.assertFalse(any("craft airborne" in str(call) for call in logged.call_args_list))
        test.rc.set.assert_called_once_with(
            arm=1000, throttle=1000, yaw=1500, trigger=1000, switch3=1000)
        self.assertIsNone(test.report["error"])

    @patch.object(mission.rclpy, "shutdown")
    @patch.object(mission.control, "stop_process")
    @patch.object(mission.time, "sleep")
    def test_cleanup_still_disarms_a_craft_on_the_ground_when_the_balloon_script_died(
            self, _sleep, _stop, _shutdown):
        test = self.make_mission()
        test.armed_once = True
        test.origin = (100, -30, -3)
        test.balloon = Mock()
        test.balloon.check_running.side_effect = RuntimeError("balloon exited early (code 1)")
        test.balloon.exited.return_value = 1
        test.rc = Mock()
        test.sitl = Mock()
        test.sitl.poll.return_value = None
        test.gt = Mock(return_value={"pos": (100, -30, -3), "vel": (0, 0, 0), "rpy": (0, 0, 0)})
        test.modes = Mock(side_effect=[([0], 0), ([], 0)])
        test.teardown()
        test.rc.close.assert_called_once()
        test.rc.set.assert_called_once_with(
            arm=1000, throttle=1000, yaw=1500, trigger=1000, switch3=1000)
        self.assertIsNone(test.report["error"])

    def test_sample_stops_supervising_the_balloon_once_it_is_not_required(self):
        test = self.make_mission()
        test.balloon = Mock()
        test.balloon.check_running.side_effect = RuntimeError("balloon exited early (code 1)")
        test.gt = Mock(return_value={"pos": (100, -30, -53), "vel": (0, 0, 0), "rpy": (0, 0, 0)})
        test.modes = Mock(return_value=([0], 0))
        test.t0 = 0
        with self.assertRaisesRegex(RuntimeError, "balloon exited early"):
            test.sample()                                  # the default: the balloon must be alive
        test.balloon_required = False
        test.sample()
        test.balloon.check_running.assert_called_once()

    def test_enu_heading_is_converted_to_clockwise_north_heading(self):
        test = self.make_mission()
        for heading in (0, 31, -31, 90, 179, -179):
            with self.subTest(heading=heading):
                a = math.radians(90 - heading) / 2
                test.ros_iface = SimpleNamespace(imu_quat=(0, 0, math.sin(a), math.cos(a)))
                self.assertAlmostEqual(test.imu_yaw_math(), heading)

    def test_distance_uses_common_world_not_vehicle_spawn_coordinates(self):
        test = self.make_mission()
        test.client = Mock()
        test.client.simGetGroundTruthKinematics.return_value = SimpleNamespace(
            position=airsim.Vector3r(52, 36, -43.5), linear_velocity=airsim.Vector3r(),
            angular_velocity=airsim.Vector3r(), orientation=airsim.Quaternionr(0, 0, 0, 1))
        test.client.simGetObjectPose.return_value = airsim.Pose(airsim.Vector3r(60, 36, -45))
        self.assertEqual(test.gt(mission.TARGET)["pos"], (60, 36, -45))

    def test_invalid_object_pose_is_not_a_successful_distance_sample(self):
        test = self.make_mission()
        test.client = Mock()
        test.client.simGetGroundTruthKinematics.return_value = SimpleNamespace(
            linear_velocity=airsim.Vector3r(), angular_velocity=airsim.Vector3r(),
            orientation=airsim.Quaternionr(0, 0, 0, 1))
        test.client.simGetObjectPose.return_value = airsim.Pose(airsim.Vector3r(math.nan, 0, 0))
        with self.assertRaisesRegex(RuntimeError, "invalid AirSim ground truth"):
            test.gt()

    def test_return_flythrough_does_not_relabel_mission_closest_approach(self):
        test = self.make_mission()
        test.stage = "rth"
        test.min_distance = 2.0
        test.t0 = 0
        test.gt = Mock(side_effect=[
            {"pos": (0, 0, 0), "vel": (0, 0, 0), "rpy": (0, 0, 0)},
            {"pos": (0.5, 0, 0), "vel": (0, 0, 0), "rpy": (0, 0, 0)}])
        test.modes = Mock(return_value=([0, 3, 11, 56], 0))
        self.assertEqual(test.sample()["distance"], 0.5)
        self.assertEqual(test.min_distance, 2.0)

    def test_trajectory_records_fc_attitude_without_changing_world_scoring(self):
        test = self.make_mission()
        test.stage = "mission"
        test.t0 = 0
        test.ros_iface = SimpleNamespace(
            target_los=None, target_bbox=None, tracker_state=2, mission_state=True,
            imu_quat=(0, 0, math.sqrt(.5), math.sqrt(.5)))
        test.gt = Mock(side_effect=[
            {"pos": (0, 0, 0), "vel": (0, 0, 0), "rpy": (0, 0, 0)},
            {"pos": (.5, 0, 0), "vel": (0, 0, 0), "rpy": (0, 0, 0)}])
        test.modes = Mock(return_value=([0], 0))
        test.trajectory = Mock()
        self.assertEqual(test.sample()["distance"], .5)
        # fc_qx..fc_qw 列后还有 10 个 cl_* 诊断列 (表头见 mission 的 trajectory
        # writerow), imu 四元数位于行 [29:33] 而非行尾。
        self.assertEqual(test.trajectory.writerow.call_args.args[0][29:33],
                         test.ros_iface.imu_quat)

    def test_trajectory_appends_the_camera_orientation_after_the_link_columns(self):
        # cam_qx..cam_qw 是最后四列: cl_abort 之后 (行 [43:47]), 表头与行同长; 没有相机位姿时为四个空值
        test = self.make_mission()
        test.stage = "mission"
        test.t0 = 0
        camera = (0.1, 0.2, 0.3, 0.9)
        test.ros_iface = SimpleNamespace(
            target_los=None, target_bbox=None, tracker_state=2, mission_state=True,
            imu_quat=(0, 0, math.sqrt(.5), math.sqrt(.5)), gimbal_quat=camera)
        test.gt = Mock(side_effect=[
            {"pos": (0, 0, 0), "vel": (0, 0, 0), "rpy": (0, 0, 0)},
            {"pos": (.5, 0, 0), "vel": (0, 0, 0), "rpy": (0, 0, 0)}])
        test.modes = Mock(return_value=([0], 0))
        test.trajectory = Mock()
        test.sample()
        row = test.trajectory.writerow.call_args.args[0]
        self.assertEqual(mission.TRAJECTORY_COLUMNS[43:], ("cam_qx", "cam_qy", "cam_qz", "cam_qw"))
        self.assertEqual(len(mission.TRAJECTORY_COLUMNS), 47)
        self.assertEqual(row[43:47], camera)
        self.assertEqual(len(row), len(mission.TRAJECTORY_COLUMNS))
        test.ros_iface.gimbal_quat = None
        test.gt = Mock(side_effect=[
            {"pos": (0, 0, 0), "vel": (0, 0, 0), "rpy": (0, 0, 0)},
            {"pos": (.5, 0, 0), "vel": (0, 0, 0), "rpy": (0, 0, 0)}])
        test.sample()
        self.assertEqual(test.trajectory.writerow.call_args.args[0][43:47], (None,) * 4)

    def test_hover_handover_uses_rc_takeoff_and_fc_hold(self):
        test = self.make_mission()
        test.origin = (0, 0, 0)
        test.rc = Mock()
        test.ros_iface = Mock()
        test.hover_pwm = 1275
        test.client = Mock()
        test.gt = Mock(return_value={"pos": (0, 0, -4)})
        test.wait = Mock()
        test.hold_hover_for_handover = Mock()
        test.hover_handover()
        self.assertEqual(test.rc.set_mode.call_args_list,
                         [call("ANGLE"), call("POSHOLD+ALTHOLD")])
        self.assertEqual(test.rc.set.call_args_list,
                         [call(throttle=1315), call(throttle=1311)])
        predicate = test.wait.call_args.args[1]
        hover = {"pos": (0, 0, -4), "vel": (0, 0, 0), "modes": [0, 3, 11]}
        self.assertTrue(predicate(hover))
        self.assertFalse(predicate({**hover, "modes": [0, 3, 11, 58]}))
        self.assertEqual(test.wait.call_count, 2)               # then the handover hold takes over
        test.hold_hover_for_handover.assert_called_once_with()

    def handover_mission(self, **args):
        """A mission over an orbiting balloon (centre 100 m north of the origin), its waits mocked."""
        test = self.make_mission()
        test.args = SimpleNamespace(balloon_motion="orbit", balloon_orbit_radius=20.0,
                                    balloon_orbit_speed=5.0, **args)
        test.origin = (0, 0, 0)
        test.rc, test.ros_iface, test.client = Mock(), Mock(), Mock()
        test.hover_pwm = 1275
        test.gt = Mock(return_value={"pos": (0, 0, -3)})
        test._balloon_center = (100.0, 0.0, -50.0)
        test.wait = Mock()
        return test

    def test_orbit_phase_is_the_reference_angle_and_the_error_wraps(self):
        center = (100.0, 0.0, -50.0)
        self.assertAlmostEqual(mission.orbit_phase_deg((120.0, 0.0, -50.0), center), 0.0)       # entry point
        self.assertAlmostEqual(mission.orbit_phase_deg((100.0, 20.0, -50.0), center), 90.0)     # moving east
        self.assertAlmostEqual(mission.orbit_phase_deg((80.0, 0.0, -50.0), center), 180.0)      # nearest
        self.assertAlmostEqual(mission.orbit_phase_deg((100.0, -20.0, -50.0), center), -90.0)
        self.assertAlmostEqual(mission.phase_error_deg(-170.0, 170.0), 20.0)
        self.assertAlmostEqual(mission.phase_error_deg(170.0, -170.0), -20.0)
        self.assertAlmostEqual(mission.phase_error_deg(359.0, 0.0), -1.0)
        test = self.handover_mission()
        self.assertAlmostEqual(test.handover_phase({"target_pos": (100.0, -20.0, -50.0)}), -90.0)
        test.gt = Mock(return_value={"pos": (100.0, -20.0, -50.0)})
        self.assertAlmostEqual(test.handover_phase(), -90.0)      # asked without a state: the truth
        self.assertEqual(test.gt.call_args, call(mission.TARGET))
        test.args.balloon_motion = "hover"
        self.assertIsNone(test.handover_phase())

    def hovered(self, errors, phases, yaw=80.0, yaw_step=0.0, bearings=0.0, **args):
        """A mission in its hover whose bearing error and orbit phase come from `errors` / `phases`
        (first value: at the hover; then one per poll; phases' last: at the handover), the
        balloon's bearing from `bearings` (a constant, or one value per poll), on a clock that only
        advances in sleep(). Returns (mission, clock)."""
        test = self.handover_mission(**{"face_target": True, **args})     # facing unless a test says otherwise
        clock = SimpleNamespace(t=1000.0)
        clock.monotonic = lambda: clock.t
        clock.sleep = lambda s: setattr(clock, "t", clock.t + s)
        test.bearing_error_deg = Mock(side_effect=list(errors))
        test.handover_phase = Mock(side_effect=list(phases))
        test.balloon_bearing_deg = (Mock(side_effect=list(bearings)) if isinstance(bearings, (list, tuple))
                                    else Mock(return_value=float(bearings)))
        readings = iter(yaw + yaw_step * k for k in range(2000))
        test.gt = Mock(side_effect=lambda name=mission.VEHICLE: {"pos": (0, 0, -3), "rpy": (0, 0, next(readings))})
        test.sample = Mock(return_value={})
        return test, clock

    def handover(self, test, clock, logs=None):
        with patch.object(mission.time, "monotonic", clock.monotonic), \
                patch.object(mission.time, "sleep", clock.sleep), \
                contextlib.ExitStack() as stack:
            if logs is not None:
                logs.append(stack.enter_context(patch.object(mission, "log")))
            test.hold_hover_for_handover()

    def sticks(self, test):
        return [c.kwargs["yaw"] for c in test.rc.set.call_args_list]

    def handover_info(self, test):
        return test.report["phases"]["hover_handover"]

    def test_handover_faces_the_balloon_then_waits_for_the_asked_orbit_phase(self):
        errors = [19.0, 19.0, 5.0, 1.5, 1.0, 0.9]                     # at the hover, then one per poll
        phases = [-40.0, -20.0, -8.0, -3.5, -1.0, 0.4]               # at the hover, per poll, at the handover
        test, clock = self.hovered(errors, phases, handover_phase=0.0)
        self.handover(test, clock)
        # the yaw stick goes right for a balloon to the right (8 us/deg, capped at 60 us) and
        # keeps trimming inside the 3 deg the handover accepts, until the orbit phase arrives
        # (the poll that hands over touches nothing; the last 1500 is the centring)
        self.assertEqual(self.sticks(test), [1560, 1540, 1512, 1500])
        self.assertAlmostEqual(clock.t - 1000.0, 0.3)
        info = self.handover_info(test)
        self.assertEqual((info["phase_at_hover_deg"], info["phase_requested_deg"], info["phase_at_handover_deg"]),
                         (-40.0, 0.0, 0.4))
        self.assertEqual((info["bearing_at_hover_deg"], info["bearing_at_trigger_deg"], info["hover_s"]),
                         (19.0, 1.0, 0.3))
        # faced, but the orbit phase not reached: the handover waits for it, still trimming
        test, clock = self.hovered([19.0, 1.0, 1.0, 1.0, 0.5, 0.4], [4.0, 4.0, 4.0, 3.4, 2.0, 0.0],
                                   handover_phase=0.0)
        self.handover(test, clock)
        self.assertEqual(self.sticks(test), [1508, 1508, 1508, 1500])
        self.assertEqual(self.handover_info(test)["phase_at_handover_deg"], 0.0)
        # the phase reached, the balloon not yet within 3 deg: the yaw keeps closing
        test, clock = self.hovered([19.0, 6.0, 3.5, 2.0, 0.5], [0.0] * 6, handover_phase=0.0)
        self.handover(test, clock)
        self.assertEqual(self.sticks(test), [1548, 1528, 1500])
        # near the wrap the shortest phase difference counts
        test, clock = self.hovered([0.5] * 5, [170.0, 174.0, 176.0, 0.0], handover_phase=178.0)
        self.handover(test, clock)
        self.assertEqual((self.sticks(test), test.sample.call_count), ([1500, 1500], 2))

    def test_handover_phase_window_is_three_degrees_each_way(self):
        self.assertEqual(mission.HANDOVER_PHASE_TOLERANCE_DEG, 3.0)    # 0.42 s at 14 deg/s: the window the hold fires in
        test, clock = self.hovered([0.5, 0.4, 0.3], [-5.0, -2.5, 0.0], handover_phase=0.0)
        self.handover(test, clock)                                      # 2.5 deg short: inside
        self.assertEqual(test.sample.call_count, 1)
        test, clock = self.hovered([0.5, 0.4, 0.3, 0.2], [-5.0, -3.5, -2.0, 0.0], handover_phase=0.0)
        self.handover(test, clock)                                      # 3.5 deg short: one poll later
        self.assertEqual(test.sample.call_count, 2)

    def test_handover_yaw_stick_leads_an_orbiting_balloon(self):
        # a balloon whose bearing opens at 10 deg/s with a steady 0.8 deg of error: the stick
        # carries the balloon's bearing rate (3.5 us per deg/s) on top of the 8 us/deg
        test, clock = self.hovered([0.8] * 10, [-100.0] + [-60.0] * 5 + [2.0, 0.0],
                                   bearings=[float(k) for k in range(10)], handover_phase=0.0)
        self.handover(test, clock)
        # polls 1..5: rate 0, 5, 7.5, 8.75, 9.375 deg/s; then the phase arrives
        self.assertEqual(self.sticks(test), [1506, 1524, 1533, 1537, 1539, 1500])

    def test_bearing_error_is_signed_from_the_heading_to_the_balloon(self):
        """Where the yaw stick's sign comes from: positive when the balloon is to the right of the
        nose (compass heading). The hover tests mock these two helpers; here they run on truth."""
        test = self.handover_mission()

        def truth(craft_yaw):
            def gt(name=mission.VEHICLE):
                if name == mission.TARGET:
                    return {"pos": (0.0, 100.0, -50.0)}                 # due east of the craft, 47 m up
                return {"pos": (0.0, 0.0, -3.0), "vel": (0.0, 0.0, 0.0), "rpy": (5.0, -7.0, craft_yaw)}
            return gt
        for yaw, expected in ((0.0, 90.0), (90.0, 0.0), (100.0, -10.0), (350.0, 100.0),
                              (170.0, -80.0), (-170.0, -100.0), (45.0, 45.0)):
            with self.subTest(yaw=yaw):
                test.gt = truth(yaw)
                self.assertAlmostEqual(test.balloon_bearing_deg(), 90.0)   # east, whatever the heading
                self.assertAlmostEqual(test.bearing_error_deg(), expected)  # roll and pitch play no part
        # the stick that follows: a balloon 19 deg to the right gets right stick, and one 19 deg to
        # the left left stick - with the real error feeding the loop
        test = self.handover_mission(handover_phase=None, face_target=True)
        clock = SimpleNamespace(t=1000.0)
        clock.monotonic, clock.sleep = (lambda: clock.t), (lambda s: setattr(clock, "t", clock.t + s))
        test.gt = truth(71.0)                                            # 19 deg short of the balloon
        test.handover_phase, test.sample = Mock(return_value=0.0), Mock(return_value={})
        # (the scripted craft never turns, so the hold runs to its budget and hands over unfaced)
        self.handover(test, clock)
        self.assertEqual(set(self.sticks(test)), {1500 + mission.HOVER_YAW_US_MAX, 1500})   # right stick, capped
        self.assertEqual(test.report["phases"]["hover_handover"]["bearing_at_trigger_deg"], 19.0)
        test = self.handover_mission(handover_phase=None, face_target=True)
        test.gt = truth(109.0)                                           # 19 deg past it
        test.handover_phase, test.sample = Mock(return_value=0.0), Mock(return_value={})
        self.handover(test, clock)
        self.assertEqual(set(self.sticks(test)), {1500 - mission.HOVER_YAW_US_MAX, 1500})   # left stick
        self.assertEqual(test.report["phases"]["hover_handover"]["bearing_at_trigger_deg"], -19.0)

    def test_handover_yaw_stick_sign_is_checked_against_the_heading_it_turns(self):
        # the balloon 19 deg to the right, but the stick turns the craft the other way (its heading
        # falls): after HOVER_YAW_SIGN_CHECK_S the stick is reversed, and then closes the error
        errors = [19.0] + [20.0 + 0.5 * k for k in range(25)] + [4.0, 1.0, 0.3]
        test, clock = self.hovered(errors, [0.0] * 40, yaw_step=-1.0, handover_phase=0.0)
        logs = []
        self.handover(test, clock, logs)
        sticks = self.sticks(test)
        self.assertEqual(sticks[:25], [1560] * 25)                 # 19-31 deg right: the capped stick
        self.assertEqual(sticks[25:], [1468, 1500])
        self.assertTrue(any("reversing it" in str(c) for c in logs[0].call_args_list))
        self.assertEqual(self.handover_info(test)["bearing_at_trigger_deg"], 1.0)
        # a stick that does not turn the craft at all is not a reversed one: it is pushed harder
        test, clock = self.hovered([5.0] * 56 + [4.0, 1.0, 0.3], [0.0] * 70, handover_phase=0.0)
        self.handover(test, clock)
        sticks = self.sticks(test)
        self.assertEqual((sticks[0], sticks[25], sticks[26]),
                         (1540, 1540, 1560))                      # 40 us, the same after 2.5 s, then doubled and capped
        self.assertTrue(all(s >= 1500 for s in sticks), "the stick never flips when the craft does not turn")
        self.assertEqual(sticks[-3:], [1560, 1560, 1500])

    def test_handover_keeps_the_balloon_faced_for_as_long_as_the_phase_takes(self):
        # faced from the first poll; the phase comes 13 s later; meanwhile the balloon drifts off
        # the axis at 13 s - past the 12 s budget - and is steered back (the budget is for the
        # first acquisition only)
        errors = [19.0] + [1.0] * 130 + [6.0, 3.0, 1.0, 1.0, 1.0, 1.0]
        phases = [-100.0] + [-60.0] * 130 + [-30.0, -20.0, -10.0, -4.0, -2.0, 0.5]
        test, clock = self.hovered(errors, phases, handover_phase=0.0)
        self.handover(test, clock)
        self.assertEqual(self.sticks(test), [1508] * 130 + [1548, 1524, 1508, 1508, 1500])
        info = self.handover_info(test)
        self.assertEqual((info["hover_s"], info["bearing_at_trigger_deg"]), (13.4, 1.0))
        # ...and it re-aims whenever the balloon leaves the deadband
        test, clock = self.hovered([19.0, 1.0, 1.0, 5.0, 2.5, 1.0, 1.0, 1.0],
                                   [-100.0, -60.0, -60.0, -30.0, -20.0, -10.0, -4.0, -2.0, 0.0],
                                   handover_phase=0.0)
        self.handover(test, clock)
        self.assertEqual(self.sticks(test), [1508, 1508, 1540, 1520, 1508, 1508, 1500])

    def test_handover_without_a_face_or_when_facing_fails(self):
        # the default (--no-face-target is what a plain handover runs): no yaw command but the
        # centring; the handover at the phase as asked
        test, clock = self.hovered([19.0] * 8, [-40.0, -10.0, 3.2, 2.0, 0.0], face_target=False, handover_phase=0.0)
        self.assertEqual((mission.HOVER_FACING_TOLERANCE_DEG, mission.HOVER_FACING_DEADBAND_DEG), (3.0, 0.5))
        self.handover(test, clock)
        self.assertEqual(self.sticks(test), [1500, 1500, 1500])
        self.assertEqual(self.handover_info(test)["bearing_at_trigger_deg"], 19.0)
        # facing that gets nowhere: after HOVER_FACING_TIMEOUT_S the handover fires as the craft is
        test, clock = self.hovered([19.0] * 300, [])
        logs = []
        self.handover(test, clock, logs)
        info = self.handover_info(test)
        self.assertEqual((info["bearing_at_hover_deg"], info["bearing_at_trigger_deg"]), (19.0, 19.0))
        self.assertAlmostEqual(info["hover_s"], mission.HOVER_FACING_TIMEOUT_S)
        self.assertTrue(any("could not be brought onto the camera axis" in str(c) for c in logs[0].call_args_list))
        self.assertEqual(self.sticks(test), [1560] * 120 + [1500])
        self.assertNotIn("phase_requested_deg", info)              # no phase asked for
        # nothing to face, nothing asked: one poll
        test, clock = self.hovered([0.0, 0.0], [], face_target=False)
        self.handover(test, clock)
        self.assertEqual(self.sticks(test), [1500])
        self.assertEqual(test.sample.call_count, 1)

    def test_mission_phase_is_recorded_at_the_mission_acknowledgement(self):
        """The trigger costs ~0.65 s and the balloon moves 14 deg/s: the phase the wait ended on is
        not the one the engagement started with."""
        test = self.make_mission()
        test.args = SimpleNamespace(param=[], truth_snap=None, twist_freeze=None)
        test.stage = "mission"
        test.gt_hist = []
        test.min_distance = test.min_visual_distance = None
        test.ros_iface = Mock(tracker_state=2, control_sequence=7)
        test.ros_iface.mission_event = (time.monotonic(), 7)
        test.client = Mock()
        test.client.getMultirotorState.return_value = SimpleNamespace(timestamp=1)
        test.launcher, test.rc = None, Mock()
        test.pulse_rc_trigger = Mock()
        test.report["phases"]["hover_handover"] = {"phase_at_handover_deg": -2.0, "bearing_at_trigger_deg": 1.0}
        order = []
        test.pulse_rc_trigger = Mock(side_effect=lambda *a, **k: order.append("pulse"))
        test.handover_phase = lambda: order.append("phase") or -6.5
        test.bearing_error_deg = lambda: order.append("bearing") or 0.4
        seen = []
        with patch.object(mission.InterceptMission, "sample",
                          lambda self: seen.append(1) or (_ for _ in ()).throw(RuntimeError("stop here"))):
            with self.assertRaisesRegex(RuntimeError, "stop here"):
                test.run_intercept()
        # the pulse went out first, the bridge acknowledged, and only then were the phase and the
        # bearing read - before the first supervision sample of the engagement
        self.assertEqual((order, seen), (["pulse", "phase", "bearing"], [1]))
        test.pulse_rc_trigger.assert_called_once()
        self.assertEqual(test.report["phases"]["hover_handover"],
                         {"phase_at_handover_deg": -2.0, "bearing_at_trigger_deg": 1.0,
                          "phase_at_mission_deg": -6.5, "bearing_at_mission_deg": 0.4})

    def test_handover_gives_up_facing_when_the_stick_stops_turning_the_craft(self):
        """A balloon that merely sweeps across a heading the yaw stick does not turn must not count
        as 'faced for good': the self-check keeps running while the balloon is off the axis, and
        once the balloon has been faced a dead stick gives up instead of steering to the deadline."""
        errors = [19.0] + [19.0] * 10 + [1.0, 0.9] + [19.0] * 16      # the balloon crosses the nose at 1.0-1.1 s
        phases = [-100.0] + [-60.0] * 26 + [2.0, 0.0]                 # ...and the phase arrives at poll 27
        test, clock = self.hovered(errors, phases, handover_phase=0.0)
        logs = []
        self.handover(test, clock, logs)
        # polls 1-10 steering; 11-12 the balloon on the axis (still trimmed); 13-26 steering again;
        # the check at 2.5 s finds a craft that has not turned -> gives up; poll 27 hands over
        self.assertEqual(self.sticks(test), [1560] * 10 + [1508, 1507] + [1560] * 14 + [1500])
        self.assertTrue(any("no longer turns the craft towards the balloon" in str(c) for c in logs[0].call_args_list))
        info = self.handover_info(test)
        self.assertEqual((info["bearing_at_trigger_deg"], info["hover_s"]), (19.0, 2.6))
        # a sign check after a quiet stretch measures only the steering since: the balloon held on
        # the axis for a while and then drifting off is steered, not judged on the quiet time
        errors = [19.0] + [0.2] * 60 + [6.0] * 20 + [0.3] + [0.2] * 5
        phases = [0.0] * 90
        test, clock = self.hovered(errors, phases, handover_phase=0.0)
        logs = []
        self.handover(test, clock, logs)
        self.assertFalse(any("WARNING" in str(c) for c in logs[0].call_args_list), "a working stick is never judged on its quiet time")

    def test_handover_phase_needs_an_orbit_and_must_arrive(self):
        test = self.handover_mission(handover_phase=0.0)
        test.args.balloon_motion = "hover"                           # a hovering balloon has no phase
        with self.assertRaisesRegex(RuntimeError, "--handover-phase needs an orbiting balloon"):
            test.hold_hover_for_handover()
        test.rc.set.assert_not_called()
        test = self.handover_mission(handover_phase=90.0)
        del test._balloon_center
        with self.assertRaisesRegex(RuntimeError, "--handover-phase needs an orbiting balloon"):
            test.hold_hover_for_handover()
        # one orbit period (20 m at 5 m/s) plus 15 s after the facing budget, then a failure - with
        # the yaw stick centred
        test, clock = self.hovered([0.0] * 700, [-40.0] * 700, handover_phase=0.0)
        with self.assertRaisesRegex(RuntimeError, "did not reach the handover phase 0 deg within 40 s"):
            self.handover(test, clock)
        self.assertEqual(set(self.sticks(test)), {1500})             # faced from the start: centred until the failure
        budget = mission.HOVER_FACING_TIMEOUT_S + 2 * math.pi * 20.0 / 5.0 + 15.0
        self.assertLessEqual(budget, clock.t - 1000.0)              # the first poll past the deadline
        self.assertLess(clock.t - 1000.0, budget + 0.11)

    def test_handover_phase_option_is_refused_before_takeoff_unless_it_applies(self):
        here = Path(mission.__file__).resolve()
        base = ["--binary", str(here), "--eeprom", str(here)]          # only parsed, nothing is run
        orbit = ["--no-launcher", "--balloon-motion", "orbit"]
        args = mission.parse_arguments([*base, *orbit, "--handover-phase", "0"])
        self.assertEqual((args.handover_phase, args.face_target, args.launcher), (0.0, False, False))
        self.assertTrue(mission.parse_arguments([*base, *orbit, "--face-target"]).face_target)
        for refused in ([*orbit, "--handover-phase", "nan"],                  # not a finite angle...
                        [*orbit, "--handover-phase", "inf"],                  # ...while everything else applies
                        ["--launcher", "--balloon-motion", "orbit", "--handover-phase", "0"],
                        ["--interactive", "--balloon-motion", "orbit", "--handover-phase", "0"],
                        ["--no-launcher", "--handover-phase", "0"],             # a hovering balloon
                        [*orbit, "--balloon-script", "", "--handover-phase", "0"]):   # an external one
            with self.subTest(refused=refused), contextlib.redirect_stderr(io.StringIO()), \
                    self.assertRaises(SystemExit) as error:
                mission.parse_arguments([*base, *refused])
            self.assertEqual(error.exception.code, 2)

    def test_airborne_handover_profile_declares_a_standing_start(self):
        """The hover handover is a standing start for the node (controller.standing_start): its
        from-rest lateral laws without the boost. A launcher mission never declares it, nor an
        interactive session; a --param on the key is applied first and stays (the node has had the
        one leso guidance backend since 2026-12-28: until then the declaration followed the
        backend, and --param guidance.backend=imm_ukf switched it off)."""
        def parameters():
            return {"controller": {"v_pn_ref": 12.0}, "estimation": {}, "control": {}, "physics": {}}
        base = dict(guidance_speed=20.0)
        handed, launched = parameters(), parameters()
        mission.apply_interceptor_profile(handed, SimpleNamespace(**base))
        mission.apply_interceptor_profile(launched, SimpleNamespace(**base, launcher=True))
        self.assertIs(handed["controller"]["standing_start"], True)
        self.assertNotIn("standing_start", launched["controller"])
        # ...nor a session in which the pilot may trigger at speed
        other = parameters()
        mission.apply_interceptor_profile(other, SimpleNamespace(**{**base, "interactive": True}))
        self.assertNotIn("standing_start", other["controller"])
        # ...unless the user sets the key with --param: the override is applied first and the
        # simulator's write skips it
        other = parameters()
        overrides = mission.apply_param_overrides(other, ["controller.standing_start=false"])
        mission.apply_interceptor_profile(other, SimpleNamespace(**base), overrides)
        self.assertIs(other["controller"]["standing_start"], False)

    def test_simulator_profile_carries_the_simulators_sensors(self):
        """The yaml is the real machine's profile (2026-12-07): its accelerometer calibration and
        its camera intrinsics must not reach the simulator, whose IMU is bias-free and whose
        camera is the one the mission sets up (--img-w/--img-h/--hfov)."""
        def parameters():
            return {"camera": {"width_px": 1920, "height_px": 1200, "fov_deg": 71.51,
                               "intrinsics": [1333.0, 0.0, 960.0, 0.0, 1333.0, 600.0, 0.0, 0.0, 1.0]},
                    "gimbal": {"use_gimbal": True},
                    "imu_bias": [0.0026, -0.0014, 0.0675],
                    "controller": {"v_pn_ref": 12.0}, "estimation": {}, "control": {}, "physics": {}}
        base = dict(guidance_speed=20.0)
        self.assertEqual(mission.SIM_IMAGE_PX, (1536, 960))
        self.assertEqual(mission.SIM_HFOV_DEG, 72.0)
        params = parameters()
        mission.apply_interceptor_profile(params, SimpleNamespace(**base))
        self.assertEqual(params["imu_bias"], [0.0, 0.0, 0.0])
        self.assertEqual(params["camera"], {"width_px": 1536, "height_px": 960, "fov_deg": 72.0})
        # ...the camera's being on the gimbal is not the simulator's to change: that key lives in
        # the gimbal group (drone_interceptor, 2026-12-30) and comes out as it went in
        self.assertIs(params["gimbal"]["use_gimbal"], True)
        # ...the same arguments that set the simulator's camera set the node's
        params = parameters()
        mission.apply_interceptor_profile(
            params, SimpleNamespace(**{**base, "img_w": 1280, "img_h": 720, "hfov": 90.0}))
        camera = params["camera"]
        self.assertEqual((camera["width_px"], camera["height_px"], camera["fov_deg"]), (1280, 720, 90.0))
        # ...and the CLI defaults are that camera
        with tempfile.TemporaryDirectory() as directory:
            binary = Path(directory) / "sitl.elf"
            binary.touch()
            args = mission.parse_arguments(["--binary", str(binary), "--eeprom", str(binary)])
        self.assertEqual((args.img_w, args.img_h, args.hfov),
                         (*mission.SIM_IMAGE_PX, mission.SIM_HFOV_DEG))

    def test_mission_leaves_the_nodes_tuning_to_their_yaml(self):
        """User decision 2026-12-14: the mission script does not tune apm_bridge or
        drone_interceptor. Besides the simulator's camera, IMU bias, v_des, thrust-axis drag, aim
        offset and diagnostics topic (and the handover's standing start) it writes nothing: the
        yaml's controller, gimbal, estimation, control, physics and leso values come out as they
        went in, launcher flight or handover, however low --guidance-speed is. (Until that day the
        script wrote the leso.* block, the gimbal window, the heading-rate limit, the speed caps and
        a v_pn_ref clamp from its own code.)"""
        def parameters():
            return {"leso": {"wo": 9.0, "aim_drop_m": 0.1, "N": 6.0},
                    "gimbal": {"use_gimbal": True, "gimbal_window_min_deg": 15.0,
                               "gimbal_window_keep_frac": 0.3},
                    "controller": {"v_des": 40.0, "v_pn_ref": 12.0, "max_yaw_rate": 0.1,
                                   "turn_radius_cap_factor": 0.9, "terminal_speed_floor": 9.0,
                                   "terminal_speed_los_rate_threshold": 0.4, "visual_speed_floor": 3.0,
                                   "standing_start": False, "visual_speed_slope": 1.2},
                    "estimation": {"gyro_attitude_during_mission": False},
                    "control": {"rate_control_attenuation": True},
                    "physics": {"v_climb": 17.0, "v_descent": 16.0, "max_tilt_deg": 70.0,
                                "max_tilt_terminal_deg": 72.0},
                    "camera": {"width_px": 1920, "height_px": 1200, "fov_deg": 71.51},
                    "imu_bias": [0.0026, -0.0014, 0.0675]}
        before = parameters()
        for extra in ({}, {"launcher": True}, {"launcher": False}, {"launcher": False, "interactive": True}):
            params = parameters()
            mission.apply_interceptor_profile(params, SimpleNamespace(**{"guidance_speed": 8.0, **extra}))
            expected = copy.deepcopy(before)
            expected["imu_bias"] = [0.0, 0.0, 0.0]
            expected["camera"] = {"width_px": 1536, "height_px": 960, "fov_deg": 72.0}
            expected["controller"]["v_des"] = 8.0                 # --guidance-speed, however low
            # the simulator plant's thrust-axis drag (the yaml's coefficient is the real machine's)
            expected["controller"]["axis_drag_coeff"] = mission.SIM_AXIS_DRAG_COEFF
            self.assertEqual(expected["controller"]["v_pn_ref"], 12.0)
            # the image brake (controller.visual_speed_slope) and estimation.* are the yaml's: the
            # node estimates no target width (until 2026-12-28 an imm_ukf backend did, and the
            # mission wrote that backend's width prior here)
            expected["leso"].update(debug_topic=mission.SIM_LESO_DEBUG_TOPIC, aim_drop_m=mission.SIM_AIM_DROP_M)
            if not extra.get("launcher", False) and not extra.get("interactive", False):
                expected["controller"]["standing_start"] = True    # the scripted handover
            self.assertEqual(params, expected, extra)
        # a --param the user set always wins over the simulator's values
        params = parameters()
        overrides = mission.apply_param_overrides(
            params, ["controller.v_des=33", "leso.aim_drop_m=0.05",
                     "imu_bias=[0.1, 0, 0]", "camera.width_px=1280", "controller.axis_drag_coeff=0.0"])
        mission.apply_interceptor_profile(params, SimpleNamespace(guidance_speed=20.0), overrides)
        self.assertEqual(params["controller"]["v_des"], 33.0)
        self.assertEqual(params["controller"]["axis_drag_coeff"], 0.0)   # e.g. a flight without the feed-forward
        self.assertEqual(params["leso"]["aim_drop_m"], 0.05)
        self.assertEqual(params["imu_bias"], [0.1, 0.0, 0.0])
        self.assertEqual((params["camera"]["width_px"], params["camera"]["height_px"]),
                         (1280, 960))                              # the keys not overridden: the simulator's

    def test_bridge_profile_leaves_the_gimbal_to_the_yaml(self):
        """apm_bridge's parameters come from parameters/sitl_parameters.yaml - the vehicle's gimbal
        included (upright C20S mount, encoder travel, AIM, MISSION window, tracking loop). The
        mission writes only the simulator's camera (user decision 2026-12-14). Until that day its
        launcher profile wrote the AIM and window numbers and a tracking loop of its own - 140
        deg/s and no rate feedforward against the vehicle's 600 deg/s and 1.0 - on a bridge whose
        window bounds did not follow the mount: how the simulator stayed healthy while the vehicle
        could not track anything below its AIM line."""
        def profile():
            return {"custom_link_bridge": {"ros__parameters": {
                "camera": {"width_px": 640, "height_px": 480, "fov_deg": 90.0, "intrinsics": [1.0] * 9},
                "gimbal": {"model": "C20S",
                           "mount_rotation": [0.0, 0.0, -1.0, 0.0, 1.0, 0.0, 1.0, 0.0, 0.0],
                           "pitch_aim": 10.0, "pitch_mission_min": -20.0, "pitch_mission_max": 70.0,
                           "pitch_travel_min": -110.0, "pitch_travel_max": 110.0,
                           "tracking_gain": 2.0, "tracking_max_rate": 600.0, "tracking_max_accel": 900.0,
                           "tracking_filter_tau": 0.12, "tracking_rate_feedforward": 1.0, "los_timeout": 0.5}}}}
        gimbal = profile()["custom_link_bridge"]["ros__parameters"]["gimbal"]
        data = profile()
        mission.apply_bridge_profile(data, SimpleNamespace())
        after = data["custom_link_bridge"]["ros__parameters"]
        self.assertEqual(after["gimbal"], gimbal)                # untouched: no launcher profile
        # the camera is the simulator's image, as fov_deg (intrinsics would take precedence)
        self.assertEqual(after["camera"], {"width_px": 1536, "height_px": 960, "fov_deg": 72.0})
        data = profile()
        mission.apply_bridge_profile(data, SimpleNamespace(img_w=1280, img_h=720, hfov=90.0))
        self.assertEqual(data["custom_link_bridge"]["ros__parameters"]["camera"],
                         {"width_px": 1280, "height_px": 720, "fov_deg": 90.0})
        # the simulator's bridge yaml is the vehicle's gimbal and tracking loop, element for element
        bridge_dir = Path.home() / "workspace/fpv_ws/src/apm_bridge/parameters"
        if (bridge_dir / "custom_link_parameters.yaml").exists():
            def gimbal_of(name):
                return yaml.safe_load((bridge_dir / name).read_text())[
                    "custom_link_bridge"]["ros__parameters"]["gimbal"]
            vehicle, simulator = gimbal_of("custom_link_parameters.yaml"), gimbal_of("sitl_parameters.yaml")
            for key in ("mount_rotation", "pitch_travel_min", "pitch_travel_max", "pitch_aim",
                        "pitch_mission_min", "pitch_mission_max", "tracking_gain", "tracking_max_rate",
                        "tracking_max_accel", "tracking_filter_tau", "los_timeout"):
                self.assertEqual(simulator[key], vehicle[key], key)
            self.assertEqual(simulator["tracking_rate_feedforward"],
                             vehicle.get("tracking_rate_feedforward", 1.0))
            for name, gimbal in (("vehicle", vehicle), ("simulator", simulator)):
                self.assertTrue(all(type(value) is float for value in gimbal["mount_rotation"]),
                                f"{name} mount_rotation elements must be float literals")
        else:
            self.skipTest(f"bridge parameters not on this machine: {bridge_dir}")
        # and no mission option selects a gimbal installation or tunes the nodes any more
        with tempfile.TemporaryDirectory() as directory:
            binary = Path(directory) / "sitl.elf"
            binary.touch()
            base = ["--binary", str(binary), "--eeprom", str(binary)]
            for gone in ("--gimbal-mount", "--climb-speed", "--turn-cap-factor", "--max-tilt",
                         "--terminal-floor", "--rate-control-attenuation", "--target-width",
                         "--guidance-backend"):
                with self.subTest(option=gone), contextlib.redirect_stderr(io.StringIO()), \
                        self.assertRaises(SystemExit) as error:
                    mission.parse_arguments(base + [gone, "1"])
                self.assertEqual(error.exception.code, 2)
            args = mission.parse_arguments(base)
            self.assertEqual(args.guidance_speed, 20)                    # v_des is still the mission's
            for name in ("climb_speed", "turn_cap_factor", "max_tilt", "terminal_floor",
                         "rate_control_attenuation", "target_width", "guidance_backend", "gimbal_mount"):
                self.assertFalse(hasattr(args, name), name)

    def test_simulator_thrust_axis_drag_is_the_plants(self):
        """controller.axis_drag_coeff is the plant's own: the mission writes the simulator's on every
        flight, and its value is the simulator plant's drag along the up axis recomputed from the
        plant's constants - so that a change of the plant (another propeller, another drag factor)
        shows up here as well."""
        # MultiRotorPhysicsBody::dragFactorUnit: body top face + rotors x disc area (pi x d^2 / 4) x the
        # simulator's rotor drag factor 4, times linear_drag_coefficient / 2, times the air density, per mass
        body_faces, propellers, diameter, disc_drag_factor, drag_factor, density, mass = 0.065 * 0.065, 4, 0.1778, 4, 1.3 / 4, 1.225, 2.0
        plants = (body_faces + propellers * disc_drag_factor * math.pi * (diameter / 2) ** 2) * drag_factor / 2 * density / mass
        self.assertAlmostEqual(mission.SIM_AXIS_DRAG_COEFF, plants, delta=0.0006)
        params = {"controller": {"axis_drag_coeff": 0.028}}       # the yaml's: the real machine's
        mission.apply_interceptor_profile(params, SimpleNamespace(guidance_speed=20.0))
        self.assertEqual(params["controller"]["axis_drag_coeff"], mission.SIM_AXIS_DRAG_COEFF)

    def test_leso_settings_are_the_yamls(self):
        """The leso.* tuning is config/interceptor_params.yaml's (user decision 2026-12-14; until
        then the mission rewrote the block from its own code). The mission adds only the
        simulator's aim offset and the diagnostics topic - since 2026-12-28 on every flight: the
        node's one guidance backend is the leso observer, and the mission no longer reads a
        guidance.backend (until then an imm_ukf backend shared the node and took neither value)."""
        def parameters():
            return {"leso": {"wo": 9.0, "N": 6.0, "aim_drop_m": 0.1},
                    "controller": {"v_pn_ref": 12.0, "standing_start": False},
                    "estimation": {"gyro_attitude_during_mission": False}, "control": {}, "physics": {}}
        leso = parameters()
        mission.apply_interceptor_profile(leso, SimpleNamespace(guidance_speed=20.0))
        self.assertEqual(leso["leso"], {"wo": 9.0, "N": 6.0, "aim_drop_m": mission.SIM_AIM_DROP_M,
                                        "debug_topic": mission.SIM_LESO_DEBUG_TOPIC})
        self.assertIs(leso["estimation"]["gyro_attitude_during_mission"], False)   # the yaml's, not forced

    def test_interceptor_profile_is_the_renamed_yaml_and_takes_only_the_simulators_values(self):
        """The node's profile is config/interceptor_params.yaml under interceptor_node - the file
        and the key start_ros reads (until 2026-12-28 the node was interceptor_node_relative_imm_ukf,
        and an imm_ukf backend's width prior estimation.w_guess, written by the mission from
        SIM_TARGET_WIDTH_M, lived in it; the node estimates no target width). On the real yaml the
        mission's writes are exactly the simulator's keys and nothing else: the yaml's
        leso.aim_drop_m is the real target's, not SIM_AIM_DROP_M, and its controller.visual_speed_slope
        - the image brake the report records as visual_speed_slope_per_m - stays the yaml's."""
        profile = Path.home() / "workspace/fpv_ws/src/drone_interceptor/config/interceptor_params.yaml"
        if not profile.exists():
            self.skipTest(f"interceptor profile not on this machine: {profile}")
        yaml_params = yaml.safe_load(profile.read_text())["interceptor_node"]["ros__parameters"]
        self.assertNotEqual(yaml_params["leso"]["aim_drop_m"], mission.SIM_AIM_DROP_M)   # the real target's
        slope = yaml_params["controller"].get("visual_speed_slope")     # the image brake, as the report records it
        for extra in ({}, {"launcher": True}):
            params = copy.deepcopy(yaml_params)
            mission.apply_interceptor_profile(params, SimpleNamespace(**{"guidance_speed": 20.0, **extra}))
            expected = copy.deepcopy(yaml_params)
            expected["imu_bias"] = [0.0, 0.0, 0.0]
            expected["camera"] = {**{key: value for key, value in yaml_params["camera"].items()
                                     if key != "intrinsics"},
                                  "width_px": 1536, "height_px": 960, "fov_deg": 72.0}
            expected["controller"].update(v_des=20.0, axis_drag_coeff=mission.SIM_AXIS_DRAG_COEFF)
            expected["leso"].update(debug_topic=mission.SIM_LESO_DEBUG_TOPIC, aim_drop_m=mission.SIM_AIM_DROP_M)
            if not extra:
                expected["controller"]["standing_start"] = True          # the scripted handover
            self.assertEqual(params, expected, extra)
            self.assertEqual(params["controller"].get("visual_speed_slope"), slope,
                             "the image brake is the yaml's: the mission writes none of it")

    def test_start_ros_prepares_the_profiles_in_the_guarded_order(self):
        """What start_ros hands the two nodes (prepare_interceptor_profile / prepare_bridge_profile).
        The function-level tests hand-apply the order; a swap in start_ros would pass them all:
        --param first, then the simulator's values, which skip every key the user set. The bridge
        gets its yaml plus the camera, and --pitch-aim only when given (user decision 2026-12-14:
        the mission does not tune the nodes)."""
        def interceptor_yaml():
            return {"interceptor_node": {"ros__parameters": {
                "leso": {"wo": 8.0, "aim_drop_m": 0.1},
                "controller": {"v_des": 40.0, "v_pn_ref": 12.0, "standing_start": False},
                "estimation": {"gyro_attitude_during_mission": True},
                "physics": {"max_tilt_deg": 65.0, "v_climb": 20.0}, "control": {}, "camera": {}}}}
        def bridge_yaml():
            return {"custom_link_bridge": {"ros__parameters": {
                "gimbal": {"pitch_aim": 10.0,
                           "mount_rotation": [0.0, 0.0, -1.0, 0.0, 1.0, 0.0, 1.0, 0.0, 0.0]},
                "camera": {"width_px": 640}}}}
        camera_args = dict(img_w=1536, img_h=960, hfov=72.0)
        with tempfile.TemporaryDirectory() as directory:
            out = Path(directory)
            # a handover whose --param overrides a simulator key and a tuning key: the user's
            # values stay, the simulator's go everywhere else
            profile = interceptor_yaml()
            overrides = mission.prepare_interceptor_profile(
                profile, out / "i1.yaml", SimpleNamespace(guidance_speed=8.0, launcher=False, **camera_args),
                ["leso.aim_drop_m=0.05", "physics.max_tilt_deg=95"])
            written = yaml.safe_load((out / "i1.yaml").read_text())["interceptor_node"]["ros__parameters"]
            self.assertEqual(overrides, {"leso.aim_drop_m": 0.05, "physics.max_tilt_deg": 95.0})
            self.assertEqual(written["leso"], {"wo": 8.0, "aim_drop_m": 0.05,
                                             "debug_topic": mission.SIM_LESO_DEBUG_TOPIC},
                             "the user's aim offset survives the simulator's write; the topic is still written")
            self.assertIs(written["controller"]["standing_start"], True, "a scripted handover declares it")
            self.assertEqual(written["controller"]["v_des"], 8.0)
            self.assertEqual(written["controller"]["v_pn_ref"], 12.0, "untouched, however low v_des")
            self.assertEqual(written["physics"]["max_tilt_deg"], 95.0, "the user's, not the yaml's")
            self.assertEqual(written["estimation"], {"gyro_attitude_during_mission": True},
                             "the yaml's estimation as it went in")
            self.assertEqual(written["camera"], {"width_px": 1536, "height_px": 960, "fov_deg": 72.0})
            # the order itself: the overrides read the yaml's types, never the values the simulator
            # writes (the node refuses a parameter of another type than the yaml declares) - so a
            # --param on a key the simulator writes takes the yaml's float even when the simulator's
            # value would be an int
            profile = interceptor_yaml()
            mission.prepare_interceptor_profile(
                profile, out / "i4.yaml", SimpleNamespace(guidance_speed=8, launcher=True, **camera_args),
                ["controller.v_des=33"])
            written = yaml.safe_load((out / "i4.yaml").read_text())["interceptor_node"]["ros__parameters"]
            self.assertEqual(written["controller"]["v_des"], 33.0)
            self.assertIs(type(written["controller"]["v_des"]), float, "typed from the yaml, not from the simulator")
            # a launcher flight: the simulator's values
            profile = interceptor_yaml()
            overrides = mission.prepare_interceptor_profile(
                profile, out / "i2.yaml", SimpleNamespace(guidance_speed=20.0, launcher=True, **camera_args), [])
            self.assertEqual(overrides, {})
            written = yaml.safe_load((out / "i2.yaml").read_text())["interceptor_node"]["ros__parameters"]
            self.assertEqual(written["leso"], {"wo": 8.0, "aim_drop_m": mission.SIM_AIM_DROP_M,
                                             "debug_topic": mission.SIM_LESO_DEBUG_TOPIC})
            self.assertIs(written["controller"]["standing_start"], False, "a launcher mission never declares it")
            self.assertEqual(written["estimation"], {"gyro_attitude_during_mission": True},
                             "the yaml's estimation as it went in")
            # a scripted handover: the standing start is declared
            profile = interceptor_yaml()
            mission.prepare_interceptor_profile(
                profile, out / "i3.yaml", SimpleNamespace(guidance_speed=20.0, launcher=False, **camera_args), [])
            written = yaml.safe_load((out / "i3.yaml").read_text())["interceptor_node"]["ros__parameters"]
            self.assertIs(written["controller"]["standing_start"], True)
            # the bridge: its yaml plus the camera; --pitch-aim only when given
            source = out / "sitl_parameters.yaml"
            source.write_text(yaml.safe_dump(bridge_yaml()))
            args = mission.prepare_bridge_profile(
                source, out / "b1.yaml", SimpleNamespace(pitch_aim=None, img_w=1280, img_h=720, hfov=90.0))
            self.assertEqual(args, [f"parameters:={out / 'b1.yaml'}"])
            bridge = yaml.safe_load((out / "b1.yaml").read_text())["custom_link_bridge"]["ros__parameters"]
            self.assertEqual(bridge["camera"], {"width_px": 1280, "height_px": 720, "fov_deg": 90.0})
            self.assertEqual(bridge["gimbal"], bridge_yaml()["custom_link_bridge"]["ros__parameters"]["gimbal"],
                             "the gimbal block is the yaml's: the mission writes none of it")
            args = mission.prepare_bridge_profile(
                source, out / "b2.yaml", SimpleNamespace(pitch_aim=55.0, img_w=1280, img_h=720, hfov=90.0))
            self.assertEqual(args, [f"parameters:={out / 'b2.yaml'}", "pitch_aim:=55.0"])

    @patch.object(mission, "ManagedProcess")
    @patch.object(mission, "log")
    @patch.object(mission.time, "sleep")
    @patch.object(mission.rclpy, "spin")
    @patch.object(mission.rclpy, "init")
    def test_start_ros_reads_the_renamed_profile_and_launches_the_renamed_node(self, _init, _spin, _sleep, _logged, process_class):
        """start_ros reads install/.../drone_interceptor/config/interceptor_params.yaml under
        interceptor_node, launches launch_interceptor.py with the profile it wrote and waits for the
        node's ready line; report.json's configuration carries the yaml's controller.visual_speed_slope
        (visual_speed_slope_per_m), the --param overrides and the values actually written. (Until
        2026-12-28 the node was interceptor_node_relative_imm_ukf, launched by
        launch_relative_imm_ukf.py from relative_imm_ukf_params.yaml, and the block carried its
        imm_ukf backend's per-pixel figures.) Nothing is started: the processes are mocks."""
        class Telemetry:
            """RosInterface stand-in whose IMU counter grows by 100 per poll (the rate check reads it)."""
            def __init__(self):
                self.count = 0

            @property
            def imu_count(self):
                self.count += 100
                return self.count

        interceptor_yaml = {"interceptor_node": {"ros__parameters": {
            "leso": {"wo": 8.0, "aim_drop_m": 0.1},
            "controller": {"v_des": 40.0, "v_pn_ref": 12.0, "standing_start": False,
                           "visual_speed_slope": 1.25, "visual_speed_floor": 11.0,
                           "terminal_speed_floor": 30.0, "terminal_speed_los_rate_threshold": 0.6,
                           "vertical_brake_accel": 0.0, "turn_radius_cap_factor": 1.0},
            "estimation": {"gyro_attitude_during_mission": True},
            "control": {"rate_control_attenuation": False},
            "physics": {"max_tilt_deg": 65.0, "v_climb": 20.0},
            "camera": {"width_px": 1920, "height_px": 1200, "fov_deg": 71.51},
            "imu_bias": [0.0026, -0.0014, 0.0675]}}}
        bridge_yaml = {"custom_link_bridge": {"ros__parameters": {
            "gimbal": {"pitch_aim": 10.0}, "camera": {"width_px": 640}}}}
        with tempfile.TemporaryDirectory() as directory, patch.object(mission, "RosInterface", Telemetry):
            ws = Path(directory)
            share = ws / "install/drone_interceptor/share/drone_interceptor/config"
            share.mkdir(parents=True)
            (share / "interceptor_params.yaml").write_text(yaml.safe_dump(interceptor_yaml))
            bridge_share = ws / "install/apm_bridge/share/apm_bridge/parameters"
            bridge_share.mkdir(parents=True)
            (bridge_share / "sitl_parameters.yaml").write_text(yaml.safe_dump(bridge_yaml))
            test = self.make_mission()
            test.workdir = ws / "mission"
            test.workdir.mkdir()
            test.args = SimpleNamespace(ros_ws=ws, guidance_speed=20.0, launcher=True, img_w=1536, img_h=960,
                                        hfov=72.0, pitch_aim=None, param=["leso.aim_drop_m=0.05"],
                                        balloon_motion="orbit", balloon_orbit_radius=20, balloon_orbit_speed=5)
            test.msp_request = Mock(return_value=bytes([1, 12]))          # a GPS fix: 12 sats
            test.start_tracker = Mock()
            test.wait_for_ros_topic = Mock()
            test.start_ros()
            # the bridge: its yaml plus the camera; the interceptor: launch_interceptor.py with the
            # profile start_ros wrote, then its ready line
            started = process_class.call_args_list
            self.assertEqual([c.args[0] for c in started], ["apm_bridge", "interceptor"])
            self.assertIn("ros2 launch apm_bridge sitl.launch.py parameters:="
                          f"{ws / 'mission/bridge_parameters.yaml'}", started[0].args[1][2])
            self.assertIn("ros2 launch drone_interceptor launch_interceptor.py use_simulation:=False "
                          f"use_radar:=False parameters:={ws / 'mission/interceptor_parameters.yaml'}",
                          started[1].args[1][2])
            self.assertEqual(started[1].kwargs["log_path"], ws / "mission/interceptor.log")
            process_class.return_value.wait_for_log.assert_has_calls(
                [call("Custom link up", mission.LINK_WAIT), call("Interceptor node ready", 30)])
            test.wait_for_ros_topic.assert_called_once_with("/fpv/control_command", 30)
            # the profile the node was launched with: the yaml's under the renamed key, --param first
            document = yaml.safe_load((ws / "mission/interceptor_parameters.yaml").read_text())
            self.assertEqual(list(document), ["interceptor_node"])
            written = document["interceptor_node"]["ros__parameters"]
            self.assertEqual(written["leso"], {"wo": 8.0, "aim_drop_m": 0.05,
                                             "debug_topic": mission.SIM_LESO_DEBUG_TOPIC})
            self.assertEqual(written["controller"]["v_des"], 20.0)
            self.assertEqual(written["controller"]["visual_speed_slope"], 1.25)
            self.assertIs(written["controller"]["standing_start"], False)      # a launcher flight
            self.assertEqual(written["camera"], {"width_px": 1536, "height_px": 960, "fov_deg": 72.0})
        # the report's configuration: the yaml's image brake, the overrides, what was written
        configuration = test.report["configuration"]
        self.assertEqual(configuration["visual_speed_slope_per_m"], 1.25)
        self.assertEqual(configuration["param_overrides"], {"leso.aim_drop_m": 0.05})
        self.assertEqual(configuration["guidance_speed_m_s"], 20.0)
        self.assertEqual(configuration["climb_speed_limit_m_s"], 20.0)
        self.assertEqual(configuration["turn_cap_factor"], 1.0)
        self.assertIs(configuration["rate_control_attenuation"], False)
        self.assertIs(configuration["gyro_attitude_during_mission"], True)
        self.assertEqual(test.max_tilt_deg, 65.0)
        # the per-pixel figures of the imm_ukf backend left the block with the backend (2026-12-28)
        for gone in ("visual_speed_gain", "terminal_speed_bbox_threshold_px", "target_axial_feedforward_limit_m_s"):
            self.assertNotIn(gone, configuration)

    def test_the_yaml_config_takes_no_return_as_a_boolean_only(self):
        # a store_true option in the YAML config: a bool, never the string "false" (which is true
        # to Python) - the return would be skipped on a file that says false
        parser = argparse.ArgumentParser()
        parser.add_argument("--no-return", action="store_true")
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "mission.yaml"
            for text, wanted in (("no_return: true\n", True), ("no_return: false\n", False)):
                path.write_text(text)
                parser.set_defaults(**mission.load_yaml_config(path, parser))
                self.assertIs(parser.parse_args([]).no_return, wanted)
            for refused in ('no_return: "false"\n', "no_return: 1\n"):
                path.write_text(refused)
                with self.assertRaisesRegex(ValueError, "invalid YAML value for no_return"):
                    mission.load_yaml_config(path, parser)

    def test_the_tracker_confidence_threshold_is_passed_only_when_asked(self):
        # --tracker-conf (the remedy for a detector that keeps losing the balloon at the launch,
        # 2026-12-18): the tracker's launch arguments, and nothing else, change
        self.assertEqual(mission.tracker_launch_args(), ["show_video:=True", "publish_prediction:=False"])
        self.assertEqual(mission.tracker_launch_args(0.25),
                         ["show_video:=True", "publish_prediction:=False", "yolo_conf_threshold:=0.25"])
        # launch_ros reads the argument with yaml.safe_load: no exponent form ("1e-05" would be a
        # string, and the tracker would die on a parameter of the wrong type)
        self.assertEqual(mission.tracker_launch_args(0.0001)[-1], "yolo_conf_threshold:=0.0001")
        self.assertEqual(mission.tracker_launch_args(0.1)[-1], "yolo_conf_threshold:=0.1")
        for value in (0.0001, 0.1, 0.25, 0.5, 0.9999):
            self.assertIsInstance(yaml.safe_load(mission.tracker_launch_args(value)[-1].split(":=")[1]), float)
        # and it reaches the tracker's launch: the launch arguments of the process that is started
        with tempfile.TemporaryDirectory() as directory, patch.object(mission, "ManagedProcess") as process, \
                patch.object(mission, "log"):
            test = self.make_mission()
            test.workdir = Path(directory)
            test.args = SimpleNamespace(tracker_conf=0.25)
            test.ros_launch_argv = Mock(return_value=["ros2", "launch", "airsim_tracker", "launch.py"])
            test.wait_for_ros_topic = Mock()
            test.processes = []
            test.start_tracker()
            self.assertEqual(process.call_args.args[0], "airsim_tracker")
            self.assertEqual(test.ros_launch_argv.call_args.args[2][-1], "yolo_conf_threshold:=0.25")
            self.assertEqual(test.ros_launch_argv.call_args.args[:2], ("airsim_tracker", "launch.py"))
            process.return_value.start.assert_called_once_with()
            self.assertEqual(test.processes, [process.return_value])
            test.wait_for_ros_topic.assert_called_once_with("/fpv/target_bbox", 30)
            # not asked: the two arguments every flight had before 2026-12-18
            process.reset_mock()
            test.ros_launch_argv.reset_mock()
            test.args = SimpleNamespace(tracker_conf=None)
            test.start_tracker()
            self.assertEqual(test.ros_launch_argv.call_args.args[2],
                             ["show_video:=True", "publish_prediction:=False"])
        here = Path(mission.__file__).resolve()
        base = ["--binary", str(here), "--eeprom", str(here)]          # only parsed, nothing is run
        args = mission.parse_arguments([*base, "--tracker-conf", "0.25"])
        self.assertEqual(args.tracker_conf, 0.25)
        self.assertIsNone(mission.parse_arguments([*base]).tracker_conf)
        for refused in ("0", "1", "1.5", "-0.1", "nan", "0.00001"):
            with self.subTest(refused=refused), contextlib.redirect_stderr(io.StringIO()), \
                    self.assertRaises(SystemExit) as error:
                mission.parse_arguments([*base, "--tracker-conf", refused])
            self.assertEqual(error.exception.code, 2)
        self.assertEqual(mission.parse_arguments([*base, "--tracker-conf", "0.0001"]).tracker_conf, 0.0001)

    def test_safety_envelope_uses_the_profile_tilt_cap(self):
        """envelope_exceeded's attitude bound follows physics.max_tilt_deg of the profile start_ros
        loaded (it used to follow the removed --max-tilt option): 4 deg of margin over it, never
        below 89 deg."""
        test = self.make_mission()
        test.origin = (0.0, 0.0, 0.0)
        level = {"pos": (0.0, 0.0, -50.0), "rpy": (0.0, 0.0, 0.0), "vel": (0.0, 0.0, 0.0)}
        self.assertIsNone(test.envelope_exceeded(level), "unset cap: 89 deg floor")
        self.assertIsNone(test.envelope_exceeded({**level, "rpy": (0.0, 80.0, 0.0)}))
        self.assertIsNotNone(test.envelope_exceeded({**level, "rpy": (0.0, 90.0, 0.0)}))
        test.max_tilt_deg = 95.0
        self.assertIsNone(test.envelope_exceeded({**level, "rpy": (0.0, 98.0, 0.0)}), "95 + 4: the floor no longer binds")
        self.assertIsNotNone(test.envelope_exceeded({**level, "rpy": (0.0, 99.5, 0.0)}))
        self.assertIsNotNone(test.envelope_exceeded({**level, "rpy": (100.0, 0.0, 0.0)}), "roll counts too")

    def test_param_overrides_infer_types_and_take_arrays(self):
        """--param k=v (start_ros): the value takes the type the key already has in the profile -
        the node refuses a parameter of another type - and an array parameter takes a list of
        numbers, never a string (a string there kept the node from starting)."""
        params = {"leso": {"wo": 8.0, "N": 5.0, "debug_topic": "/fpv/leso/debug"},
                  "camera": {"width_px": 1536, "fov_deg": 72.0},
                  "leso.debug_topic_like": "x", "imu_bias": [0.0, 0.0, 0.0]}
        out = mission.apply_param_overrides(params, ["leso.wo=10", "camera.width_px=1280",
                                                     "camera.fov_deg=90", "leso.debug_topic=/tmp/leso_debug",
                                                     "imu_bias=[0.1, 0, 0]", "leso.new_key=2.5",
                                                     "new.group.flag=true"])
        self.assertEqual(out, {"leso.wo": 10.0, "camera.width_px": 1280, "camera.fov_deg": 90.0,
                               "leso.debug_topic": "/tmp/leso_debug", "imu_bias": [0.1, 0, 0],
                               "leso.new_key": 2.5, "new.group.flag": True})
        self.assertIs(type(params["leso"]["wo"]), float)
        self.assertIs(type(params["camera"]["width_px"]), int)
        self.assertIs(params["new"]["group"]["flag"], True)
        for refused, message in ((["leso.wo"], "key=value"), (["imu_bias=[a, b]"], "list of numbers"),
                                 (["imu_bias=[0.1, 0, 0"], "list of numbers"), (["imu_bias=[true, 0, 0]"], "list")):
            with self.subTest(refused=refused), self.assertRaisesRegex(RuntimeError, message):
                mission.apply_param_overrides({"leso": {"wo": 8.0}, "imu_bias": [0.0, 0.0, 0.0]}, refused)

    def airborne_after_engagement(self, speeds, modes_after_disarm=()):
        """A craft still in the air, armed, after its engagement (--no-return): the speeds `speeds`
        (one per poll of the wait, the last repeats), still armed when the wait ends, and the mode
        lists `modes_after_disarm` (one per poll of the disarm's confirmation). Returns (mission, clock)."""
        test = self.make_mission()
        test.launcher = SimpleNamespace(released=True, pivot=(0.0, 0.0, 0.0))
        test.origin = (0.0, 0.0, 0.0)
        test.rc = Mock()
        readings = itertools.chain(speeds, itertools.repeat(speeds[-1]))
        test.sample = Mock(side_effect=lambda: {"modes": [0], "vel": (next(readings), 0.0, 0.0),
                                                 "pos": (0.0, 0.0, -30.0)})
        test.modes = Mock(side_effect=[([0], 0), *[(list(m), 0) for m in modes_after_disarm]])
        test.stop_live_mission = Mock()
        clock = SimpleNamespace(t=1000.0)
        clock.monotonic = lambda: clock.t
        clock.sleep = lambda s: setattr(clock, "t", clock.t + s)
        return test, clock

    def end_without_return(self, test, clock):
        with patch.object(mission.time, "monotonic", clock.monotonic), \
                patch.object(mission.time, "sleep", clock.sleep), patch.object(mission, "log"):
            return test.end_without_return()

    def test_success_requires_hit_return_and_no_error(self):
        passed = {"intercept": {"outcome": "hit"}, "rth": {"outcome": "returned"}}
        self.assertTrue(mission.mission_passed(passed, None))
        self.assertFalse(mission.mission_passed(passed, RuntimeError("cleanup failed")))
        self.assertFalse(mission.mission_passed({"intercept": {"outcome": "hit"}}, None))
        self.assertFalse(mission.mission_passed(
            {"intercept": {"outcome": "lost"}, "rth": {"outcome": "returned"}}, None))
        self.assertFalse(mission.mission_passed(
            {"intercept": {"outcome": "hit"}, "rth": {"outcome": "failed"}}, None))

    def test_a_flight_that_skips_the_return_is_judged_on_its_intercept(self):
        # --no-return (2026-12-18): the return is recorded as skipped and is not a verdict
        skipped = {"intercept": {"outcome": "hit"}, "rth": {"outcome": "skipped"}}
        self.assertTrue(mission.mission_passed(skipped, None))
        self.assertFalse(mission.mission_passed(skipped, RuntimeError("cleanup failed")))
        self.assertFalse(mission.mission_passed(
            {"intercept": {"outcome": "opening_range"}, "rth": {"outcome": "skipped"}}, None))

    def test_without_a_return_the_craft_is_left_to_come_down_then_disarmed(self):
        # falling, then still for a second: the throttle went low with MISSION off, the disarm
        # followed through the RC stream and was confirmed, the return is recorded as skipped
        test, clock = self.airborne_after_engagement([6.0, 5.0, 0.1, 0.1, 0.1, 0.1, 0.1, 0.1, 0.1, 0.1, 0.1],
                                                     modes_after_disarm=([0], []))
        self.end_without_return(test, clock)
        test.stop_live_mission.assert_called_once_with()
        self.assertEqual(test.rc.set.call_args_list, [
            call(roll=1500, pitch=1500, yaw=1500, throttle=1000, trigger=1000),
            call(arm=1000, throttle=1000, yaw=1500, trigger=1000, switch3=1000)])
        test.rc.set_mode.assert_called_once_with("ACRO")
        # (two polls moving, then a second at rest: 1.2 s)
        self.assertEqual(test.report["phases"]["rth"], {"outcome": "skipped", "reason": "--no-return", "down_s": 1.2})
        # never still, but the bridge's stop had already disarmed it: disarmed is down (only a
        # craft still armed at the timeout is a failed return, see above), and the wait is bounded
        test, clock = self.airborne_after_engagement([3.0], modes_after_disarm=([], ))
        test.modes = Mock(return_value=([], 0))
        self.end_without_return(test, clock)
        self.assertEqual(test.report["phases"]["rth"]["down_s"], round(mission.NO_RETURN_WAIT_S, 1))
        self.assertEqual(mission.NO_RETURN_WAIT_S, 20.0)
        # still, moving again, still once more: only the second spell counts, and it must last
        # the whole second (6 polls still, 1 moving, 4 still = 1.1 s: not yet; then still)
        test, clock = self.airborne_after_engagement([0.1] * 6 + [1.0] + [0.1] * 200, modes_after_disarm=([0], []))
        self.end_without_return(test, clock)
        self.assertAlmostEqual(test.report["phases"]["rth"]["down_s"], 1.7)
        # a craft that ends high gets height / 4 m/s + 10 s to come down, the 20 s floor otherwise
        test, clock = self.airborne_after_engagement([6.0] * 200, modes_after_disarm=([], ))
        test.gt = Mock(return_value={"pos": (0.0, 0.0, -85.0)})
        with self.assertRaisesRegex(RuntimeError, "had not come down within 31 s"):
            self.end_without_return(test, clock)
        self.assertEqual(test.report["phases"]["rth"], {"outcome": "failed", "reason": "--no-return",
                                                        "down_s": 31.3})        # 85 m / 4 m/s + 10 s, to the poll
        self.assertEqual(test.rc.set.call_args_list[-1], call(arm=1000, throttle=1000, yaw=1500,
                                                               trigger=1000, switch3=1000))   # disarmed anyway
        # the simulator's state is watched for divergence while it comes down, as the return does
        test, clock = self.airborne_after_engagement([6.0] * 200, modes_after_disarm=([], ))
        test.check_not_diverged = Mock(side_effect=RuntimeError("simulator physics diverged"))
        with self.assertRaisesRegex(RuntimeError, "simulator physics diverged"):
            self.end_without_return(test, clock)
        # the bridge's collision stop disarmed it during the wait: nothing to send
        test, clock = self.airborne_after_engagement([8.0], modes_after_disarm=())
        test.modes = Mock(return_value=([], 0))
        self.end_without_return(test, clock)
        self.assertEqual(test.rc.set.call_args_list, [
            call(roll=1500, pitch=1500, yaw=1500, throttle=1000, trigger=1000)])
        self.assertEqual(test.report["phases"]["rth"]["outcome"], "skipped")
        # a disarm the FC does not confirm is an error, not a craft left armed
        test, clock = self.airborne_after_engagement([0.1] * 11, modes_after_disarm=([0],) * 200)
        with self.assertRaisesRegex(RuntimeError, "FC did not confirm the --no-return disarm"):
            self.end_without_return(test, clock)

    def test_without_a_return_a_craft_with_nothing_to_return_ends_as_before(self):
        on_ground = self.make_mission()
        on_ground.launcher = None                     # armed at the origin, never took off
        on_ground.armed_once = True
        on_ground.origin = (0.0, 0.0, 0.0)
        on_ground.gt = Mock(return_value={"pos": (0.0, 0.0, -0.2)})
        on_ground.rc = Mock()
        on_ground.report["phases"] = {}
        with patch.object(mission, "log"):
            on_ground.end_without_return()
        self.assertEqual(on_ground.report["phases"]["rth"], {"outcome": "not-launched-home", "reason": "on the ground"})
        on_ground.rc.set.assert_not_called()
        held = self.make_mission()
        held.launcher = SimpleNamespace(released=False, pivot=(0.0, 0.0, 0.0), handheld=None)
        held.rc = Mock()
        held.report["phases"] = {}
        with patch.object(mission, "log"):
            held.end_without_return()
        self.assertEqual(held.report["phases"]["rth"], {"outcome": "not-launched-home"})
        held.rc.set.assert_called_once_with(arm=1000, throttle=1000)

    def test_the_return_is_skipped_only_when_asked(self):
        class AfterTheReturn(BaseException):      # run() reports exceptions of the return as RTH FAIL
            pass

        def ends(**options):
            test = self.make_mission()
            test.args = SimpleNamespace(interactive=False, aim_only=False, **options)
            test.armed_once, test.hard_collision, test.balloon = True, False, None
            test.preflight = Mock()
            test.start_sitl = Mock()
            test.start_ros = Mock()
            test.align_ground_yaw = Mock()
            test.calibrate_gimbal_aim = Mock()
            test.arm_fc = Mock()
            test.post_arm_yaw_check = Mock()
            test.start_tracking = Mock()
            test.run_intercept = Mock(return_value={})
            test.teardown = Mock()
            for name in ("return_home", "end_without_return"):
                setattr(test, name, Mock(side_effect=AfterTheReturn(name)))
            with self.assertRaises(AfterTheReturn) as error:
                test.run()
            return error.exception.args[0], test
        self.assertEqual(ends(no_return=True)[0], "end_without_return")
        self.assertEqual(ends(no_return=False)[0], "return_home")
        self.assertEqual(ends()[0], "return_home")          # the option not heard of: the return

    @patch.object(mission.time, "sleep")
    def test_rc_trigger_waits_for_bridge_ack_and_resets_channel(self, sleep):
        test = self.make_mission()
        test.rc = Mock(error=None)
        test.ros_iface = Mock()
        test.ros_iface.trigger_seen.side_effect = [False, False, True]
        with patch.object(mission.time, "monotonic", side_effect=itertools.count(1, .05)):
            test.pulse_rc_trigger("MISSION")
        self.assertEqual(test.rc.set.call_args_list,
                         [call(trigger=1000), call(trigger=2000), call(trigger=1000)])
        self.assertEqual(test.ros_iface.trigger_seen.call_count, 3)
        test.ros_iface.publish_trigger.assert_not_called()
        sleep.assert_any_call(.15)

    @patch.object(mission.time, "sleep")
    def test_rc_trigger_timeout_is_an_error_and_still_releases_switch(self, _sleep):
        test = self.make_mission()
        test.rc = Mock(error=None)
        test.ros_iface = Mock()
        test.ros_iface.trigger_seen.return_value = False
        with patch.object(mission.time, "monotonic", side_effect=itertools.count(1)), \
                self.assertRaisesRegex(RuntimeError, "bridge did not emit MISSION"):
            test.pulse_rc_trigger("MISSION")
        self.assertEqual(test.rc.set.call_args, call(trigger=1000))

    @patch.object(mission.time, "sleep")
    def test_rc_stream_failure_cannot_fake_a_bridge_trigger(self, _sleep):
        test = self.make_mission()
        test.rc = Mock(error=OSError("RC send failed"))
        test.ros_iface = Mock()
        with self.assertRaisesRegex(RuntimeError, "RC stream failed"):
            test.pulse_rc_trigger("MISSION")
        self.assertEqual(test.rc.set.call_args, call(trigger=1000))
        test.ros_iface.trigger_seen.assert_not_called()

    @patch.object(mission.time, "sleep")
    def test_rc_trigger_releases_launcher_while_waiting_for_ack(self, _sleep):
        test = self.make_mission()
        test.rc = Mock(error=None)
        test.ros_iface = Mock(control_sequence=1)
        test.ros_iface.trigger_seen.side_effect = [False, True]
        test.launcher = Mock(released=False)
        test.launcher.release.side_effect = lambda: setattr(test.launcher, "released", True)
        result = {}
        test.pulse_rc_trigger("MISSION", on_poll=lambda: test.release_launcher_on_command(0, 0, result))
        test.launcher.release.assert_called_once()
        self.assertIn("launcher_release_s", result)

    @patch.object(mission.time, "sleep")
    def test_collision_disarms_immediately_without_waiting_for_dismiss_pulse(self, _sleep):
        test = self.prepare_intercept([{"vel": (0, 0, 0), "distance": 10}])
        test.client.simGetCollisionInfo.return_value = SimpleNamespace(
            has_collided=True, time_stamp=2, object_name="Landscape_1")
        with self.assertRaisesRegex(RuntimeError, "non-target collision"):
            test.run_intercept(trigger_mission=False)
        test.rc.set.assert_called_once_with(
            trigger=1000, arm=1000, throttle=1000, switch3=1000)
        test.pulse_rc_trigger.assert_not_called()
        test.ros_iface.publish_offboard.assert_not_called()

    def test_ros_observer_creates_no_function_publishers(self):
        with patch.object(mission.Node, "__init__", return_value=None), \
                patch.object(mission.RosInterface, "create_subscription"), \
                patch.object(mission.RosInterface, "create_publisher") as publish:
            mission.RosInterface()
        publish.assert_not_called()

    def make_observer(self):
        with patch.object(mission.Node, "__init__", return_value=None), \
                patch.object(mission.RosInterface, "create_subscription"):
            return mission.RosInterface()

    @patch.object(mission.time, "monotonic", return_value=100)
    def test_mission_event_keeps_rc_edge_baseline_for_late_supervision(self, _clock):
        observer = self.make_observer()
        channels = [1000] * 16
        observer.record_rc(SimpleNamespace(channels=channels))
        channels[7] = 2000
        observer.record_rc(SimpleNamespace(channels=channels))
        observer.control_received(SimpleNamespace(armed=True, control_mode=mission.ControlCommand.BODY_RATES))
        observer.record_rc(SimpleNamespace(channels=channels))  # Held high must not recapture.
        observer.record_trigger(SimpleNamespace(frame_id="MISSION"))
        self.assertEqual(observer.control_sequence, 1)
        self.assertEqual(observer.mission_event, (100, 0))
        observer.record_mission_state(SimpleNamespace(data=True))
        observer.record_mission_state(SimpleNamespace(data=False))
        self.assertEqual(observer.mission_active_since, 100)

    def test_launch_hold_waits_for_the_delay_after_the_first_command(self):
        observer = self.make_observer()
        self.assertTrue(observer.launch_hold_expired(0, 0.0))      # no hold configured: release at once
        with patch.object(mission.time, "monotonic", return_value=100):
            observer.control_received(SimpleNamespace(armed=True, control_mode=mission.ControlCommand.BODY_RATES))
            observer.control_received(SimpleNamespace(armed=True, control_mode=mission.ControlCommand.BODY_RATES))
            self.assertFalse(observer.launch_hold_expired(0, 0.2))
            self.assertFalse(observer.launch_hold_expired(1, 0.2))   # keyed on the first command after each baseline
        with patch.object(mission.time, "monotonic", return_value=100.15):
            self.assertFalse(observer.launch_hold_expired(0, 0.2))
        with patch.object(mission.time, "monotonic", return_value=100.21):
            self.assertTrue(observer.launch_hold_expired(0, 0.2))
        self.assertTrue(observer.launch_hold_expired(7, 0.2))        # no command seen after that baseline yet

    def test_truth_snap_option_parses_sorted_and_rejects_malformed_items(self):
        self.assertEqual(mission.parse_truth_snaps(None), [])       # off by default
        self.assertEqual(mission.parse_truth_snaps(["2:0:38:0", "0.5:10:-20:5"]),
                         [(0.5, 10.0, -20.0, 5.0), (2.0, 0.0, 38.0, 0.0)])
        for bad in ("1:0:38", "1:0:38:0:0", "-1:0:38:0", "a:0:38:0", "1:0:nan:0"):
            with self.assertRaises(ValueError, msg=bad):
                mission.parse_truth_snaps([bad])

    def test_twist_freeze_option_parses_sorted_and_rejects_malformed_items(self):
        self.assertEqual(mission.parse_twist_freezes(None), [])     # off by default
        self.assertEqual(mission.parse_twist_freezes(["2:150:attitude", "0.5:200"]),
                         [(0.5, 200.0, False), (2.0, 150.0, True)])
        for bad in ("1", "1:0", "1:-5", "1:150:foo", "1:150:attitude:x", "-1:150", "a:150", "1:inf"):
            with self.assertRaises(ValueError, msg=bad):
                mission.parse_twist_freezes([bad])

    def test_both_arm_paths_use_the_same_verification(self):
        test = self.make_mission()
        test.rc = Mock()
        test.ros_iface = Mock()
        test.wait = Mock(return_value={"modes": [0]})
        test.origin = (0, 0, 0)
        test.verify_arm_edge = Mock()
        test.arm_fc()
        test.verify_arm_edge.assert_called_once_with({"modes": [0]}, ANY)
        test.verify_arm_edge.reset_mock()
        state = {"pos": (0, 0, 0), "modes": [0]}
        test.interactive_armed(state, since=123)
        test.verify_arm_edge.assert_called_once_with(state, 123)

    @patch.object(mission.time, "sleep")
    @patch.object(mission.time, "monotonic", return_value=101)
    def test_same_mission_trace_has_identical_results_for_both_rc_sources(self, _clock, _sleep):
        for outcome in ("hit", "lost", "dismissed", "user_rth"):
            results = []
            for scripted in (True, False):
                with self.subTest(outcome=outcome, scripted=scripted):
                    test = self.prepare_intercept(
                        [{"vel": (3, 4, -2), "distance": .75 if outcome == "hit" else 10}],
                        mission_active=outcome == "hit")
                    test.ros_iface.mission_event = (100, 0)
                    test.ros_iface.mission_active_since = 100
                    test.ros_iface.trigger_seen.side_effect = lambda frame, since: (
                        outcome == "dismissed" and frame == "DISMISS")
                    test.pulse_rc_trigger = Mock()
                    test.rth_dial_active.return_value = outcome == "user_rth"
                    if not scripted:
                        test.rc = None
                    results.append(test.run_intercept(trigger_mission=scripted))
                    self.assertEqual(results[-1]["outcome"], outcome)
                    self.assertEqual(test.pulse_rc_trigger.call_count, int(scripted))
            self.assertEqual(results[0], results[1])

    @patch.object(mission.time, "sleep")
    @patch.object(mission.time, "monotonic", return_value=100)
    def test_same_rescue_trace_has_identical_checks_for_both_rc_sources(self, _clock, _sleep):
        results = []
        for scripted in (True, False):
            test = self.prepare_return(
                {"pos": (100.1, -30.1, -3), "vel": (0, 0, 0), "modes": []}, 200)
            if not scripted:
                test.rc = None
            test.return_home(dial_engaged=not scripted)
            results.append(test.report["phases"]["rth"])
            test.ros_iface.publish_trigger.assert_not_called()
            test.ros_iface.publish_offboard.assert_not_called()
        self.assertEqual(results[0], results[1])

    @patch.object(mission.time, "sleep")
    def test_native_mission_does_not_wait_for_relock_before_releasing_launcher(self, _sleep):
        test = self.prepare_intercept([{"vel": (0, 0, 0), "distance": .75}])
        test.rc = None
        test.ros_iface.tracker_state = 1
        test.ros_iface.control_sequence = 1  # First command arrived before supervision.
        test.launcher = SimpleNamespace(released=False, stowed=True, release=Mock())
        test.launcher.release.side_effect = lambda: setattr(test.launcher, "released", True)
        result = test.run_intercept(trigger_mission=False)
        self.assertEqual(result["outcome"], "hit")
        test.launcher.release.assert_called_once()

    @patch.object(mission.time, "sleep")
    def test_false_before_true_mission_state_is_not_a_premature_end(self, _sleep):
        test = self.prepare_intercept([
            {"vel": (0, 0, 0), "distance": 10},
            {"vel": (0, 0, 0), "distance": .75}], mission_active=False)
        test.ros_iface.mission_active_since = 0
        self.assertEqual(test.run_intercept(trigger_mission=False)["outcome"], "hit")

    @patch.object(mission.time, "sleep")
    @patch.object(mission.time, "monotonic", return_value=106)
    def test_missing_interceptor_mission_ack_fails_instead_of_flying_blind(self, _clock, _sleep):
        test = self.prepare_intercept([{"vel": (0, 0, 0), "distance": 10}])
        test.ros_iface.mission_event = (100, 0)
        test.ros_iface.mission_active_since = 0
        with self.assertRaisesRegex(RuntimeError, "did not acknowledge"):
            test.run_intercept(trigger_mission=False)

    @patch.object(mission.time, "sleep")
    def test_disarm_during_mission_is_rejected_with_either_rc_source(self, _sleep):
        for scripted in (True, False):
            test = self.prepare_intercept([
                {"vel": (0, 0, 0), "distance": 10, "modes": []}])
            if not scripted:
                test.rc = None
            with self.subTest(scripted=scripted), \
                    self.assertRaisesRegex(RuntimeError, "disarmed during MISSION"):
                test.run_intercept(trigger_mission=scripted)

    # ------------------------------------------------------------ interactive

    def make_interactive(self, samples, dials, timeout=100, **ros):
        test = self.make_mission()
        test.args = SimpleNamespace(interactive_timeout=timeout)
        test.t0 = 0
        test.origin = (0, 0, 0)
        test.launcher = None
        test.rc = None
        ros.setdefault("tracker_state", 2)
        ros.setdefault("mission_state", False)
        ros.setdefault("rc_in", [1000] * 16)
        ros.setdefault("triggers", [])
        test.ros_iface = Mock(**ros)
        test.ros_iface.trigger_seen.return_value = False
        test.sample = Mock(side_effect=samples)
        test.rth_dial_active = Mock(side_effect=dials)
        test.envelope_exceeded = Mock(return_value=None)
        return test

    def test_interactive_pass_criteria(self):
        self.assertTrue(mission.interactive_passed({}, None))
        self.assertTrue(mission.interactive_passed(
            {"interactive_missions": [{"outcome": "hit"}]}, None))
        self.assertTrue(mission.interactive_passed(
            {"interactive_missions": [{"outcome": "user_rth"}],
             "rth": {"outcome": "returned"}}, None))
        self.assertTrue(mission.interactive_passed(
            {"interactive_missions": [{"outcome": "dismissed"}]}, None))
        self.assertTrue(mission.interactive_passed(
            {"rth": {"outcome": "not-launched-home"}}, None))
        self.assertFalse(mission.interactive_passed(
            {"interactive_missions": [{"outcome": "lost"}]}, None))
        self.assertFalse(mission.interactive_passed(
            {"interactive_missions": [{"outcome": "hit"}, {"outcome": "hit"}],
             "rth": {"outcome": "failed"}}, None))
        self.assertFalse(mission.interactive_passed({}, RuntimeError("session crashed")))

    def test_rc_channel_reads_bridge_mirror_with_staleness(self):
        test = self.make_mission()
        channels = [1000] * 16
        channels[mission.joystick.RC_CHANNEL_INDICES["mode6"]] = 1900
        test.ros_iface = SimpleNamespace(rc_in=channels, rc_in_stamp=time.monotonic())
        self.assertEqual(test.rc_channel("mode6"), 1900)
        self.assertTrue(test.rth_dial_active())
        test.ros_iface.rc_in_stamp = time.monotonic() - 5
        self.assertIsNone(test.rc_channel("mode6"))
        self.assertFalse(test.rth_dial_active())

    @patch.object(mission.time, "sleep")
    def test_interactive_session_flies_arm_mission_rth(self, _sleep):
        test = self.make_interactive(
            samples=[{"pos": (0, 0, 0), "rpy": (0, 0, 0), "modes": mode}
                     for mode in ([], [0], [0], [0])],
            dials=[False, False, False, True])
        test.ros_iface.trigger_seen.side_effect = [False, True]
        test.interactive_armed = Mock()
        test.supervise_interactive_mission = Mock()
        test.interactive_return_home = Mock()
        with patch.object(mission.time, "monotonic", side_effect=itertools.count(1)):
            test.interactive_mission()
        test.interactive_armed.assert_called_once()
        # arm-edge anchor: the time of the last DISarmed sample
        anchor = test.interactive_armed.call_args.args[1]
        self.assertIsInstance(anchor, (int, float))
        test.supervise_interactive_mission.assert_called_once()
        test.interactive_return_home.assert_called_once()

    @patch.object(mission.time, "sleep")
    def test_interactive_disarm_on_ground_ends_the_session(self, _sleep):
        test = self.make_interactive(
            samples=[{"pos": (0, 0, 0), "rpy": (0, 0, 0), "modes": []},
                     {"pos": (0, 0, 0), "rpy": (0, 0, 0), "modes": [0]},
                     {"pos": (0, 0, 0), "rpy": (0, 0, 0), "modes": []}],
            dials=[False, False, False])
        test.interactive_armed = Mock()
        with patch.object(mission.time, "monotonic", side_effect=itertools.count(1)):
            test.interactive_mission()
        self.assertIn("interactive", test.report["phases"])

    @patch.object(mission.time, "sleep")
    def test_interactive_disarm_aloft_fails_the_session(self, _sleep):
        test = self.make_interactive(
            samples=[{"pos": (0, 0, -10), "rpy": (0, 0, 0), "modes": [0]},
                     {"pos": (0, 0, -10), "rpy": (0, 0, 0), "modes": []}],
            dials=[False, False])
        test.interactive_armed = Mock()
        with patch.object(mission.time, "monotonic", side_effect=itertools.count(1)):
            with self.assertRaisesRegex(RuntimeError, "disarmed in flight at 10"):
                test.interactive_mission()

    @patch.object(mission.time, "sleep")
    def test_interactive_pre_session_arming_requires_a_rearm_cycle(self, _sleep):
        # Armed during setup (e.g. while the balloon flies out): the arm-edge
        # ON predates the loop and cannot be verified - only a disarm->arm
        # cycle inside the session runs the verification.
        test = self.make_interactive(
            samples=[{"pos": (0, 0, 0), "rpy": (0, 0, 0), "modes": [0]},
                     {"pos": (0, 0, 0), "rpy": (0, 0, 0), "modes": []},
                     {"pos": (0, 0, 0), "rpy": (0, 0, 0), "modes": [0]},
                     {"pos": (0, 0, 0), "rpy": (0, 0, 0), "modes": []}],
            dials=[False, False, False, False])
        test.interactive_armed = Mock()
        with patch.object(mission.time, "monotonic", side_effect=itertools.count(1)):
            test.interactive_mission()
        test.interactive_armed.assert_called_once()  # the fresh edge only

    @patch.object(mission.time, "sleep")
    def test_interactive_session_times_out(self, _sleep):
        test = self.make_interactive(samples=[], dials=[], timeout=5)
        with patch.object(mission.time, "monotonic", side_effect=[10, 10, 20, 30, 40]):
            with self.assertRaisesRegex(TimeoutError, "timed out"):
                test.interactive_mission()

    @patch.object(mission.time, "sleep")
    def test_interactive_session_ctrl_c_ends_cleanly(self, _sleep):
        test = self.make_interactive(samples=None, dials=[])
        test.sample = Mock(side_effect=KeyboardInterrupt)
        with patch.object(mission.time, "monotonic", side_effect=itertools.count(1)):
            test.interactive_mission()  # must not raise

    @patch.object(mission.time, "sleep")
    def test_interactive_unexpected_off_does_not_inject_host_or_rc_commands(self, _sleep):
        off_time = time.monotonic()
        test = self.make_interactive(
            samples=[{"pos": (0, 0, -5), "rpy": (0, 0, 0), "modes": []},
                     {"pos": (0, 0, -5), "rpy": (0, 0, 0), "modes": [0]},
                     {"pos": (0, 0, -5), "rpy": (0, 0, 0), "modes": [0]},
                     {"pos": (0, 0, -5), "rpy": (0, 0, 0), "modes": [0]},
                     {"pos": (0, 0, 0), "rpy": (0, 0, 0), "modes": []}],
            dials=[False, False, False, False, False], triggers=[(off_time, "OFF")])
        test.interactive_armed = Mock()
        with patch.object(mission.time, "monotonic", side_effect=itertools.count(1)):
            test.interactive_mission()
        self.assertIsNone(test.rc)
        test.ros_iface.publish_trigger.assert_not_called()

    def test_interactive_armed_requires_bridge_auto_on(self):
        test = self.make_mission()
        test.origin = (0, 0, 0)
        test.launcher = None
        test.wait_for_trigger = Mock(return_value=False)
        with patch.object(mission.time, "sleep"):
            with self.assertRaisesRegex(RuntimeError, "auto-publish /fpv/tracker_trigger ON"):
                test.interactive_armed({"pos": (0, 0, 0), "modes": [0]})
        test.wait_for_trigger = Mock(return_value=True)
        with patch.object(mission.time, "sleep"):
            test.interactive_armed({"pos": (0, 0, 0), "modes": [0]})
        self.assertTrue(test.armed_once)

    def test_interactive_armed_anchors_wait_before_the_detection_sample(self):
        # The bridge publishes ON at the physical arm edge, which can precede
        # this loop's slower detection; the anchor must be the last DISarmed
        # sample time, not the detection time.
        test = self.make_mission()
        test.origin = (0, 0, 0)
        test.launcher = None
        test.wait_for_trigger = Mock(return_value=True)
        with patch.object(mission.time, "sleep"):
            test.interactive_armed({"pos": (0, 0, 0), "modes": [0]}, since=123.0)
        test.wait_for_trigger.assert_called_once_with("ON", 123.0, 60.0)
        self.assertTrue(test.armed_once)

    @patch.object(mission.time, "sleep")
    def test_interactive_supervise_warns_on_ground_launch_and_releases(self, _sleep):
        test = self.make_interactive(samples=[{"pos": (0, 0, 0), "rpy": (0, 0, 0)}],
                                     dials=[False])
        test.run_intercept = Mock(return_value={"outcome": "hit", "closest_distance_m": .9})
        test.supervise_interactive_mission()
        test.run_intercept.assert_called_once_with(
            trigger_mission=False, abort=test.rth_dial_active)
        test.ros_iface.publish_trigger.assert_not_called()
        test.ros_iface.publish_offboard.assert_not_called()
        self.assertEqual(test.report["phases"]["interactive_missions"],
                         [{"outcome": "hit", "closest_distance_m": .9}])

    @patch.object(mission.time, "sleep")
    def test_interactive_supervise_user_rth_defers_release_to_return_home(self, _sleep):
        test = self.make_interactive(samples=[{"pos": (0, 0, -5), "rpy": (0, 0, 0)}],
                                     dials=[False])
        test.run_intercept = Mock(return_value={"outcome": "user_rth",
                                                "closest_distance_m": 5})
        test.supervise_interactive_mission()
        test.run_intercept.assert_called_once()
        test.ros_iface.publish_offboard.assert_not_called()

    @patch.object(mission.time, "sleep")
    def test_run_intercept_returns_user_rth_when_pilot_dials_home(self, _sleep):
        test = self.prepare_intercept([{"vel": (0, 0, 0), "distance": 10}])
        result = test.run_intercept(abort=Mock(return_value=True))
        self.assertEqual(result["outcome"], "user_rth")
        self.assertEqual(result["closest_distance_m"], 10)

    @patch.object(mission.time, "sleep")
    def test_run_intercept_suppresses_mission_publish_for_native_trigger(self, _sleep):
        test = self.prepare_intercept([{"vel": (0, 0, 0), "distance": .75}])
        result = test.run_intercept(trigger_mission=False)
        self.assertEqual(result["outcome"], "hit")
        test.pulse_rc_trigger.assert_not_called()
        test.ros_iface.publish_trigger.assert_not_called()

    def test_run_intercept_dismiss_pulse_is_not_scored_as_a_miss(self):
        test = self.prepare_intercept([{"vel": (0, 0, 0), "distance": 10}],
                                      mission_active=False)
        test.ros_iface.trigger_seen = Mock(side_effect=lambda f, since: f == "DISMISS")
        result = test.run_intercept()
        self.assertEqual(result["outcome"], "dismissed")
        self.assertTrue(result["terminated_by_node"])

    @patch.object(mission.time, "sleep")
    def test_return_home_with_pilot_dial_leaves_rc_stream_alone(self, _sleep):
        test = self.prepare_return(
            {"pos": (100.1, -30.1, -3), "vel": (0, 0, 0), "modes": []}, 200)
        test.return_home(dial_engaged=True)
        test.rc.set.assert_not_called()
        test.rc.set_mode.assert_not_called()
        self.assertEqual(test.report["phases"]["rth"]["outcome"], "returned")
        test.ros_iface.publish_trigger.assert_not_called()
        test.ros_iface.publish_offboard.assert_not_called()

    def test_non_target_collision_emergency_works_without_script_rc(self):
        test = self.prepare_intercept([{"vel": (0, 0, 0), "distance": 10}])
        test.rc = None
        test.client.simGetCollisionInfo.return_value = SimpleNamespace(
            has_collided=True, time_stamp=2, object_name="Landscape_1")
        with self.assertRaisesRegex(RuntimeError, "non-target collision"):
            test.run_intercept(trigger_mission=False)
        test.ros_iface.publish_offboard.assert_not_called()

    def test_interactive_return_home_skips_unreleased_launcher(self):
        test = self.make_mission()
        test.launcher = SimpleNamespace(released=False, pivot=(0, 0, 0))
        test.return_home = Mock()
        test.interactive_return_home()
        test.return_home.assert_not_called()
        self.assertEqual(test.report["phases"]["rth"]["outcome"], "not-launched-home")

    @patch.object(mission, "ManagedProcess")
    def test_interactive_launches_joystick_bridge_with_passthrough_args(self, process_class):
        test = self.make_mission()
        test.args = SimpleNamespace(
            joystick_device="/dev/input/js1", joystick_args="--invert pitch --rate 100")
        test.workdir = Path("/tmp/not-created-by-unit-test")
        test.external_rc = False
        test.start_joystick_bridge()
        argv = process_class.call_args.args[1]
        self.assertEqual(argv[argv.index("--device") + 1], "/dev/input/js1")
        self.assertEqual(argv[0], sys.executable)
        self.assertIn("--invert", argv)  # shlex-split user passthrough args
        self.assertNotIn("--arm-mode", argv)  # latch is a user choice, not forced
        process_class.return_value.wait_for_log.assert_called_once_with("streaming", 10)

    def test_interactive_adopts_an_already_streaming_rc_sender(self):
        test = self.make_mission()
        test.args = SimpleNamespace(joystick_device="/dev/input/js0", joystick_args="")
        test.external_rc = True
        test.start_joystick_bridge()  # early return: no workdir/process needed

    def prepare_intercept(self, samples, mission_active=True):
        test = self.make_mission()
        test.origin = (0, 0, 0)
        event_time = time.monotonic()
        test.ros_iface = Mock(tracker_state=2, mission_state=mission_active, control_sequence=0,
                              mission_event=(event_time, 0), mission_active_since=event_time)
        test.ros_iface.trigger_seen.return_value = False
        test.rc = Mock()
        def pulse(expected, on_poll):
            now = time.monotonic()
            test.ros_iface.mission_event = (now, 0)
            test.ros_iface.mission_active_since = now
            on_poll()

        test.pulse_rc_trigger = Mock(side_effect=pulse)
        test.rth_dial_active = Mock(return_value=False)
        test.client = Mock()
        test.client.getMultirotorState.return_value = SimpleNamespace(timestamp=1)
        test.client.simGetCollisionInfo.return_value = SimpleNamespace(has_collided=False)
        samples = iter(samples)

        def sample():
            state = {"pos": (0, 0, -3), "rpy": (0, 0, 0), "modes": [0], **next(samples)}
            test.last_sample = state
            test.min_distance = min(test.min_distance or math.inf, state["distance"])
            return state

        test.sample = sample
        return test

    @patch.object(mission.time, "sleep")
    def test_intercept_report_separates_measured_speed_and_climb(self, _sleep):
        test = self.prepare_intercept([
            {"vel": (12, 5, -20), "distance": 10},
            {"vel": (3, 4, 7), "distance": .75}])
        result = test.run_intercept()
        self.assertEqual(result["outcome"], "hit")
        self.assertEqual(result["closest_distance_m"], .75)
        self.assertAlmostEqual(result["peak_speed_m_s"], math.sqrt(569))
        self.assertEqual(result["peak_horizontal_speed_m_s"], 13)
        self.assertEqual(result["peak_climb_speed_m_s"], 20)

    @patch.object(mission.time, "sleep")
    def test_intercept_report_measures_target_motion_independently(self, _sleep):
        test = self.prepare_intercept([
            {"vel": (0, 0, 0), "distance": 10,
             "target_pos": (70, 0, -45), "target_vel": (0, 1.5, 0)},
            {"vel": (0, 0, 0), "distance": .75,
             "target_pos": (70, 2, -45), "target_vel": (0, 1.2, 0)}])
        result = test.run_intercept()
        self.assertEqual(result["target_peak_speed_m_s"], 1.5)
        self.assertEqual(result["target_path_length_m"], 2)
        self.assertEqual(result["target_displacement_m"], 2)

    @patch.object(mission.time, "sleep")
    def test_launcher_stows_only_after_five_meter_separation(self, _sleep):
        test = self.prepare_intercept([
            {"pos": (1, 0, -2), "vel": (0, 0, 0), "distance": 10},
            {"pos": (4, 0, -4), "vel": (0, 0, 0), "distance": .75}])

        def stow():
            self.assertGreater(math.dist(test.last_sample["pos"], test.origin), 5)
            test.launcher.stowed = True

        test.launcher = SimpleNamespace(released=True, stowed=False, stow=Mock(side_effect=stow))
        test.run_intercept()
        test.launcher.stow.assert_called_once()

    def test_close_miss_is_not_rounded_to_a_hit(self):
        test = self.prepare_intercept(
            [{"vel": (0, 0, 0), "distance": 1.04}], mission_active=False)
        result = test.run_intercept()
        self.assertEqual(result["outcome"], "lost")
        self.assertEqual(result["closest_distance_m"], 1.04)

    def test_non_target_collision_emergency_is_preserved(self):
        test = self.prepare_intercept([{"vel": (0, 0, 0), "distance": 10}])
        test.client.simGetCollisionInfo.return_value = SimpleNamespace(
            has_collided=True, time_stamp=2, object_name="Landscape_1")
        with self.assertRaisesRegex(RuntimeError, "non-target collision"):
            test.run_intercept()
        self.assertTrue(test.hard_collision)
        test.ros_iface.publish_offboard.assert_not_called()

    def test_target_contact_alone_does_not_override_distance_threshold(self):
        test = self.prepare_intercept(
            [{"vel": (0, 0, 0), "distance": 2}], mission_active=False)
        test.client.simGetCollisionInfo.return_value = SimpleNamespace(
            has_collided=True, time_stamp=2, object_name=mission.TARGET)
        self.assertEqual(test.run_intercept()["outcome"], "lost")
        self.assertFalse(test.hard_collision)

    def prepare_pass(self, offset_x, ys, contact=False):
        """A supervised pass along y at a fixed x offset from a target at the origin: one scripted
        sample per y, 60 ms apart (the real loop's period), each also entered in the ground-truth
        history the interpolated closest approach is fitted to (interp_cpa)."""
        test = self.prepare_intercept([])
        test.client.simGetCollisionInfo.return_value = SimpleNamespace(
            has_collided=contact, time_stamp=2, object_name=mission.TARGET)
        # 10 m up: the loop counts a pass only once the craft has taken off (height over 2 m)
        samples = [{"pos": (offset_x, y, -10), "vel": (0, 25, 0), "distance": math.hypot(offset_x, y),
                    "target_pos": (0, 0, -10)} for y in ys]
        test.gt_hist = []

        def sample():
            # the hit path keeps sampling for 0.35 s past the verdict (time.sleep is patched):
            # beyond the script the craft flies on, away from the target
            k = min(len(test.gt_hist), len(samples) - 1)
            y = ys[k] + 1.5 * max(0, len(test.gt_hist) - len(samples) + 1)
            state = {"pos": (offset_x, y, -10), "rpy": (0, 0, 0), "modes": [0],
                     "vel": (0, 25, 0), "target_pos": (0, 0, -10),
                     "distance": math.hypot(offset_x, y)}
            test.gt_hist.append([0.06 * len(test.gt_hist), state["pos"], state["target_pos"]])
            test.last_sample = state
            test.min_distance = min(test.min_distance or math.inf, state["distance"])
            return state

        test.sample = sample
        return test

    @patch.object(mission.time, "sleep")
    def test_a_strike_the_samples_straddle_is_judged_by_the_interpolated_closest_approach(self, _sleep):
        """2026-12-25: at 25 m/s the 15 Hz loop read 1.02 m either side of a pass that came within
        0.26 m and burst the balloon, and printed "missed pass". The interpolated closest approach
        (interp_cpa) is fitted to the same samples and is under the hit distance: a hit, with that
        distance reported, the first loop tick that has the six samples the fit needs."""
        # x offset 0.9 m: the samples nearest the closest approach read 1.62 m either side of it
        test = self.prepare_pass(0.9, (-9.0, -6.0, -3.0, -1.35, 1.35, 3.0, 12.6), contact=True)
        buffer = io.StringIO()
        with contextlib.redirect_stdout(buffer):
            result = test.run_intercept()
        self.assertEqual((result["outcome"], result["hit_source"]), ("hit", "interpolated"))
        self.assertAlmostEqual(result["closest_distance_m"], 0.9, delta=0.05)
        # the verdict came on the reopen sample (the hit path then samples on for a third of a second)
        self.assertEqual(tuple(test.gt_hist[0][1]), (0.9, -9.0, -10))
        self.assertLessEqual(7, len(test.gt_hist))
        self.assertRegex(buffer.getvalue(), r"INTERCEPT: closest approach 0\.\d\d m \(interpolated: sampled 1\.62 m,")

    @patch.object(mission.time, "sleep")
    def test_a_near_miss_stays_a_miss_whatever_the_samples_or_the_contact_record_say(self, _sleep):
        # 1.1 m wide of the target: the samples read 1.74 m, the fit 1.10 m - both over the distance
        test = self.prepare_pass(1.1, (-9.0, -6.0, -3.0, -1.35, 1.35, 3.0, 12.6), contact=True)
        result = test.run_intercept()
        self.assertEqual(result["outcome"], "opening_range")
        self.assertAlmostEqual(result["closest_distance_interp_m"], 1.1, delta=0.05)
        self.assertEqual((result["closest_distance_m"], result.get("hit_source")),
                         (math.hypot(1.1, 1.35), None))
        # 0.5 m wide with a sample at the closest point: the samples themselves decide
        # (six samples of history are what the fit needs; here the sampled minimum is already in)
        test = self.prepare_pass(0.5, (-9.0, -6.0, -3.0, -1.35, 0.0, 1.35, 3.0, 12.6))
        result = test.run_intercept()
        self.assertEqual((result["outcome"], result["closest_distance_m"], result["hit_source"]),
                         ("hit", 0.5, "sampled"))

    @patch.object(mission.time, "sleep")
    def test_range_reopening_ends_failed_pass_before_blind_turn(self, _sleep):
        test = self.prepare_intercept([
            {"vel": (0, 0, 0), "distance": 3},
            {"vel": (0, 0, 0), "distance": 12}])
        result = test.run_intercept()
        self.assertEqual(result["outcome"], "opening_range")
        self.assertEqual(result["closest_distance_m"], 3)
        self.assertFalse(test.hard_collision)

    def prepare_return(self, state, contact_time):
        test = self.make_mission()
        test.origin = (100, -30, -3)
        test.airborne_timestamp = 100
        test.ros_iface = Mock()
        test.rc = Mock()
        test.client = Mock()
        test.client.simGetCollisionInfo.return_value = SimpleNamespace(
            has_collided=True, time_stamp=contact_time, normal=SimpleNamespace(z_val=-1),
            position=airsim.Vector3r(100, -30, -3), object_name="Landscape_1")
        test.wait = Mock(return_value={"modes": [0, 3, 11, 56]})
        state.setdefault("rpy", (0, 0, 0))
        test.sample = Mock(return_value=state)
        return test

    @patch.object(mission.time, "sleep")
    def test_return_rejects_disarm_aloft_even_at_home(self, _sleep):
        test = self.prepare_return(
            {"pos": (100, -30, -43), "vel": (0, 0, 0), "modes": []}, 200)
        with self.assertRaisesRegex(RuntimeError, "disarmed before home landing"):
            test.return_home()

    @patch.object(mission.time, "sleep")
    def test_return_does_not_need_a_collision_event_when_the_craft_settles(self, _sleep):
        # 2026-12-07: a hover flight settled on its home pad and the simulator never set
        # has_collided (a gentle touchdown). At rest within 2 m of home is what counts.
        test = self.prepare_return(
            {"pos": (100, -30, -3), "vel": (0, 0, 0), "modes": []}, 99)   # stale contact only
        test.return_home()
        rth = test.report["phases"]["rth"]
        self.assertEqual((rth["outcome"], rth["ground_contact"], rth["landing_radius_m"]),
                         ("returned", False, 2.0))

    @patch.object(mission.time, "sleep")
    def test_return_accepts_settled_ground_landing(self, _sleep):
        test = self.prepare_return(
            {"pos": (100.1, -30.1, -3), "vel": (0, 0, 0), "modes": []}, 200)
        test.return_home()
        self.assertEqual(test.report["phases"]["rth"]["outcome"], "returned")
        self.assertTrue(test.report["phases"]["rth"]["ground_contact"])
        self.assertTrue(test.report["phases"]["rth"]["disarm_trigger_off"])
        test.ros_iface.publish_offboard.assert_not_called()
        test.rc.set.assert_called_once_with(
            roll=1500, pitch=1500, yaw=1500, trigger=1000, mode6=2000)
        rescue_ready = test.wait.call_args.args[1]
        self.assertTrue(rescue_ready({"modes": [0, 3, 11, 56]}))
        self.assertFalse(rescue_ready({"modes": [0, 3, 11, 56, 58]}))

    @patch.object(mission.time, "sleep")
    def test_return_accepts_ground_landing_beside_the_launcher(self, _sleep):
        # The rescue often sets down on the ground next to the launcher, about 2 m below the
        # mounted home altitude (2026-12-07: home 0.3-1.1 m, height -2.0..-2.2 m, four flights
        # judged failures). Landing within 2 m of home is a return.
        test = self.prepare_return(
            {"pos": (101.3, -29.2, -1.0), "vel": (0, 0, 0), "modes": []}, 200)
        test.client.simGetCollisionInfo.return_value.position = airsim.Vector3r(101.3, -29.2, -1.0)
        test.client.simGetCollisionInfo.return_value.object_name = "Landscape_1"
        test.return_home()
        rth = test.report["phases"]["rth"]
        self.assertEqual(rth["outcome"], "returned")
        self.assertAlmostEqual(rth["home_distance_m"], math.hypot(1.3, 0.8))
        self.assertAlmostEqual(rth["height_m"], -2.0)                  # 2 m below the mounted home
        self.assertTrue(rth["ground_contact"])
        self.assertEqual(rth["ground_contact_info"]["position_ned_m"], (101.3, -29.2, -1.0))

    @patch.object(mission.time, "sleep")
    def test_return_ends_at_once_when_the_simulator_has_diverged(self, _sleep):
        # 2026-12-07: a tumbling craft hit the ground at 27 m/s; the collision response gave it
        # 367 m/s and then 1e8 m/s, and the return was "supervised" for four minutes
        test = self.prepare_return(
            {"pos": (213.0, -30.0, -15.0), "vel": (3.0e7, -2.0e7, 1.0e7), "modes": [0, 1, 3, 11, 56]}, 200)
        with self.assertRaisesRegex(RuntimeError, "simulator physics diverged \\(|v| 3.74e\\+07 m/s, 113 m from home"):
            test.return_home()
        self.assertEqual(test.sample.call_count, 2)             # the mission-stop look, then the first look of the return
        # a speed a craft can have is supervised on, right to its landing
        fast = {"pos": (113.0, -30.0, -15.0), "vel": (24.9, 0, 0), "modes": [0, 1, 3, 11, 56], "rpy": (0, 0, 0)}
        landed = {"pos": (100.0, -30.0, -3.0), "vel": (0, 0, 0), "modes": [], "rpy": (0, 0, 0)}
        test = self.prepare_return(fast, 200)
        # the mission-stop look, then the return's first look (24.9 m/s, rescue engaged), the
        # landing look and the six settle polls
        test.sample = Mock(side_effect=[landed, fast, landed] + [landed] * mission.RTH_SETTLE_SAMPLES)
        test.return_home()
        self.assertEqual(test.report["phases"]["rth"]["outcome"], "returned")
        self.assertEqual(test.sample.call_count, 3 + mission.RTH_SETTLE_SAMPLES)
        self.assertAlmostEqual(test.report["phases"]["rth"]["quality"]["peak_horizontal_speed_m_s"], 24.9)

    @patch.object(mission.time, "sleep")
    def test_degraded_return_ends_at_once_when_the_simulator_has_diverged(self, _sleep):
        # the no-GPS-fix descent is supervised by its own loop: same rule there. (2026-12-07:
        # flight user_r3 spent 73 s in the homing loop and then 170 s in this one.)
        test = self.prepare_return(
            {"pos": (213.0, -30.0, -15.0), "vel": (3.0e7, -2.0e7, 1.0e7), "modes": [0, 1, 3]}, 200)
        with self.assertRaisesRegex(RuntimeError, "simulator physics diverged"):
            test.supervise_degraded_rth(time.monotonic())
        self.assertEqual(test.sample.call_count, 1)             # the first look was enough
        self.assertEqual(test.report["phases"]["rth"]["outcome"], "degraded")

    @patch.object(mission.time, "sleep")
    def test_return_rejects_landing_farther_than_two_metres_from_home(self, _sleep):
        test = self.prepare_return(
            {"pos": (101.9, -30, -3), "vel": (0, 0, 0), "modes": []}, 200)
        test.client.simGetCollisionInfo.return_value.position = airsim.Vector3r(101.9, -30, -3)
        test.return_home()                                                 # 1.9 m: inside
        self.assertEqual(test.report["phases"]["rth"]["outcome"], "returned")
        self.assertTrue(test.report["phases"]["rth"]["ground_contact"])
        test = self.prepare_return(
            {"pos": (102.6, -30, -3), "vel": (0, 0, 0), "modes": []}, 200)
        with self.assertRaisesRegex(RuntimeError, "disarmed before home landing"):
            test.return_home()

    @patch.object(mission.time, "sleep")
    def test_return_rejects_a_disarm_in_the_air_above_home(self, _sleep):
        # at rest, 1 m above the home altitude (the window's upper edge) and within 2 m when
        # the motors stop, but not on a surface: it falls
        landed = {"pos": (100, -30, -2.0), "vel": (0, 0, 0), "modes": [], "rpy": (0, 0, 0)}
        falling = {"pos": (100, -30, -3.4), "vel": (0, 0, 6), "modes": [], "rpy": (0, 0, 0)}
        test = self.prepare_return(landed, 200)
        test.sample = Mock(side_effect=[landed, landed, falling, falling])
        with self.assertRaisesRegex(RuntimeError, "disarmed in the air .* and fell 1.4 m"):
            test.return_home()
        # ... while the same state that stays put is a landing
        test = self.prepare_return(landed, 200)
        test.sample = Mock(return_value=landed)
        test.return_home()
        self.assertEqual(test.report["phases"]["rth"]["outcome"], "returned")

    def test_landed_at_home_window(self):
        ok = mission.landed_at_home
        inside = ((0.0, 0.0, 0.0), (2.0, 0.0, 0.29), (1.9, -2.0, 0.1), (1.9, -3.5, 0.0), (1.0, 1.0, 0.0))
        for distance, height, speed in inside:                     # height < 0: below the home altitude
            self.assertTrue(ok(distance, height, speed), (distance, height, speed))
        outside = ((2.01, 0.0, 0.0), (1.0, 0.3, 0.3), (1.0, -3.51, 0.0), (1.0, 1.01, 0.0))
        for distance, height, speed in outside:
            self.assertFalse(ok(distance, height, speed), (distance, height, speed))

    @patch.object(mission.time, "sleep")
    def test_return_fails_without_disarm_edge_off_trigger(self, _sleep):
        test = self.prepare_return(
            {"pos": (100.1, -30.1, -3), "vel": (0, 0, 0), "modes": []}, 200)
        test.wait_for_trigger = Mock(return_value=False)
        with self.assertRaisesRegex(RuntimeError, "auto-publish /fpv/tracker_trigger OFF"):
            test.return_home()

    @patch.object(mission.time, "sleep")
    def test_target_contact_aloft_is_not_recorded_as_the_home_ground_contact(self, _sleep):
        # the craft itself rests at home: a return; the aloft target contact is not what it
        # landed on, so the report says so
        test = self.prepare_return(
            {"pos": (100, -30, -3), "vel": (0, 0, 0), "modes": []}, 200)
        test.client.simGetCollisionInfo.return_value.position = airsim.Vector3r(170, -30, -43)
        test.return_home()
        rth = test.report["phases"]["rth"]
        self.assertEqual((rth["outcome"], rth["ground_contact"], rth["ground_contact_info"]),
                         ("returned", False, None))

    def landed_home(self, contact_time=200):
        """prepare_return() with the REAL sample(): a craft standing on its home pad."""
        test = self.prepare_return({"pos": (100.1, -30.1, -3), "vel": (0, 0, 0), "modes": []},
                                   contact_time)
        test.ros_iface = SimpleNamespace(mission_state=False, target_los=None, target_bbox=None,
                                         tracker_state=-1, imu_quat=None, publish_offboard=Mock(),
                                         trigger_seen=Mock(return_value=True))
        test.rc.error = None
        test.gt = Mock(return_value={"pos": (100.1, -30.1, -3), "vel": (0, 0, 0), "rpy": (0, 0, 0)})
        test.modes = Mock(return_value=([], 0))
        test.t0 = 0
        test.sample = mission.InterceptMission.sample.__get__(test)
        return test

    @patch.object(mission.time, "sleep")
    def test_return_home_proceeds_when_the_balloon_script_has_exited(self, _sleep):
        # The balloon script is allowed to die mid-flight (its own error stays the run's
        # error); the craft still flies home instead of the return failing on sample().
        test = self.landed_home()
        test.balloon = FakeBalloon(exit_after=0)          # already dead
        test.return_home()
        self.assertEqual(test.report["phases"]["rth"]["outcome"], "returned")
        self.assertFalse(test.balloon_required)
        test.rc.set.assert_called_once_with(
            roll=1500, pitch=1500, yaw=1500, trigger=1000, mode6=2000)

    @patch.object(mission.time, "sleep")
    def test_return_home_keeps_supervising_a_balloon_script_that_is_alive(self, _sleep):
        test = self.landed_home()
        test.balloon = FakeBalloon()                      # never exits
        test.return_home()
        self.assertTrue(test.balloon_required)
        self.assertGreater(test.balloon.queries, 3)       # asked on every sample

    @patch.object(mission.time, "sleep")
    def test_balloon_dying_during_the_return_does_not_abort_it(self, _sleep):
        test = self.landed_home()
        test.balloon = FakeBalloon(exit_after=2)          # dies after the return was dialled
        test.return_home()
        self.assertEqual(test.report["phases"]["rth"]["outcome"], "returned")
        self.assertFalse(test.balloon_required)

    def test_balloon_death_before_the_engagement_ends_still_fails_fast(self):
        test = self.make_mission()
        test.stage = "mission"
        test.balloon = FakeBalloon(exit_after=0)
        with self.assertRaisesRegex(RuntimeError, "balloon exited early"):
            mission.InterceptMission.sample.__get__(test)()
        self.assertTrue(test.balloon_required)

    @patch.object(mission.rclpy, "shutdown")
    def test_run_reports_a_balloon_exit_that_no_sample_saw_after_a_flown_return(self, _shutdown):
        test = self.make_mission()
        test.args = SimpleNamespace(balloon_script=None, interactive=False, aim_only=False)
        test.armed_once = True
        for name in ("preflight", "start_sitl", "start_ros", "wait_balloon", "align_ground_yaw",
                     "calibrate_gimbal_aim", "arm_fc", "post_arm_yaw_check", "start_tracking",
                     "hover_handover", "return_home", "teardown"):
            setattr(test, name, Mock())
        test.run_intercept = Mock(return_value={"outcome": "hit"})
        # Alive through the run's own liveness query (the first), dead by the check after the
        # return: an exit no sample() raised on.
        test.balloon = FakeBalloon(exit_after=1)
        test.balloon.log_path = Path("/tmp/not-created-by-unit-test/balloon.log")
        test.run()
        error = test.teardown.call_args.args[0]
        self.assertIsInstance(error, RuntimeError)
        self.assertIn("balloon exited early (code 1)", str(error))
        # ... and a balloon that is still alive leaves the run without that error
        test.balloon = FakeBalloon()
        test.run()
        self.assertIsNone(test.teardown.call_args.args[0])

    @patch.object(balloon.airsim, "MultirotorClient")
    def test_balloon_world_standoff_is_converted_to_vehicle_local_coordinates(self, client_class):
        client = client_class.return_value
        client.simGetVehiclePose.return_value = airsim.Pose(airsim.Vector3r())
        client.simGetObjectPose.return_value = airsim.Pose(airsim.Vector3r(8, 0, -1.5))
        client.getSettingsString.return_value = "{}"
        client.isApiControlEnabled.side_effect = [True, False]
        client.simGetGroundTruthKinematics.return_value = airsim.KinematicsState()
        target = balloon.BalloonTarget(SimpleNamespace(
            host="127.0.0.1", rpc_port=41451, x=60, y=36, z=-45))
        self.assertEqual(target.local_standoff, (52, 36, -43.5))

    def make_balloon(self):
        target = balloon.BalloonTarget.__new__(balloon.BalloonTarget)
        target.args = SimpleNamespace(scale=1, cruise=8, reset=True, motion="hover",
                                      orbit_radius=5, orbit_speed=1.5, duration=0)
        target.client = Mock()
        target.stop = Mock()
        target.stop.is_set.return_value = False
        target.standoff = (60, 36, -45)
        target.local_standoff = (52, 36, -43.5)
        target.spawn_offset = (8, 0, -1.5)
        target.flight_timestamp = 100
        target.geo_origin = SimpleNamespace(latitude=47.641468, longitude=-122.140165, altitude=122)
        target.client.simGetCollisionInfo.return_value = SimpleNamespace(
            has_collided=False, time_stamp=0)
        target.client.isApiControlEnabled.side_effect = [True, False]
        target.client.simGetGroundTruthKinematics.return_value = airsim.KinematicsState()
        # The constructor reads the simulator's contact mode (Burst changes what a strike does; the
        # burst handling itself is airsim_balloon_target_unittest): these flights are the other modes.
        target.burst_mode = False
        return target

    def test_balloon_rpc_task_errors_are_not_discarded_by_join(self):
        target = self.make_balloon()
        target.client.moveByVelocityAsync.return_value.get.side_effect = mission.RpcTimeoutError("timeout")
        with self.assertRaises(mission.RpcTimeoutError):
            target.command_velocity((0, 0, -1))
        target.client.moveByVelocityAsync.return_value.join.assert_not_called()

    def test_balloon_false_task_result_is_not_success(self):
        target = self.make_balloon()
        target.client.moveByVelocityAsync.return_value.get.return_value = False
        with self.assertRaisesRegex(RuntimeError, "failed/cancelled"):
            target.command_velocity((0, 0, -1))

    @patch.object(balloon.time, "monotonic", side_effect=[0, 0, 0, 10])
    def test_balloon_stall_ends_without_repeated_blind_moves(self, _clock):
        target = self.make_balloon()
        target.vehicle_position = Mock(return_value=(8, 0, -1.5))
        target.client.simGetGroundTruthKinematics.return_value = airsim.KinematicsState()
        with self.assertRaisesRegex(RuntimeError, "stalled en route"):
            target.fly_leg(target.standoff)
        target.client.moveByVelocityAsync.assert_not_called()

    @patch.object(balloon.time, "monotonic", side_effect=range(0, 100))
    def test_balloon_near_goal_must_be_stationary_before_ready(self, _clock):
        target = self.make_balloon()
        target.client.simGetGroundTruthKinematics.return_value = SimpleNamespace(
            linear_velocity=airsim.Vector3r(3, 0, 0))
        target.vehicle_position = Mock(return_value=target.standoff)
        with self.assertRaisesRegex(RuntimeError, "did not settle at waypoint"):
            target.fly_leg(target.standoff)

    def test_balloon_collision_reports_actor_and_stops_commands(self):
        target = self.make_balloon()
        target.vehicle_position = Mock(return_value=(8, 0, -1.5))
        target.client.simGetGroundTruthKinematics.return_value = airsim.KinematicsState()
        target.client.simGetCollisionInfo.return_value = SimpleNamespace(
            has_collided=True, time_stamp=101, object_name="Tree")
        with self.assertRaisesRegex(RuntimeError, "collision with Tree"):
            target.fly_leg(target.standoff)
        target.client.moveByVelocityAsync.assert_not_called()

    def test_obstructed_balloon_staging_chooses_checked_alternative(self):
        target = self.make_balloon()
        target.corridor_clear = Mock(side_effect=[False, True])
        route = target.plan_route((0, 5, -5))
        self.assertEqual(route[0], (0, -3, -5))
        self.assertEqual(route[1], (0, -3, -45))
        self.assertEqual(route[-1], target.standoff)

    def test_fully_obstructed_scene_does_not_arm_balloon(self):
        target = self.make_balloon()
        target.corridor_clear = Mock(return_value=False)
        with self.assertRaisesRegex(RuntimeError, "no obstacle-clear"):
            target.plan_route((0, 5, -5))
        target.client.armDisarm.assert_not_called()

    def test_balloon_reset_zeros_kinematics_and_always_applies_scale(self):
        target = self.make_balloon()
        target.args.spawn_x, target.args.spawn_y, target.args.spawn_z = (20, 30, -5)
        target.route = [(20, 30, -5), (20, 30, -45), target.standoff]
        target.plan_route = Mock(return_value=target.route)
        target.vehicle_position = Mock(return_value=target.route[0])
        with patch.object(balloon, "park_target"), patch.object(balloon.time, "sleep"):
            target.reset_to_spawn()
        state = target.client.simSetKinematics.call_args.args[0]
        self.assertEqual((state.position.x_val, state.position.y_val, state.position.z_val),
                         (12, 30, -3.5))
        self.assertEqual(state.linear_velocity.get_length(), 0)
        target.client.simSetVehiclePose.assert_not_called()
        target.client.simSetObjectScale.assert_called_once()

    def test_balloon_deployment_failure_still_cancels_native_task(self):
        target = self.make_balloon()
        target.reset_to_spawn = Mock()
        target.fly_to_standoff = Mock(side_effect=RuntimeError("blocked"))
        with self.assertRaisesRegex(RuntimeError, "blocked"):
            target.run()
        target.client.cancelLastTask.assert_called_once_with(vehicle_name=balloon.TARGET_NAME)
        target.client.enableApiControl.assert_called_with(False, vehicle_name=balloon.TARGET_NAME)
        target.client.moveToPositionAsync.assert_not_called()
        target.client.client.close.assert_called_once()

    def test_orbit_reference_stays_centered_with_exact_tangential_speed(self):
        center = (-328, 2, -48)
        for radius, speed in ((2, .5), (5, 1.5), (10, 3)):
            period = 2 * math.pi * radius / speed
            for t in (0, .35, period / 4, period / 2, period, 10 * period):
                with self.subTest(radius=radius, speed=speed, t=t):
                    pos, vel = balloon.orbit_reference(center, radius, speed, t)
                    offset = tuple(p-c for p, c in zip(pos, center))
                    self.assertAlmostEqual(math.hypot(*offset), radius)
                    self.assertEqual(pos[2], center[2])
                    self.assertAlmostEqual(math.hypot(*vel), speed)
                    self.assertAlmostEqual(sum(p*v for p, v in zip(offset, vel)), 0)

    def test_orbit_start_ramps_speed_and_integrates_phase(self):
        center = (10, 20, -45)
        for radius, speed in ((5, 1.5), (10, 5)):
            with self.subTest(radius=radius, speed=speed):
                ramp_time = max(2.0, speed)
                position, velocity = balloon.orbit_start_reference(center, radius, speed, 0)
                self.assertEqual(position, (center[0] + radius, center[1], center[2]))
                self.assertEqual(velocity, (0, 0, 0))
                for t in (ramp_time / 2, ramp_time, ramp_time + 1, 100):
                    position, velocity = balloon.orbit_start_reference(center, radius, speed, t)
                    self.assertAlmostEqual(math.dist(position, center), radius)
                    self.assertAlmostEqual(math.hypot(*velocity), speed * min(t / ramp_time, 1))
                    phase_time = t * t / (2 * ramp_time) if t < ramp_time else t - ramp_time / 2
                    expected, _ = balloon.orbit_reference(center, radius, speed, phase_time)
                    self.assertLess(math.dist(position, expected), 1e-9)
                before = balloon.orbit_start_reference(center, radius, speed, ramp_time - 1e-6)
                after = balloon.orbit_start_reference(center, radius, speed, ramp_time + 1e-6)
                self.assertLess(math.dist(before[0], after[0]), 2.1e-6 * speed)
                self.assertLess(math.dist(before[1], after[1]), 1e-5)

    def test_orbit_velocity_and_acceleration_match_position_derivatives(self):
        for radius, speed in ((5, 1.5), (10, 5)):
            for t in (.1, 1, 1.9, 6, 12):
                with self.subTest(radius=radius, speed=speed, t=t):
                    dt = 1e-4
                    before = balloon.orbit_start_reference((0, 0, 0), radius, speed, t - dt)
                    after = balloon.orbit_start_reference((0, 0, 0), radius, speed, t + dt)
                    _, velocity = balloon.orbit_start_reference((0, 0, 0), radius, speed, t)
                    acceleration = balloon.orbit_start_acceleration(radius, speed, t)
                    for i in range(3):
                        self.assertAlmostEqual((after[0][i] - before[0][i]) / (2 * dt),
                                               velocity[i], places=6)
                        self.assertAlmostEqual((after[1][i] - before[1][i]) / (2 * dt),
                                               acceleration[i], places=6)

    def test_fast_orbit_acceleration_includes_centripetal_demand(self):
        position, velocity = balloon.orbit_start_reference((0, 0, 0), 10, 5, 8)
        acceleration = balloon.orbit_start_acceleration(10, 5, 8)
        self.assertAlmostEqual(math.hypot(*acceleration), 2.5)
        self.assertAlmostEqual(sum(a * v for a, v in zip(acceleration, velocity)), 0)
        self.assertLess(sum(a * p for a, p in zip(acceleration, position)), 0)

    def test_motion_parameters_reject_invalid_values_before_starting(self):
        # the bounds are 100 m and 50 m/s (commit 6c067f863): the user and hover scenarios orbit at
        # 20 m and 5 m/s, beyond the former 10 m / 5 m/s
        for radius, speed in ((0, 1), (-1, 1), (5, 0), (math.nan, 1), (5, math.inf),
                              (101, 1), (5, 51), (5, math.nan)):
            with self.subTest(radius=radius, speed=speed), self.assertRaises(ValueError):
                balloon.validate_motion("orbit", radius, speed)
        for radius, speed in ((10, 5), (20, 5), (100, 50)):
            with self.subTest(radius=radius, speed=speed):
                balloon.validate_motion("orbit", radius, speed)
        with self.assertRaises(ValueError):
            balloon.orbit_reference((0, 0, 0), 5, 1, -1)
        for elapsed in (-1, math.nan, math.inf):
            with self.subTest(elapsed=elapsed), self.assertRaises(ValueError):
                balloon.orbit_start_reference((0, 0, 0), 10, 5, elapsed)
            with self.subTest(elapsed=elapsed), self.assertRaises(ValueError):
                balloon.orbit_start_acceleration(10, 5, elapsed)
        with self.assertRaises(ValueError):
            balloon.validate_motion("invalid", 5, 1)

    def test_orbit_clearance_covers_entry_connector_and_entire_circle(self):
        target = self.make_balloon()
        target.args.motion = "orbit"
        target.corridor_clear = Mock(return_value=True)
        target.check_motion_clearance()
        points = target.corridor_clear.call_args.args[0]
        self.assertEqual(points[0], target.standoff)
        self.assertEqual(points[1], (65, 36, -45))
        self.assertGreaterEqual(len(points), 34)
        self.assertLess(math.dist(points[1], points[-1]), 1e-8)
        for pos in points[1:]:
            self.assertAlmostEqual(math.dist(pos, target.standoff), 5)
        target.corridor_clear.return_value = False
        with self.assertRaisesRegex(RuntimeError, "orbit corridor is obstructed"):
            target.check_motion_clearance()
        target.client.armDisarm.assert_not_called()

    @patch.object(balloon.time, "sleep")
    def test_dynamic_loop_uses_simulation_time_without_log_control_pauses(self, sleep):
        target = self.make_balloon()
        target.args.motion = "orbit"
        target.fly_leg = Mock()
        target.command_velocity = Mock()
        times = [0, .5, 1, 1.5, 2, 2.5, 3]
        samples = [balloon.orbit_start_reference(target.standoff, 5, 1.5, t) for t in times]
        states = [SimpleNamespace(
            timestamp=int((100+t) * 1e9),
            kinematics_estimated=SimpleNamespace(linear_velocity=airsim.Vector3r(*vel)))
            for t, (_, vel) in zip(times, samples)]
        target.client.getMultirotorState.side_effect = [states[0], *states]
        positions = iter([samples[0][0], *(p for p, _ in samples)])
        target.vehicle_position = lambda name: next(positions) if name == balloon.TARGET_NAME else (0, 0, 0)
        target.stop.is_set.side_effect = [False] * len(times) + [True]
        with patch("builtins.print") as output:
            target.hold_orbit()
        target.fly_leg.assert_called_once_with(samples[0][0])
        for t, call, (_, vel) in zip(times, target.command_velocity.call_args_list, samples):
            acceleration = balloon.orbit_start_acceleration(5, 1.5, t)
            expected = tuple(v + balloon.ORBIT_VELOCITY_LEAD_S * a
                             for v, a in zip(vel, acceleration))
            for actual, value in zip(call.args[0], expected):
                self.assertAlmostEqual(actual, value)
            self.assertEqual(call.kwargs["duration"], .1)
        self.assertTrue(any("target ready: motion=orbit" in c.args[0] for c in output.call_args_list))
        sleep.assert_not_called()

    def hold_ticks(self, target, positions, collisions, interceptor=(0, 0, 0),
                   interceptor_record=None):
        """Drive hold_orbit() for one tick per balloon position (hover motion, clock at 10 Hz).
        `collisions`: the balloon's own collision record, one per tick; `interceptor_record`:
        what the interceptor's record says on every tick (no collision by default).
        Returns the lines the script printed."""
        target.args.motion = "hover"
        target.fly_leg = Mock()
        target.command_velocity = Mock()
        target.client.getMultirotorState.side_effect = [SimpleNamespace(
            timestamp=int((100 + .1 * i) * 1e9),
            kinematics_estimated=SimpleNamespace(linear_velocity=airsim.Vector3r()))
            for i in range(len(positions) + 1)]
        poses = iter([positions[0], *positions])      # first_position, then one per tick
        target.vehicle_position = lambda name: next(poses) if name == balloon.TARGET_NAME else interceptor
        records = iter(collisions)
        target.client.simGetCollisionInfo.side_effect = lambda vehicle_name: (
            next(records) if vehicle_name == balloon.TARGET_NAME
            else interceptor_record or NO_COLLISION)
        target.stop.is_set.side_effect = [False] * len(positions) + [True]
        with patch("builtins.print") as output:
            target.hold_orbit()
        return [c.args[0] for c in output.call_args_list]

    def test_motion_envelope_deviation_stops_before_another_command(self):
        target = self.make_balloon()
        target.args.motion = "orbit"
        target.fly_leg = Mock()
        target.command_velocity = Mock()
        # The interceptor is far away: nothing has struck the balloon yet.
        target.vehicle_position = lambda name: (68, 36, -45) if name == balloon.TARGET_NAME else (-30, 0, 0)
        target.client.getMultirotorState.return_value = SimpleNamespace(
            timestamp=100_000_000_000,
            kinematics_estimated=SimpleNamespace(linear_velocity=airsim.Vector3r()))
        with self.assertRaisesRegex(RuntimeError, "left motion envelope"):
            target.hold_orbit()
        target.command_velocity.assert_not_called()

    def test_collision_before_the_strike_still_stops_the_balloon(self):
        target = self.make_balloon()
        with self.assertRaisesRegex(RuntimeError, "collision with Tree"):
            self.hold_ticks(target, [(60, 36, -45)],
                            [SimpleNamespace(has_collided=True, time_stamp=101, object_name="Tree")])
        target.command_velocity.assert_not_called()

    def test_struck_balloon_leaves_the_envelope_and_flies_back_on_the_reference(self):
        target = self.make_balloon()
        on, hit, far, back = (60, 36, -45), (62.5, 36, -45), (63, 36, -45), (60.5, 36, -45)
        lines = self.hold_ticks(target, [on, hit, far, back],
                                [NO_COLLISION, INTERCEPTOR_STRIKE, INTERCEPTOR_STRIKE, INTERCEPTOR_STRIKE])
        self.assertEqual(target.command_velocity.call_count, 4)       # never stopped commanding
        self.assertLess(target.command_velocity.call_args_list[1].args[0][0], 0)   # toward the reference
        self.assertTrue(any("struck by the interceptor" in line for line in lines), lines)
        self.assertTrue(any("back on the hover reference 0.2 s after the strike "
                            "(largest offset 3.0 m)" in line for line in lines), lines)

    def test_interceptor_collision_record_alone_lifts_the_envelope(self):
        target = self.make_balloon()
        lines = self.hold_ticks(target, [(60, 36, -45), (63, 36, -45)],
                                [NO_COLLISION, INTERCEPTOR_STRIKE])
        self.assertEqual(target.command_velocity.call_count, 2)
        self.assertTrue(any("struck by the interceptor" in line for line in lines), lines)

    def test_interceptor_pass_within_the_strike_radius_lifts_the_envelope(self):
        target = self.make_balloon()
        lines = self.hold_ticks(target, [(60, 36, -45), (63, 36, -45)], [NO_COLLISION, NO_COLLISION],
                                interceptor=(62, 36, -45))
        self.assertEqual(target.command_velocity.call_count, 2)
        self.assertTrue(any("struck by the interceptor" in line for line in lines), lines)

    def test_interceptor_far_away_does_not_lift_the_envelope(self):
        target = self.make_balloon()
        with self.assertRaisesRegex(RuntimeError, "left motion envelope"):
            self.hold_ticks(target, [(60, 36, -45), (63, 36, -45)], [NO_COLLISION, NO_COLLISION],
                            interceptor=(60, 6, -45))          # 30 m off, at both ticks
        self.assertEqual(target.command_velocity.call_count, 1)   # nothing for the offending tick

    def test_collisions_after_the_strike_no_longer_stop_the_balloon(self):
        target = self.make_balloon()
        tree = SimpleNamespace(has_collided=True, time_stamp=102, object_name="Tree")
        self.hold_ticks(target, [(60, 36, -45), (61, 36, -45), (63, 36, -45)],
                        [NO_COLLISION, INTERCEPTOR_STRIKE, tree])
        self.assertEqual(target.command_velocity.call_count, 3)

    def test_interceptor_own_record_counts_when_the_balloon_s_was_overwritten(self):
        # AirSim keeps only each vehicle's latest collision: a balloon knocked into a tree
        # within one loop period loses the "Copter" record. The interceptor's record (it names
        # the balloon until the interceptor touches something else) still counts.
        target = self.make_balloon()
        tree = SimpleNamespace(has_collided=True, time_stamp=102, object_name="Tree")
        own = SimpleNamespace(has_collided=True, time_stamp=101, object_name="TargetDrone")
        lines = self.hold_ticks(target, [(60, 36, -45), (63, 36, -45)], [NO_COLLISION, tree],
                                interceptor=(68, 36, -45), interceptor_record=own)
        self.assertEqual(target.command_velocity.call_count, 2)
        self.assertTrue(any("struck by the interceptor" in line for line in lines), lines)

    def test_interceptor_record_naming_something_else_does_not_lift_the_envelope(self):
        target = self.make_balloon()
        ground = SimpleNamespace(has_collided=True, time_stamp=101, object_name="Landscape_1")
        with self.assertRaisesRegex(RuntimeError, "left motion envelope"):
            self.hold_ticks(target, [(60, 36, -45), (63, 36, -45)], [NO_COLLISION, NO_COLLISION],
                            interceptor=(60, 6, -45), interceptor_record=ground)

    def test_stale_collision_records_from_before_the_flight_neither_strike_nor_stop(self):
        # Records older than the flight (left over from an earlier run) must not count.
        target = self.make_balloon()
        old_tree = SimpleNamespace(has_collided=True, time_stamp=50, object_name="Tree")
        old_hit = SimpleNamespace(has_collided=True, time_stamp=50, object_name="TargetDrone")
        with self.assertRaisesRegex(RuntimeError, "left motion envelope"):   # at the second tick, not before
            self.hold_ticks(target, [(60, 36, -45), (63, 36, -45)], [old_tree, old_tree],
                            interceptor=(60, 6, -45), interceptor_record=old_hit)
        self.assertEqual(target.command_velocity.call_count, 1)   # the on-reference tick was normal

    def test_stale_interceptor_collision_on_the_balloon_does_not_count_as_a_strike(self):
        target = self.make_balloon()
        old = SimpleNamespace(has_collided=True, time_stamp=50, object_name="Copter")
        with self.assertRaisesRegex(RuntimeError, "left motion envelope"):
            self.hold_ticks(target, [(60, 36, -45), (63, 36, -45)], [old, old],
                            interceptor=(60, 6, -45))

    @patch.object(mission.time, "sleep")
    @patch.object(mission.time, "monotonic", side_effect=itertools.count(1, .25))
    def test_prelaunch_tracks_moving_target_before_mission(self, _clock, _sleep):
        test = self.make_mission()
        test.args = SimpleNamespace(balloon_motion="orbit", balloon_orbit_speed=1.5)
        test.ros_iface = Mock(tracker_state=2)
        test.capture_png = Mock()
        test.launcher = SimpleNamespace(yaw=0, pitch=-.8)
        positions = itertools.count(0, .3)

        def sample():
            y = next(positions)
            test.launcher.yaw = y / 70
            return {"target_pos": (70, y, -45), "target_vel": (0, 1.5, 0), "camera_error_deg": 1}

        test.sample = sample
        test.start_tracking()
        evidence = test.report["phases"]["prelaunch_tracking"]
        self.assertGreater(evidence["target_displacement_m"], .5)
        self.assertGreater(evidence["launcher_yaw_change_deg"], .1)
        # 起桨路径的 ON 由桥在 arm 边沿自动发布（arm_fc 已校验），此处不再手动发。
        test.ros_iface.publish_trigger.assert_not_called()

    @patch.object(mission.time, "sleep")
    @patch.object(mission.time, "monotonic", side_effect=itertools.count(1, .25))
    def test_aim_only_tracking_uses_disarmed_rc_preview(self, _clock, _sleep):
        test = self.make_mission()
        test.args = SimpleNamespace(balloon_motion="hover")
        test.ros_iface = Mock(tracker_state=2)
        test.capture_png = Mock()
        test.pulse_rc_trigger = Mock()
        test.calibrate_visual_target = Mock()  # 静态目标锁定后的视觉标定, 本用例不考察
        test.sample = Mock(return_value={
            "target_pos": (70, 0, -45), "target_vel": (0, 0, 0), "camera_error_deg": None})
        test.start_tracking(preview=True)
        test.pulse_rc_trigger.assert_called_once_with("ON")
        test.ros_iface.publish_trigger.assert_not_called()
        self.assertIn("prelaunch_tracking", test.report["phases"])

    @patch.object(mission.time, "sleep")
    @patch.object(mission.time, "monotonic", side_effect=itertools.count(1))
    def test_dynamic_readiness_rejects_stationary_target_even_if_tracker_locked(self, _clock, _sleep):
        test = self.make_mission()
        test.args = SimpleNamespace(balloon_motion="orbit", balloon_orbit_speed=1.5)
        test.ros_iface = Mock(tracker_state=2)
        test.capture_png = Mock()
        test.sample = Mock(return_value={
            "target_pos": (70, 0, -45), "target_vel": (0, 0, 0), "camera_error_deg": 0})
        with self.assertRaisesRegex(RuntimeError, "tracking/aim readiness failed"):
            test.start_tracking()
        self.assertNotIn("prelaunch_tracking", test.report["phases"])

    def test_visibility_conversion_preserves_wgs84_local_frame(self):
        origin = SimpleNamespace(latitude=47.641468, longitude=-122.140165, altitude=122)
        point = balloon.world_to_geopoint((0, 0, 0), origin)
        self.assertAlmostEqual(point.latitude, origin.latitude, places=8)
        self.assertAlmostEqual(point.longitude, origin.longitude, places=8)
        self.assertAlmostEqual(point.altitude, origin.altitude, places=5)
        point = balloon.world_to_geopoint((100, 0, -50), origin)
        self.assertGreater(point.latitude, origin.latitude)
        self.assertAlmostEqual(point.longitude, origin.longitude, places=8)
        self.assertAlmostEqual(point.altitude, 172, delta=.01)

    def test_direct_aloft_staging_skips_ground_climb_and_duplicate_park(self):
        for motion, expected_deploy in (("hover", (60, 36, -45)), ("orbit", (65, 36, -45))):
            with self.subTest(motion=motion):
                target = self.make_balloon()
                target.args.motion = motion
                target._parked = True
                target.corridor_clear = Mock(return_value=True)
                target.plan_route = Mock(side_effect=AssertionError("plan_route should not run when direct aloft clear"))
                target.vehicle_position = Mock(return_value=expected_deploy)
                with patch.object(balloon, "park_target") as park, patch.object(balloon.time, "sleep"):
                    target.reset_to_spawn()
                park.assert_not_called()
                self.assertEqual(target.route, [expected_deploy])
                state = target.client.simSetKinematics.call_args.args[0]
                self.assertEqual((state.position.x_val, state.position.y_val, state.position.z_val),
                                 tuple(p - o for p, o in zip(expected_deploy, target.spawn_offset)))

                # Obstructed direct aloft deploy must raise immediately for both hover and orbit
                target_obs = self.make_balloon()
                target_obs.args.motion = motion
                target_obs._parked = True
                target_obs.corridor_clear = Mock(return_value=False)
                target_obs.plan_route = Mock(side_effect=AssertionError("obstructed deploy_point must not fall back to plan_route"))
                with patch.object(balloon, "park_target"), patch.object(balloon.time, "sleep"), \
                        self.assertRaisesRegex(RuntimeError, "no obstacle-clear"):
                    target_obs.reset_to_spawn()

    def test_corridor_clear_checks_single_point_cube_and_deduplicates_waypoints(self):
        target = self.make_balloon()
        target.client.simTestLineOfSightBetweenPoints.return_value = True
        self.assertTrue(target.corridor_clear([(60, 36, -45)]))
        self.assertEqual(target.client.simTestLineOfSightBetweenPoints.call_count, 7)
        calls = target.client.simTestLineOfSightBetweenPoints.call_args_list
        # Verify center-piercing 7 rays span +-2.0 m (clearance = max(2.0, scale*1.5)) around (60, 36, -45)
        self.assertAlmostEqual(calls[4].args[0].altitude, 122 + 45, delta=.05)
        self.assertAlmostEqual(calls[6].args[0].altitude, 122 + 47, delta=.05)
        self.assertAlmostEqual(calls[6].args[1].altitude, 122 + 43, delta=.05)
        target.client.simTestLineOfSightBetweenPoints.side_effect = [True, False]
        self.assertFalse(target.corridor_clear([(60, 36, -45)]))

        # len(route) >= 2 checks 15 offsets per segment (center + 8 corners + 6 face centers)
        target_seg = self.make_balloon()
        target_seg.client.simTestLineOfSightBetweenPoints.return_value = True
        self.assertTrue(target_seg.corridor_clear([(0, 0, -45), (10, 0, -45)]))
        self.assertEqual(target_seg.client.simTestLineOfSightBetweenPoints.call_count, 15)
        target_seg.client.simTestLineOfSightBetweenPoints.reset_mock()
        target_seg.client.simTestLineOfSightBetweenPoints.side_effect = [True] * 14 + [False]
        self.assertFalse(target_seg.corridor_clear([(0, 0, -45), (10, 0, -45)]))

        target2 = self.make_balloon()
        target2.corridor_clear = Mock(return_value=True)
        route = target2.plan_route((0, 5, -5))
        self.assertEqual(route, [(0, 5, -5), (0, 5, -45), target2.standoff])

    @patch.object(balloon.time, "monotonic", side_effect=[0, 0, 1, 1, 100])
    def test_fly_leg_zero_error_does_not_divide_by_zero(self, _clock):
        target = self.make_balloon()
        target.client.simGetGroundTruthKinematics.return_value = SimpleNamespace(
            linear_velocity=airsim.Vector3r(3, 0, 0))
        target.vehicle_position = Mock(return_value=target.standoff)
        with self.assertRaisesRegex(RuntimeError, "did not settle at waypoint"):
            target.fly_leg(target.standoff)
        self.assertEqual(target.client.moveByVelocityAsync.call_args.args[:3], (0.0, 0.0, 0.0))

    @patch.object(balloon.time, "monotonic", side_effect=[0, 0, 0, 0, 100])
    def test_fly_leg_nonzero_error_uses_smooth_sqrt_braking_law(self, _clock):
        target = self.make_balloon()
        target.args.cruise = 15.0
        target.client.simGetGroundTruthKinematics.return_value = SimpleNamespace(
            linear_velocity=airsim.Vector3r(0, 0, 0))
        target.vehicle_position = Mock(return_value=(50, 36, -45))  # error = 10 m along +X
        with self.assertRaisesRegex(RuntimeError, "did not settle at waypoint"):
            target.fly_leg(target.standoff)
        vx, vy, vz = target.client.moveByVelocityAsync.call_args.args[:3]
        self.assertAlmostEqual(vx, math.sqrt(4.0 * 10.0), places=6)
        self.assertAlmostEqual(vy, 0.0)
        self.assertAlmostEqual(vz, 0.0)

    def test_run_overlaps_balloon_startup_with_sitl_and_ros_and_cleans_up_on_failure(self):
        test = self.make_mission()
        test.args = SimpleNamespace(
            balloon_script=Path("airsim_balloon_target.py"), launcher=None,
            aim_only=True, interactive=False)
        order = []
        test.preflight = Mock(side_effect=lambda: order.append("preflight"))
        def fake_start_balloon():
            order.append("start_balloon")
            test.balloon = Mock()
        test.start_balloon = Mock(side_effect=fake_start_balloon)
        test.start_sitl = Mock(side_effect=lambda: order.append("start_sitl"))
        test.start_ros = Mock(side_effect=lambda: order.append("start_ros"))
        test.wait_balloon = Mock(side_effect=lambda: order.append("wait_balloon"))
        test.align_ground_yaw = Mock(side_effect=lambda: order.append("align_ground_yaw"))
        test.calibrate_gimbal_aim = Mock()
        test.start_tracking = Mock()
        test.teardown = Mock()
        rc = test.run()
        self.assertEqual(rc, 0)
        self.assertEqual(order, ["preflight", "start_balloon", "start_sitl", "start_ros", "wait_balloon", "align_ground_yaw"])
        test.balloon.check_running.assert_called_once()

        # If start_ros fails after start_balloon registered self.balloon, teardown must stop it & park_target
        test2 = self.make_mission()
        test2.args = SimpleNamespace(
            host="127.0.0.1", rpc_port=41451, balloon_script=Path("airsim_balloon_target.py"),
            balloon_x=70, balloon_y=0, balloon_z=-45, balloon_motion="hover",
            balloon_orbit_radius=5.0, balloon_orbit_speed=1.5, launcher=None,
            aim_only=True, interactive=False)
        test2.origin = (0, 0, 0)
        test2.workdir = Path("/tmp/not-created-by-unit-test")
        test2.world_ready = True
        test2.client = Mock()
        proc = Mock()
        test2.preflight = Mock()
        test2.start_sitl = Mock()
        test2.start_ros = Mock(side_effect=RuntimeError("ros launch failed"))
        with patch.object(mission, "ManagedProcess", return_value=proc), \
                patch.object(mission, "park_target") as park, \
                patch.object(mission.rclpy, "shutdown"):
            rc2 = test2.run()
        self.assertEqual(rc2, 1)
        proc.stop.assert_called_once()
        park.assert_called_once_with(test2.client)

    @patch.object(mission, "ManagedProcess")
    def test_orbit_and_hover_wait_balloon_record_the_geometry(self, _proc):
        """wait_balloon records where the balloon stands; it does not gate on the standoff.

        It used to refuse an orbit centre outside 60-80 m horizontal (or the near-overhead
        geometry) and a balloon more than 2.5 m off its commanded orbit or hover point. That
        gate was disabled in commit 6c067f863 (2026-12-04, with the standoff moved to 80 m / 50 m
        up on a 20 m orbit, whose centre sits on the old window's edge) and removed from the
        script on 2026-12-15. Nothing else checks the standoff geometry: the balloon script only
        verifies its own staging pose and corridor.
        """
        def balloon_at(pos, vel):
            test.gt = Mock(return_value={"pos": pos, "vel": vel})
            test.wait_balloon()
            return test.report["phases"]["balloon"]

        test = self.make_mission()
        test.args = SimpleNamespace(
            host="127.0.0.1", rpc_port=41451, balloon_script=Path("airsim_balloon_target.py"),
            balloon_x=70, balloon_y=0, balloon_z=-45, balloon_motion="orbit",
            balloon_orbit_radius=10.0, balloon_orbit_speed=5.0)
        test.origin = (0, 0, 0)
        test.workdir = Path("/tmp/not-created-by-unit-test")
        test.launcher = None
        test.start_balloon()
        # Far side of the R=10 orbit around (70, 0, -45): the balloon is 80.3 m out while its centre
        # is 70 m. The retired gate bounded the centre, so this case passed it; it is recorded with
        # the commanded centre and the phase's geometry
        phase = balloon_at((80.3, 0, -45), (0, 5.0, 0))
        self.assertAlmostEqual(phase["horizontal_distance_m"], 80.3)
        self.assertEqual((phase["motion"], phase["orbit_radius_m"], phase["orbit_speed_m_s"]),
                         ("orbit", 10.0, 5.0))
        self.assertEqual((phase["height_m"], phase["ready_speed_m_s"]), (45.0, 5.0))
        self.assertEqual(phase["center_world_ned_m"], (70, 0, -45))   # the commanded orbit centre
        # off the orbit, or near its centre: the cases the retired gate refused; recorded as they are
        for pos, horizontal in (((83.0, 0, -45), 83.0), ((72.0, 0, -45), 72.0)):
            self.assertAlmostEqual(balloon_at(pos, (0, 5.0, 0))["horizontal_distance_m"], horizontal)
        # hover: at the former 60 m bound, overhead, and 5 m off its standoff: all recorded
        for bx, pos in ((60, (59.7, 0, -45)), (20, (20.2, 0, -45)), (20, (25, 0, -45))):
            test.args.balloon_motion = "hover"
            test.args.balloon_x = bx
            test.start_balloon()
            phase = balloon_at(pos, (0, 0, 0))
            self.assertAlmostEqual(phase["horizontal_distance_m"], math.hypot(*pos[:2]))
            self.assertEqual((phase["motion"], phase["ready_speed_m_s"]), ("hover", 0.0))


class HandHeldLaunchMissionTest(unittest.TestCase):
    """The mission's part of a hand-held launch: its options, the launch-time checks it relaxes
    by exactly the hand's offset, and the launch conditions it records."""

    def make_mission(self):
        return mission.InterceptMission(SimpleNamespace())

    def parse_config(self, text, overrides=()):
        with tempfile.TemporaryDirectory() as directory:
            directory = Path(directory)
            binary, eeprom = directory / "sitl.elf", directory / "eeprom.bin"
            binary.touch()
            eeprom.touch()
            config = directory / "mission.yaml"
            config.write_text(f"binary: {binary}\neeprom: {eeprom}\n{text}")
            return mission.parse_arguments(["--config", str(config), *overrides])

    def held(self, up=9.0, left=3.5, roll=19.0, tremor=0.0):
        return mission.HandHeldLaunch(up, left, roll, tremor, seed=1)

    def test_handheld_options_need_the_launcher_and_stay_in_range(self):
        def exit_code(text):
            with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit) as error:
                self.parse_config(text)
            return error.exception.code

        for text in ("handheld_launcher: true",                        # a hand holds the launcher
                     "launcher: true\nhandheld_target_up: 9.0",        # values without the hand
                     "launcher: true\nhandheld_seed: 3",
                     "launcher: true\nhandheld_launcher: true\nhandheld_target_up: 20",
                     "launcher: true\nhandheld_launcher: true\nhandheld_target_left: -12",
                     "launcher: true\nhandheld_launcher: true\nhandheld_roll: 40",
                     "launcher: true\nhandheld_launcher: true\nhandheld_tremor: -1",
                     "launcher: true\nhandheld_launcher: true\nhandheld_seed: -2"):
            with self.subTest(text=text):
                self.assertEqual(exit_code(text), 2)
        args = self.parse_config("launcher: true\nhandheld_launcher: true\nhandheld_target_up: 7.3\n"
                                 "handheld_target_left: 0.6\nhandheld_roll: 0\nhandheld_tremor: 2.5\n"
                                 "handheld_seed: 4")
        self.assertTrue(args.handheld_launcher)
        self.assertEqual((args.handheld_target_up, args.handheld_target_left, args.handheld_roll,
                          args.handheld_tremor, args.handheld_seed), (7.3, 0.6, 0.0, 2.5, 4))
        # nothing given: the hand is HandHeldLaunch's own defaults (the first real launch's)
        defaults = self.parse_config("launcher: true\nhandheld_launcher: true")
        self.assertEqual((defaults.handheld_target_up, defaults.handheld_target_left,
                          defaults.handheld_roll, defaults.handheld_tremor, defaults.handheld_seed),
                         (None, None, None, None, None))
        edges = self.parse_config("launcher: true\nhandheld_launcher: true\nhandheld_target_up: -15\n"
                                  "handheld_target_left: 10\nhandheld_roll: -30\nhandheld_tremor: 0\n"
                                  "handheld_seed: 0")
        self.assertEqual((edges.handheld_target_up, edges.handheld_tremor), (-15.0, 0.0))
        with contextlib.redirect_stderr(io.StringIO()):
            args = mission.parse_arguments(["--binary", str(Path(mission.__file__)), "--eeprom",
                                            str(Path(mission.__file__)), "--config",
                                            str(Path(mission.__file__).with_suffix(".yaml")),
                                            "--no-interactive", "--handheld-launcher",
                                            "--no-handheld-launcher"])
        self.assertFalse(args.handheld_launcher)             # switched off again on the command line

    @patch.object(mission.time, "sleep")
    @patch.object(mission.time, "monotonic", side_effect=itertools.count(1))
    def test_a_held_launch_leaves_the_estimator_on_the_crafts_own_heading(self, _clock, _sleep):
        # The craft is yawed 30 deg off the balloon because the hand rolls it; the estimator
        # agreeing with the craft is what matters, and nothing is pushed.
        test = self.make_mission()
        test.launcher = SimpleNamespace(handheld=self.held(), yaw=math.radians(30), pitch=0.0,
                                        attitude_deg=lambda: (19.0, -50.0, 30.0))
        test.imu_yaw_math = Mock(return_value=31.0)
        test.gt = Mock(side_effect=[{"pos": (70.0, 0.0, -45.0)}, {"pos": (0.0, 0.0, 0.0)}])
        test.rc = Mock()
        test.post_arm_yaw_check()
        test.rc.set.assert_not_called()

    @patch.object(mission.time, "sleep")
    @patch.object(mission.time, "monotonic", side_effect=itertools.count(1))
    def test_an_auto_aiming_launch_still_corrects_towards_the_balloon(self, _clock, _sleep):
        test = self.make_mission()
        test.launcher = SimpleNamespace(handheld=None, yaw=math.radians(30), pitch=0.0)
        test.imu_yaw_math = Mock(return_value=31.0)
        test.gt = Mock(side_effect=[{"pos": (70.0, 0.0, -45.0)}, {"pos": (0.0, 0.0, 0.0)}])
        test.rc = Mock()
        with self.assertRaisesRegex(RuntimeError, "post-arm yaw correction failed"):
            test.post_arm_yaw_check()
        test.rc.set.assert_called()

    def aligned_mission(self, aligned_deg, imu_deg=None):
        """A --no-launcher mission whose craft sits at the origin with the balloon `aligned_deg`
        clockwise from north, 70 m away and 45 m up, on which align_ground_yaw has run: the craft
        teleported to that heading, the estimator (reading `imu_deg`; the same by default)
        converged onto it. Returns (mission, placer of the balloon at a new bearing)."""
        test = self.make_mission()
        test.launcher = None
        test.rc = Mock()
        test.client = Mock()
        test.client.simGetVehiclePose.return_value = airsim.Pose(airsim.Vector3r(0, 0, 0))
        balloon = {"pos": None}

        def place(bearing_deg):
            a = math.radians(bearing_deg)
            balloon["pos"] = (70.0 * math.cos(a), 70.0 * math.sin(a), -45.0)

        def truth(name=mission.VEHICLE):
            if name == mission.TARGET:
                return {"pos": balloon["pos"]}
            return {"pos": (0.0, 0.0, 0.0), "rpy": (0.0, 0.0, aligned_deg)}

        test.gt = Mock(side_effect=truth)
        test.imu_yaw_math = Mock(return_value=aligned_deg if imu_deg is None else imu_deg)
        place(aligned_deg)
        test.align_ground_yaw()
        # the heading the craft was teleported to is the one the post-arm check compares with
        q = test.client.simSetVehiclePose.call_args.args[0].orientation
        teleported = math.degrees(math.atan2(2 * (q.w_val * q.z_val + q.x_val * q.y_val),
                                             1 - 2 * (q.y_val ** 2 + q.z_val ** 2)))
        self.assertAlmostEqual(teleported, aligned_deg)
        return test, place

    @patch.object(mission.time, "sleep")
    @patch.object(mission.time, "monotonic", side_effect=itertools.count(1))
    def test_post_arm_yaw_check_judges_the_estimator_against_the_heading_it_was_aligned_to(
            self, _clock, _sleep):
        """The balloon keeps orbiting between the ground alignment and the arming (5 m/s on a
        20 m orbit: 4.6-6.8 deg in 4-6 s; 12 flights of 2026-12-16). Against the balloon's LIVE
        bearing an estimator converged onto the teleport read 6+ deg off, the ground correction
        chased the moving bearing for 45 s, failed, and the flight aborted (6 of 12). The check
        is about the estimator: its reference is the heading the craft was teleported to."""
        test, place = self.aligned_mission(12.5)
        place(12.5 + 8.0)                        # the balloon moved on; the craft did not
        with patch.object(mission, "log") as log:
            test.post_arm_yaw_check()            # HEAD: "post-arm yaw correction failed"
        test.rc.set.assert_not_called()
        self.assertEqual(log.call_args.args[0],
                         "post-arm yaw ok (imu 12.5 vs bearing at alignment 12.5)")

    @patch.object(mission.time, "sleep")
    @patch.object(mission.time, "monotonic", side_effect=itertools.count(1))
    def test_post_arm_yaw_check_still_catches_an_estimator_that_missed_the_teleport(
            self, _clock, _sleep):
        """The frozen reference is no free pass: an estimator 7 deg off the teleport heading (inside
        the 8 deg align_ground_yaw lets through) is still corrected, and with a craft that cannot
        yaw on the ground the flight still fails on it."""
        test, place = self.aligned_mission(12.5, imu_deg=19.5)
        with self.assertRaisesRegex(RuntimeError, "post-arm yaw correction failed at imu 19.5"):
            test.post_arm_yaw_check()
        test.rc.set.assert_called()

    @patch.object(mission.time, "sleep")
    @patch.object(mission.time, "monotonic", side_effect=itertools.count(1))
    def test_post_arm_yaw_check_of_a_self_aiming_launcher_keeps_the_live_bearing(
            self, _clock, _sleep):
        """A launcher that aims itself never goes through the teleport: nothing is frozen for it
        and the estimator is still judged against the balloon's live bearing (it follows it)."""
        test = self.make_mission()
        test.launcher = SimpleNamespace(handheld=None, yaw=math.radians(12.5), pitch=0.0)
        test.gt = Mock(side_effect=lambda name=None: {
            "pos": (70.0, 0.0, -45.0) if name == mission.TARGET else (0.0, 0.0, 0.0)})
        test.rc = Mock()
        test.imu_yaw_math = Mock(return_value=12.5)   # on the launcher's heading; the balloon at 0
        with self.assertRaisesRegex(RuntimeError, "post-arm yaw correction failed at imu 12.5 "
                                                   r"\(wanted 0.0\)"):
            test.post_arm_yaw_check()
        test.rc.set.assert_called()

    @patch.object(mission.time, "sleep")
    @patch.object(mission.time, "monotonic", side_effect=itertools.count(1))
    def test_post_arm_yaw_correction_pushes_the_stick_towards_the_wanted_heading(self, _clock, _sleep):
        """A positive error (the wanted heading clockwise of the estimator's) is a stick to the
        right, 1500 + deflection, as in the hover's facing loop and airsim_control_test's
        direction check (yaw 1600 turns the heading +). Until 2026-12-17 the stick went the
        other way: the correction could only drive the error up."""
        test, _ = self.aligned_mission(12.5, imu_deg=19.5)       # error -7 deg: turn counter-clockwise
        with self.assertRaisesRegex(RuntimeError, "post-arm yaw correction failed"):
            test.post_arm_yaw_check()
        sticks = [c.kwargs["yaw"] for c in test.rc.set.call_args_list if "yaw" in c.kwargs]
        self.assertEqual(sticks[0], 1472)                        # 1500 + 4 * (12.5 - 19.5)
        self.assertTrue(all(s == 1472 for s in sticks[:-1]) and sticks[-1] == 1500)
        test, _ = self.aligned_mission(12.5, imu_deg=5.5)        # error +7 deg: turn clockwise
        with self.assertRaisesRegex(RuntimeError, "post-arm yaw correction failed"):
            test.post_arm_yaw_check()
        sticks = [c.kwargs["yaw"] for c in test.rc.set.call_args_list if "yaw" in c.kwargs]
        self.assertEqual(sticks[0], 1528)

    @patch.object(mission.time, "sleep")
    @patch.object(mission.time, "monotonic", side_effect=itertools.count(1))
    def test_post_arm_yaw_correction_is_read_again_once_the_stick_is_centred(self, _clock, _sleep):
        """The loop decides on a 0.28 s boxcar mean. A craft that does yaw (the real vehicle: the
        simulator's never turned, 0 of 6) can be swinging through the tolerance: the heading is
        read once more with the stick centred, and a craft that swung out keeps being pushed.
        Without that second reading this craft would have been logged 'corrected' at 11.0 deg and
        left at 16."""
        test, _ = self.aligned_mission(12.5)
        # the heading per read: the check's own first one, then the loop's (19.5 -> in -> out -> in -> settled)
        test.mean_imu_yaw = Mock(side_effect=[19.5, 11.0, 16.0, 13.0, 12.0])
        with patch.object(mission, "log") as log:
            test.post_arm_yaw_check()
        self.assertEqual(log.call_args.args[0], "post-arm yaw corrected to 13.0, 12.0 after the stick was centred")
        self.assertEqual([(c.kwargs["yaw"], c.kwargs["throttle"]) for c in test.rc.set.call_args_list],
                         [(1500, 1000), (1486, 1120), (1500, 1000)])   # centred; -3.5 deg: left; centred
        # the IMU stream dropping during that second reading is no verdict either: it ends there
        test, _ = self.aligned_mission(12.5)
        test.mean_imu_yaw = Mock(side_effect=[19.5, 11.0, None])
        with patch.object(mission, "log"):
            test.post_arm_yaw_check()
        self.assertEqual(test.rc.set.call_args.kwargs, {"yaw": 1500, "throttle": 1000})

    def grounded_mission(self, airborne_timestamp=None, height=0.0, unreadable=False):
        """A --no-launcher mission that was armed at the origin and never took off (or, with
        airborne_timestamp, one that has). The simulator reports the craft `height` metres above
        the origin; with `unreadable` it cannot be read at all."""
        test = self.make_mission()
        test.launcher = None
        test.armed_once = True
        test.origin = (0.0, 0.0, 0.0)
        test.airborne_timestamp = airborne_timestamp
        test.rc = Mock()
        test.craft_airborne = Mock()                      # must not be asked (see the launcher test)
        if unreadable:
            test.gt = Mock(side_effect=RuntimeError("state unreadable"))
        else:
            test.gt = Mock(return_value={"pos": (0.0, 0.0, -height)})
        test.stop_live_mission = Mock()
        return test

    def test_return_home_of_a_craft_on_the_ground_does_not_ask_for_a_rescue(self):
        """Armed, then aborted before the takeoff (the post-arm yaw check of 2026-12-16): the craft
        is on the ground. The one-key RTH used to ask the firmware for a GPS Rescue that does not
        engage for a craft that was never throttled up, and report RTH FAIL 20 s later; the
        cleanup disarms the craft."""
        test = self.grounded_mission()
        with patch.object(mission, "log") as log:
            test.return_home()
        self.assertEqual(test.report["phases"]["rth"], {"outcome": "not-launched-home",
                                                        "reason": "on the ground"})
        test.rc.set.assert_not_called()                          # no RTH dial, no stick
        test.craft_airborne.assert_not_called()                  # decided by the height alone
        test.stop_live_mission.assert_called_once()
        self.assertEqual(test.stage, "rth")
        self.assertIn("on the ground", log.call_args.args[0])
        # the pilot's dial detent 6 (interactive) is not a return either, and says how to disarm
        test.report["phases"].pop("rth")
        with patch.object(mission, "log") as log:
            test.interactive_return_home()
        self.assertEqual(test.report["phases"]["rth"]["outcome"], "not-launched-home")
        self.assertIn("AUX3", log.call_args.args[0])

    @patch.object(mission.time, "sleep")
    def test_return_home_still_flies_a_craft_that_left_the_ground(self, _sleep):
        """Not a free pass for anything low: decided by the height alone. Once a takeoff has been
        seen the return is requested and supervised as before; a craft that is off the ground
        without the bookkeeping (an RC takeoff that stopped at 2 m - craft_airborne() would call
        it safe to disarm) returns too; so does one the simulator cannot describe."""
        flown = (dict(airborne_timestamp=123.0),                       # has flown, back on the ground
                 dict(airborne_timestamp=123.0, height=0.0),
                 dict(height=0.5),                                     # just off the ground
                 dict(height=2.0),                                     # below craft_airborne's 2.5 m
                 dict(height=5.0),                                     # flying
                 dict(unreadable=True))                                # no verdict from the simulator
        for case in flown:
            with self.subTest(case=case):
                test = self.grounded_mission(**case)
                test.wait = Mock(return_value={"modes": [0, 1, 3, 58]})   # the rescue engaged
                test.supervise_rth_return = Mock(return_value="returned")
                with patch.object(mission, "log"):
                    test.return_home()
                test.supervise_rth_return.assert_called_once()
                self.assertIs(test.rc.set.call_args.kwargs["mode6"], mission.joystick.MODE6_VALUES_US[5])
        test = self.grounded_mission(height=0.49)
        test.supervise_rth_return = Mock()
        with patch.object(mission, "log"):
            test.return_home()
        test.supervise_rth_return.assert_not_called()
        self.assertEqual(test.report["phases"]["rth"]["outcome"], "not-launched-home")

    def test_a_craft_on_a_launcher_keeps_its_own_not_launched_rule(self):
        """A launcher that has not released is the launcher's rule (it disarms the craft), not the
        on-the-ground rule; that rule reads the simulator's height, and must not be asked for a
        held craft (a dead simulator script once made a disarm decision: craft_airborne, 2026-12-04)."""
        test = self.grounded_mission()
        test.launcher = SimpleNamespace(released=False, pivot=(0.0, 0.0, 0.0))
        test.gt = Mock(side_effect=AssertionError("the launcher rule must not read the simulator state"))
        with patch.object(mission, "log"):
            test.return_home()
        test.rc.set.assert_called_once_with(arm=mission.joystick.RC_MIN_US, throttle=1000)
        self.assertEqual(test.report["phases"]["rth"], {"outcome": "not-launched-home"})

    def lock_test(self, launcher, camera_error):
        test = self.make_mission()
        test.args = SimpleNamespace(balloon_motion="hover")
        test.ros_iface = Mock(tracker_state=2)
        test.capture_png = Mock()
        test.calibrate_visual_target = Mock()
        test.launcher = launcher
        test.sample = Mock(return_value={"target_pos": (70.0, 0.0, -45.0), "target_vel": (0.0, 0.0, 0.0),
                                         "camera_error_deg": camera_error})
        return test

    @patch.object(mission.time, "sleep")
    @patch.object(mission.time, "monotonic", side_effect=itertools.count(1, .25))
    def test_the_lock_accepts_the_balloon_where_the_hand_holds_it(self, _clock, _sleep):
        offset = math.hypot(9.0, 3.5)
        test = self.lock_test(SimpleNamespace(handheld=self.held(), yaw=0.0, pitch=-.8), offset + 4.0)
        test.start_tracking()
        self.assertIn("prelaunch_tracking", test.report["phases"])
        # well beyond the hand's offset, the same flight is refused
        test = self.lock_test(SimpleNamespace(handheld=self.held(), yaw=0.0, pitch=-.8), offset + 10.0)
        with self.assertRaisesRegex(RuntimeError, "tracking/aim readiness failed"):
            test.start_tracking()
        # and an auto-aiming launcher keeps its 5 deg
        test = self.lock_test(SimpleNamespace(handheld=None, yaw=0.0, pitch=-.8), offset + 4.0)
        with self.assertRaisesRegex(RuntimeError, "tracking/aim readiness failed"):
            test.start_tracking()

    @patch.object(mission.time, "sleep")
    def test_the_launch_conditions_are_recorded_with_the_release(self, _sleep):
        test = self.make_mission()
        test.rc = Mock(error=None)
        test.ros_iface = Mock(control_sequence=1)
        test.ros_iface.trigger_seen.side_effect = [False, True]
        test.ros_iface.target_los = SimpleNamespace(
            header=SimpleNamespace(frame_id="camera_flu"),
            twist=SimpleNamespace(linear=(0.0, -math.radians(9.0), math.radians(3.5))))
        test.launcher = Mock(released=False, held_rate_rms_dps=Mock(return_value=(2.9, 3.1, 3.0)))
        test.launcher.release.side_effect = lambda: setattr(test.launcher, "released", True)
        test.last_state = {"camera_error_deg": 9.8, "rpy": (19.0, -50.3, 4.3),
                           "omega": (0.01, 0.02, -0.03)}
        result = {}
        test.pulse_rc_trigger("MISSION", on_poll=lambda: test.release_launcher_on_command(0, 0, result))
        conditions = result["launch_conditions"]
        self.assertAlmostEqual(conditions["camera_error_deg"], 9.8)
        self.assertEqual(conditions["truth_rpy_deg"], (19.0, -50.3, 4.3))
        self.assertAlmostEqual(conditions["truth_angular_velocity_dps"][2], math.degrees(-0.03))
        self.assertEqual(conditions["held_rate_rms_dps"], (2.9, 3.1, 3.0))
        self.assertAlmostEqual(conditions["tracker_up_deg"], 9.0)      # -pitch: up is negative pitch
        self.assertAlmostEqual(conditions["tracker_left_deg"], 3.5)

    def test_a_lost_tracker_leaves_the_image_angles_out_of_the_record(self):
        test = self.make_mission()
        test.launcher = None
        self.assertEqual(test.launch_conditions(), {
            "camera_error_deg": None, "truth_rpy_deg": None, "truth_angular_velocity_dps": None,
            "held_rate_rms_dps": None, "sway_rate_rms_dps": None, "hand_trigger": None})
        test.ros_iface = SimpleNamespace(target_los=SimpleNamespace(
            header=SimpleNamespace(frame_id=""), twist=SimpleNamespace(linear=(0, 0, 0))))
        self.assertNotIn("tracker_up_deg", test.launch_conditions())

    def test_the_tracker_angles_come_from_the_message_the_tracker_publishes(self):
        # TwistStamped carries geometry_msgs/Vector3, which is not a tuple: reading it as one
        # would silently drop the image angles from every real flight's record.
        vector = SimpleNamespace(x=0.1, y=-math.radians(9.0), z=math.radians(3.5))
        test = self.make_mission()
        test.launcher = None
        test.ros_iface = SimpleNamespace(target_los=SimpleNamespace(
            header=SimpleNamespace(frame_id="camera_flu"), twist=SimpleNamespace(linear=vector)))
        conditions = test.launch_conditions()
        self.assertAlmostEqual(conditions["tracker_up_deg"], 9.0)
        self.assertAlmostEqual(conditions["tracker_left_deg"], 3.5)

    def test_the_release_records_the_launch_as_it_was_held(self):
        # The MISSION trigger hands the gimbal to the balloon and the held offset decays before
        # the release ~0.5 s later: the record is the snapshot taken while still held.
        test = self.make_mission()
        test.rc = Mock(error=None)
        test.ros_iface = Mock(control_sequence=1)
        test.ros_iface.trigger_seen.side_effect = [False, True]
        test.launcher = Mock(released=False)
        test.launcher.release.side_effect = lambda: setattr(test.launcher, "released", True)
        test.held_conditions = {"camera_error_deg": 9.66, "truth_rpy_deg": (19.0, -52.0, -4.0),
                                "tracker_up_deg": 9.0, "tracker_left_deg": 3.5}
        test.last_state = {"camera_error_deg": 3.4, "rpy": (2.0, -49.0, -6.0)}
        result = {}
        with patch.object(mission.time, "sleep"):
            test.pulse_rc_trigger("MISSION",
                                  on_poll=lambda: test.release_launcher_on_command(0, 0, result))
        self.assertEqual(result["launch_conditions"], test.held_conditions)

    @patch.object(mission.time, "sleep")
    @patch.object(mission.time, "monotonic", side_effect=itertools.count(1, .25))
    def test_the_lock_gives_a_rough_hand_room_for_its_sway(self, _clock, _sleep):
        rough = mission.HandHeldLaunch(9.0, 3.5, 19.0, 15.0, seed=1)
        test = self.lock_test(SimpleNamespace(handheld=rough, yaw=0.0, pitch=-.8), 18.0)
        test.start_tracking()                       # 9.66 + 5 + 15, capped at 20
        self.assertIn("prelaunch_tracking", test.report["phases"])
        test = self.lock_test(SimpleNamespace(handheld=rough, yaw=0.0, pitch=-.8), 21.0)
        with self.assertRaisesRegex(RuntimeError, "tracking/aim readiness failed"):
            test.start_tracking()

    @patch.object(mission.time, "sleep")
    @patch.object(mission.time, "monotonic", side_effect=itertools.count(1))
    def test_a_swaying_craft_is_judged_by_its_mean_heading(self, _clock, _sleep):
        # The FC's estimate sways with the craft (it is the craft): only its mean is the
        # estimator's error, and a single sample must not pass a 7 deg mistake.
        test = self.make_mission()
        test.launcher = SimpleNamespace(handheld=self.held(tremor=3.0), yaw=math.radians(30),
                                        pitch=0.0)
        test.gt = Mock(side_effect=lambda name=None: {
            "pos": (70.0, 0.0, -45.0) if name == mission.TARGET else (0.0, 0.0, 0.0)})
        samples = itertools.cycle([33.0, 27.0, 31.0, 29.0, 30.0])
        test.imu_yaw_math = Mock(side_effect=lambda: next(samples))
        test.rc = Mock()
        test.post_arm_yaw_check()
        test.rc.set.assert_not_called()
        # a mean 7 deg off the held heading is corrected, however the sway moves it
        samples = itertools.cycle([39.0, 36.0, 38.0, 35.0, 37.0])
        test.imu_yaw_math = Mock(side_effect=lambda: next(samples))
        with self.assertRaisesRegex(RuntimeError, "post-arm yaw correction failed"):
            test.post_arm_yaw_check()
        test.rc.set.assert_called()

    @staticmethod
    def image(up, left):
        """A /fpv/target_los with the balloon `up` above and `left` left of the image centre."""
        return SimpleNamespace(header=SimpleNamespace(frame_id="camera_flu"),
                               twist=SimpleNamespace(linear=SimpleNamespace(
                                   x=0.0, y=-math.radians(up), z=math.radians(left))))

    def held_mission(self, offsets, tremor=2.0):
        """A hand-held mission whose tracker reports the balloon at the given (up, left) offsets
        from where it is held, one per sample of the pilot's wait (the last one repeats)."""
        test = self.make_mission()
        test.launcher = SimpleNamespace(handheld=self.held(tremor=tremor))
        test.ros_iface = SimpleNamespace(tracker_state=2)
        test.sample = Mock()
        test.hand_offset_deg = Mock(side_effect=itertools.chain(offsets, itertools.repeat(offsets[-1]))
                                    if isinstance(offsets, (tuple, list)) else offsets)
        return test

    @patch.object(mission.time, "sleep")
    @patch.object(mission.time, "monotonic", side_effect=itertools.count(1, .1))
    def test_the_pilot_fires_once_the_balloon_sits_where_it_is_held(self, _clock, _sleep):
        test = self.held_mission([4.0, 3.1, 2.2, 1.8, 2.4, 9.9])     # wander, then settled at 2.2
        info = test.wait_for_the_hand()
        self.assertTrue(info["within_tolerance"])
        self.assertAlmostEqual(info["tolerance_deg"], 2.5)          # 2 deg and a quarter of the tremor
        self.assertGreaterEqual(info["waited_s"], .5)               # it dwelt there
        self.assertEqual(test.launch_conditions()["hand_trigger"], info)
        self.assertEqual(test.sample.call_count, 5)                 # two outside, half a second inside

    @patch.object(mission.time, "sleep")
    @patch.object(mission.time, "monotonic", side_effect=itertools.count(1, .1))
    def test_a_hand_that_never_settles_is_launched_from_and_recorded(self, _clock, _sleep):
        test = self.held_mission(itertools.cycle([2.4, 3.0]))       # in and out: never for the dwell
        info = test.wait_for_the_hand()
        self.assertFalse(info["within_tolerance"])
        # 20 s: the replayed hand settles within 2 s in 95 of 100 flights up to 3 deg/s and
        # within 5.4 s at 6, so this leaves a rough hand its chance and a flight its 500 s budget
        self.assertEqual(mission.HAND_TRIGGER_WAIT_S, 20.0)
        self.assertGreaterEqual(info["waited_s"], 19.8)
        self.assertLessEqual(info["waited_s"], 21.0)
        self.assertEqual(test.launch_conditions()["hand_trigger"], info)

    @patch.object(mission.time, "sleep")
    @patch.object(mission.time, "monotonic", side_effect=itertools.count(1, .1))
    def test_a_balloon_lost_during_the_wait_is_not_blamed_on_the_hand(self, _clock, _sleep):
        # The lock was good when the wait began. A balloon lost meanwhile ends the wait as what
        # it is - not as "the hand did not settle" - and nothing is launched at it.
        test = self.held_mission(itertools.cycle([1.0]))
        test.ros_iface.tracker_state = 3
        with self.assertRaisesRegex(RuntimeError, "vision lock lost while waiting for the hand"):
            test.wait_for_the_hand()
        # a flicker shorter than the grace does not: the wait goes on
        test = self.held_mission(itertools.cycle([1.0]))
        test.ros_iface.tracker_state = 3
        original = test.sample
        flicker = itertools.count()

        def state_flips():
            original()
            test.ros_iface.tracker_state = 3 if next(flicker) < 5 else 2     # 0.5 s lost, then back
        test.sample = Mock(side_effect=state_flips)
        info = test.wait_for_the_hand()
        self.assertTrue(info["within_tolerance"])

    def test_a_tracker_that_stopped_leaving_its_last_reading_standing_does_not_settle_the_hand(self):
        # The tracker's thread can die with its last valid LOS still published: a reading older
        # than TRACKER_LOS_MAX_AGE_S is no reading.
        test = self.make_mission()
        test.launcher = SimpleNamespace(handheld=self.held())
        now = SimpleNamespace(nanoseconds=10_000_000_000)
        los = self.image(8.6, 3.1)
        los.header.stamp = SimpleNamespace(sec=10, nanosec=0)
        clock = SimpleNamespace(get_clock=Mock(return_value=SimpleNamespace(now=Mock(return_value=now))))
        test.ros_iface = SimpleNamespace(target_los=los, **vars(clock))
        self.assertAlmostEqual(test.hand_offset_deg(), .4)
        now.nanoseconds = 10_900_000_000                         # 0.9 s later: still a reading
        self.assertAlmostEqual(test.hand_offset_deg(), .4)
        now.nanoseconds = 11_000_000_000                         # TRACKER_LOS_MAX_AGE_S: the last accepted
        self.assertAlmostEqual(test.hand_offset_deg(), .4)
        now.nanoseconds = 11_200_000_000                         # 0.2 s more: frozen
        self.assertIsNone(test.hand_offset_deg())
        self.assertIsNone(test.tracker_image_deg())
        self.assertEqual(test.tracker_image_deg(max_age_s=None), (8.6, 3.1))   # the reading itself

    def test_the_wait_is_sized_by_the_hand_and_skipped_without_one(self):
        for tremor, tolerance in ((0.0, 2.0), (2.0, 2.5), (12.0, 5.0)):
            with self.subTest(tremor=tremor):
                test = self.make_mission()
                test.launcher = SimpleNamespace(handheld=self.held(tremor=tremor))
                self.assertAlmostEqual(test.hand_trigger_tolerance_deg(), tolerance)
        test = self.make_mission()
        test.launcher = SimpleNamespace(handheld=None)
        test.ros_iface = SimpleNamespace(target_los=self.image(7.1, 3.0))
        self.assertIsNone(test.hand_trigger_tolerance_deg())
        self.assertIsNone(test.hand_offset_deg())                  # nothing is asked of a hand

    def test_the_offset_is_measured_from_where_the_hand_holds_the_balloon(self):
        test = self.make_mission()
        test.launcher = SimpleNamespace(handheld=self.held())      # 9.0 up, 3.5 left
        test.ros_iface = SimpleNamespace(target_los=self.image(7.1, -2.6))
        self.assertAlmostEqual(test.hand_offset_deg(), max(abs(7.1 - 9.0), abs(-2.6 - 3.5)))
        test.ros_iface = SimpleNamespace(target_los=self.image(8.6, 3.1))
        self.assertAlmostEqual(test.hand_offset_deg(), .4)
        lost = self.image(8.6, 3.1)
        lost.header.frame_id = ""                                  # the tracker lost the balloon
        test.ros_iface = SimpleNamespace(target_los=lost)
        self.assertIsNone(test.hand_offset_deg())
        test.ros_iface = None
        self.assertIsNone(test.tracker_image_deg())

    def test_the_aiming_time_before_the_pilot_fires_is_the_dwell(self):
        # --hand-dwell (user, 2026-12-18): longer when the detector keeps losing the balloon in
        # the first seconds after the launch; the balloon must sit in the hand for that long
        test = self.held_mission([2.0] * 200)
        test.args = SimpleNamespace(hand_dwell=3.0)
        with patch.object(mission.time, "monotonic", side_effect=itertools.count(1, .1)), patch.object(mission.time, "sleep"):
            info = test.wait_for_the_hand()
        self.assertTrue(info["within_tolerance"])
        self.assertGreaterEqual(info["waited_s"], 3.0)                      # as long as it was asked to aim
        self.assertEqual(info["dwell_s"], 3.0)
        test = self.held_mission([2.0] * 200)
        with patch.object(mission.time, "monotonic", side_effect=itertools.count(1, .1)), patch.object(mission.time, "sleep"):
            info = test.wait_for_the_hand()
        self.assertEqual(info["dwell_s"], mission.HAND_TRIGGER_DWELL_S)    # not asked: 0.5 s
        self.assertGreaterEqual(info["waited_s"], 0.5)
        self.assertLess(info["waited_s"], 3.0)
        here = Path(mission.__file__).resolve()
        base = ["--binary", str(here), "--eeprom", str(here)]          # only parsed, nothing is run
        hand = ["--launcher", "--handheld-launcher"]
        self.assertEqual(mission.parse_arguments([*base, *hand, "--hand-dwell", "3"]).hand_dwell, 3.0)
        self.assertIsNone(mission.parse_arguments([*base, *hand]).hand_dwell)
        # the aiming time is always available: a dwell longer than the hand's own 20 s to settle
        # still ends settled (it used to be able to end as "did not settle" whatever the hand did)
        test = self.held_mission([2.0] * 2000)
        test.args = SimpleNamespace(hand_dwell=30.0)
        with patch.object(mission.time, "monotonic", side_effect=itertools.count(1, .02)), \
                patch.object(mission.time, "sleep"):
            info = test.wait_for_the_hand()
        self.assertTrue(info["within_tolerance"])
        self.assertGreaterEqual(info["waited_s"], 30.0)
        for refused in ("0", "-1", "nan", "inf"):
            with self.subTest(refused=refused), contextlib.redirect_stderr(io.StringIO()), \
                    self.assertRaises(SystemExit) as error:
                mission.parse_arguments([*base, "--hand-dwell", refused])
            self.assertEqual(error.exception.code, 2)
        # a hand option: without --handheld-launcher it is refused like the others
        with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit) as error:
            mission.parse_arguments([*base, "--launcher", "--hand-dwell", "3"])
        self.assertEqual(error.exception.code, 2)
        with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit) as error:
            mission.parse_arguments([*base, "--handheld-launcher", "--hand-dwell", "3"])   # and needs the launcher
        self.assertEqual(error.exception.code, 2)

    def test_a_hand_that_held_for_less_than_the_asked_aiming_time_is_recorded_unsettled(self):
        # the balloon in the hand for the last second of the 20 s the hand keeps, the dwell 5 s:
        # the launch is "did not settle" (and launched from anyway), by the asked dwell - not by
        # the 0.5 s default
        test = self.held_mission([3.0] * 440 + [2.0] * 200)       # 0.05 s a poll: in the hand from 22.0 s
        test.args = SimpleNamespace(hand_dwell=5.0)
        clock = SimpleNamespace(t=1000.0)
        clock.monotonic = lambda: clock.t
        clock.sleep = lambda s: setattr(clock, "t", clock.t + s)
        with patch.object(mission.time, "monotonic", clock.monotonic), patch.object(mission.time, "sleep", clock.sleep):
            info = test.wait_for_the_hand()
        self.assertFalse(info["within_tolerance"])                # 3 s in the hand at the 25 s deadline: under the 5 s
        self.assertEqual((info["dwell_s"], info["tolerance_deg"]), (5.0, 2.5))
        self.assertAlmostEqual(info["waited_s"], 25.0, delta=0.1)   # the hand's 20 s and the 5 s of aiming

    def test_only_a_scripted_hand_held_launch_waits_for_the_hand(self):
        class AfterTheReturn(Exception):
            pass

        class Interface:
            tracker_state = 2
            mission_event = None

            @property
            def control_sequence(self):                            # read right after the wait
                raise AfterTheReturn()

        def waits(launcher, trigger_mission):
            test = self.make_mission()
            test.launcher, test.ros_iface = launcher, Interface()
            test.client = SimpleNamespace(getMultirotorState=Mock(return_value=SimpleNamespace(timestamp=0)))
            test.wait_for_the_hand = Mock(return_value={})
            stages = []
            original = test.wait_for_the_hand

            def waiting():
                stages.append(test.stage)                       # what the supervision believes meanwhile
                return original()
            test.wait_for_the_hand = Mock(side_effect=waiting)
            with self.assertRaises(AfterTheReturn):
                test.run_intercept(trigger_mission=trigger_mission)
            return test.wait_for_the_hand.call_count, stages
        held = SimpleNamespace(handheld=self.held())
        self.assertEqual(waits(held, True), (1, ["track"]))   # the scripted pilot waits, craft still held
        self.assertEqual(waits(held, False), (0, []))         # a pilot's own MISSION does not
        self.assertEqual(waits(SimpleNamespace(handheld=None), True), (0, []))
        self.assertEqual(waits(None, True), (0, []))

    def held_at_phase(self, phases, offsets, wanted=0.0):
        """A hand-held launch held for orbit phase `wanted`, polled on a clock that advances 0.05 s
        per poll: the balloon's phase from `phases` (first: at the wait, then one per poll) and
        its offset from the hold from `offsets` (one per poll inside the phase window); the last
        value of each repeats. Returns (mission, clock)."""
        test = self.make_mission()
        test.args = SimpleNamespace(handheld_phase=wanted, balloon_orbit_radius=10.0, balloon_orbit_speed=6.0)
        test.ros_iface = SimpleNamespace(tracker_state=2)
        test.sample = Mock()
        clock = SimpleNamespace(t=1000.0)
        clock.monotonic = lambda: clock.t
        clock.sleep = lambda s: setattr(clock, "t", clock.t + s)
        phase_readings = itertools.chain(phases, itertools.repeat(phases[-1]))
        offset_readings = itertools.chain(offsets, itertools.repeat(offsets[-1]))
        test.handover_phase = Mock(side_effect=lambda state=None: next(phase_readings))
        test.hand_offset_deg = Mock(side_effect=lambda: next(offset_readings))
        test.hand_trigger_tolerance_deg = Mock(return_value=2.5)
        return test, clock

    def hold_for_phase(self, test, clock):
        with patch.object(mission.time, "monotonic", clock.monotonic), \
                patch.object(mission.time, "sleep", clock.sleep), \
                patch.object(mission, "log"):
            return test.wait_for_the_handheld_phase()

    def test_the_hand_held_launch_fires_at_the_asked_phase_from_a_settled_hand(self):
        test, clock = self.held_at_phase([-30.0, -12.0, -4.0, -2.0, 1.0], [1.2])
        info = self.hold_for_phase(test, clock)
        self.assertEqual((info["phase_requested_deg"], info["phase_at_wait_deg"], info["phase_at_trigger_deg"]),
                         (0.0, -30.0, -2.0))                        # 4 deg short is not there yet, 2 is
        self.assertEqual((info["offset_at_trigger_deg"], info["passes_let_by"], info["waited_s"]), (1.2, 0, 0.1))   # two polls' wait
        self.assertEqual((test.sample.call_count, test.hand_offset_deg.call_count), (3, 1))   # only asked inside the window
        # near the wrap the shortest phase difference counts
        test, clock = self.held_at_phase([100.0, -179.5], [2.4], wanted=178.0)
        info = self.hold_for_phase(test, clock)
        self.assertEqual((info["phase_at_trigger_deg"], info["offset_at_trigger_deg"]), (-179.5, 2.4))

    def test_a_pass_of_the_phase_with_the_hand_off_its_hold_is_let_by(self):
        # the balloon at the phase, the hand 3.4 / 3.0 / 2.8 deg off its hold: not this orbit...
        test, clock = self.held_at_phase([-30.0, -1.0, 1.5, 2.0, 30.0, -1.0], [3.4, 3.0, 2.8, 1.4])
        info = self.hold_for_phase(test, clock)
        self.assertEqual((info["passes_let_by"], info["phase_at_trigger_deg"], info["offset_at_trigger_deg"]),
                         (1, -1.0, 1.4))                           # ...the next one, from the hold
        self.assertEqual((test.sample.call_count, test.hand_offset_deg.call_count), (5, 4))
        # a pass with no valid reading of the balloon is not a settled hand either
        test, clock = self.held_at_phase([-30.0, 0.0, 40.0, 0.0], [None, 0.8])
        info = self.hold_for_phase(test, clock)
        self.assertEqual((info["passes_let_by"], info["offset_at_trigger_deg"]), (1, 0.8))

    def test_a_balloon_lost_while_waiting_for_the_phase_is_not_launched_at(self):
        test, clock = self.held_at_phase([-30.0, 0.0], [1.0])
        test.ros_iface.tracker_state = 3
        with patch.object(mission.time, "monotonic", clock.monotonic), \
                patch.object(mission.time, "sleep", clock.sleep), patch.object(mission, "log"):
            with self.assertRaisesRegex(RuntimeError, "vision lock lost while waiting for the hand-held launch phase"):
                test.wait_for_the_handheld_phase()
            # lost at the first poll, given up LOST_LOCK_GRACE_S later (to a poll): the same grace
            # as the hand's wait
            self.assertAlmostEqual(clock.t - 1000.0, mission.LOST_LOCK_GRACE_S, delta=0.06)
            self.assertEqual(test.hand_offset_deg.call_count, 0)       # never asked whether the hand settled
            # a flicker shorter than the grace does not: the hold goes on to the phase
            clock.t = 1000.0
            test, clock = self.held_at_phase([40.0, -60.0, 0.0], [1.0])
            flicker = itertools.count()

            def state_flips():
                test.ros_iface.tracker_state = 3 if next(flicker) < 5 else 2     # 0.25 s lost, then back
            test.sample = Mock(side_effect=state_flips)
            info = test.wait_for_the_handheld_phase()
            self.assertEqual(info["phase_at_trigger_deg"], 0.0)
            self.assertEqual(info["passes_let_by"], 0)

    def test_the_phase_wait_lets_each_pass_by_once_and_tolerates_a_second_flicker(self):
        # three passes of the phase, the hand off its hold each time: counted once per pass
        phases = [-30.0, -1.0, 1.0, 1.0, 40.0, -1.0, 1.0, 1.0, 40.0, -1.0, 1.0, 1.0, 40.0, -1.0]
        test, clock = self.held_at_phase(phases, [3.4] * 9 + [1.2])
        info = self.hold_for_phase(test, clock)
        self.assertEqual(info["passes_let_by"], 3)
        self.assertEqual(info["phase_at_trigger_deg"], -1.0)
        # the lock flickers twice, each shorter than the grace: the hold goes on to the phase
        test, clock = self.held_at_phase([40.0, -60.0, 0.0], [1.0])
        flicker = itertools.count()

        def state_flips():
            test.ros_iface.tracker_state = 3 if (next(flicker) % 40) < 5 else 2
        test.sample = Mock(side_effect=state_flips)
        info = self.hold_for_phase(test, clock)
        self.assertEqual(info["phase_at_trigger_deg"], 0.0)

    def test_the_hand_held_phase_must_arrive(self):
        test, clock = self.held_at_phase([-40.0], [1.0])
        orbit_s = 2 * math.pi * 10.0 / 6.0
        with self.assertRaisesRegex(RuntimeError, "did not come to the hand-held launch phase 0 deg"):
            self.hold_for_phase(test, clock)
        self.assertAlmostEqual(clock.t - 1000.0, 2 * orbit_s + 10.0, delta=0.06)   # one orbit to let by, one to fire in
        self.assertEqual(test.hand_offset_deg.call_count, 0)           # never inside the window

    def test_the_hand_held_launch_waits_for_the_phase_only_when_asked_and_still_only_held(self):
        class AfterTheReturn(BaseException):      # run() reports exceptions of the return as RTH FAIL
            pass

        class Interface:
            tracker_state = 2
            mission_event = None

            @property
            def control_sequence(self):                       # read right after the waits
                raise AfterTheReturn()

        def waits(launcher, **options):
            test = self.make_mission()
            test.launcher, test.ros_iface = launcher, Interface()
            test.client = SimpleNamespace(getMultirotorState=Mock(return_value=SimpleNamespace(timestamp=0)))
            test.args = SimpleNamespace(**options)
            test.hand_trigger = {}
            order, stages = [], []
            for name, info in (("wait_for_the_hand", {}), ("wait_for_the_handheld_phase", {"phase_at_trigger_deg": 1.0})):

                def waiting(name=name, info=info):
                    order.append(name)
                    stages.append(test.stage)                # what the supervision believes meanwhile
                    if name == "wait_for_the_hand":
                        test.hand_trigger["waited_s"] = 0.5
                    return info
                setattr(test, name, Mock(side_effect=waiting))
            with self.assertRaises(AfterTheReturn):
                test.run_intercept(trigger_mission=True)
            return order, stages, test.hand_trigger

        held = SimpleNamespace(handheld=self.held())
        # the phase hold follows the hand's wait (in that order), craft still held, and goes
        # into the launch record next to the hand's own
        self.assertEqual(waits(held, handheld_phase=-120.0),
                         (["wait_for_the_hand", "wait_for_the_handheld_phase"], ["track", "track"],
                          {"waited_s": 0.5, "phase": {"phase_at_trigger_deg": 1.0}}))
        self.assertEqual(waits(held, handheld_phase=None), (["wait_for_the_hand"], ["track"], {"waited_s": 0.5}))
        self.assertEqual(waits(held), (["wait_for_the_hand"], ["track"], {"waited_s": 0.5}))   # not asked
        self.assertEqual(waits(SimpleNamespace(handheld=None), handheld_phase=0.0), ([], [], {}))
        self.assertEqual(waits(None, handheld_phase=0.0), ([], [], {}))

    def test_handheld_phase_option_is_refused_before_takeoff_unless_it_applies(self):
        here = Path(mission.__file__).resolve()
        base = ["--binary", str(here), "--eeprom", str(here)]          # only parsed, nothing is run
        hand = ["--launcher", "--handheld-launcher", "--balloon-motion", "orbit"]
        args = mission.parse_arguments([*base, *hand, "--handheld-phase", "-120"])
        self.assertEqual(args.handheld_phase, -120.0)
        self.assertIsNone(mission.parse_arguments([*base, *hand]).handheld_phase)
        for refused in ([*hand, "--handheld-phase", "nan"],                 # not a finite angle...
                        [*hand, "--handheld-phase", "inf"],                 # ...while everything else applies
                        ["--launcher", "--handheld-phase", "0"],            # an auto-aiming launcher
                        ["--handheld-phase", "0"],                          # no launcher at all
                        [*hand, "--interactive", "--handheld-phase", "0"],  # a pilot's own MISSION
                        ["--launcher", "--handheld-launcher", "--handheld-phase", "0"],   # a hovering balloon
                        ["--launcher", "--balloon-motion", "orbit", "--handheld-phase", "0"],   # an auto-aiming launcher
                        [*hand, "--balloon-script", "", "--handheld-phase", "0"]):      # an external one
            with self.subTest(refused=refused), contextlib.redirect_stderr(io.StringIO()), \
                    self.assertRaises(SystemExit) as error:
                mission.parse_arguments([*base, *refused])
            self.assertEqual(error.exception.code, 2)

if __name__ == "__main__":
    unittest.main()
