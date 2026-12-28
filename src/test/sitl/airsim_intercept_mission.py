#!/usr/bin/env python3
"""Closed-loop balloon interception mission: SITL + apm_bridge + tracker + interceptor.

Orchestrates the full engagement against a running Cosys-AirSim environment:

  1. fresh SITL (provisioned: GPS virtual, aux table, GPS-Rescue RTH)
  2. apm_bridge custom_link relay (AirSim 5764 <-> bridge <-> SITL 5763)
  3. airsim_tracker (YOLO+nanotrack) + drone_interceptor (relative IMM-UKF)
  4. balloon flies to the standoff point (packaged profile: 80 m out, 50 m up; separate script)
  5. ground yaw alignment toward the balloon, ARM (props spin up; the bridge
     auto-publishes tracker_trigger ON on the arm edge)
  6. wait for visual lock -> tracker_trigger MISSION
  7. interceptor flies the engagement; success = ground-truth closest approach
  8. one-key RTH: mode dial sixth detent -> GPS Rescue home + land + disarm
     (the disarm edge auto-publishes tracker_trigger OFF)

Interactive mode (--interactive) hands the phase-5..8 pilot decisions to a
human on a physical radio bridged by sitl_joystick.py: ch7/AUX3 arms (props
spin up), a >=0.5 s ch8/AUX4 pulse starts MISSION once vision is locked (a
second pulse stops it - the bridge's native RC trigger path owns start/stop
and links MISSION entry/exit to OFFBOARD on the FC), and turning the ch5/AUX1
6-pos dial to its sixth detent requests GPS-Rescue RTH at any moment (the
firmware strips host authority the instant that switch is active).  The
script still provisions everything, launches the joystick bridge (unless one
is already streaming on UDP 9004), verifies the arm-edge tracker ON trigger,
and supervises every engaged mission
with the same safety watchdogs as the automated run.

Run under the ROS 2 environment (see airsim_control_test.py for the SITL
mechanics this builds on):

    source /opt/ros/jazzy/setup.bash
    source <fpv_ws>/install/setup.bash
    /usr/bin/python3 airsim_intercept_mission.py --binary <SITL.elf> \
        --balloon-script airsim_balloon_target.py

    /usr/bin/python3 airsim_intercept_mission.py --binary <SITL.elf> \
        --interactive --joystick-device /dev/input/js0
"""

import argparse
import contextlib
import hashlib
import json
import math
import os
import re
import shutil
import signal
import shlex
import socket
import struct
import subprocess
import sys
import threading
import time
from pathlib import Path
import yaml
import numpy as np
from msgpackrpc.error import TimeoutError as RpcTimeoutError, TransportError

sys.path.insert(0, str(Path(__file__).resolve().parent))
import airsim_control_test as control  # noqa: E402  (MspClient, RcStream, provision, ...)
import sitl_joystick as joystick  # noqa: E402
from airsim_rescue_profile import SIM_RESCUE_CONFIG, ReturnFlightMetrics  # noqa: E402
from airsim_launcher import AirsimLauncher, HandHeldLaunch, quaternion_rpy, rotate  # noqa: E402
from airsim_balloon_target import park_target, validate_motion  # noqa: E402

# Must precede the rclpy import: rmw can latch ROS_DOMAIN_ID when the library
# loads, so setting it later would leave the orchestrator on a different domain
# than the bridge/tracker/interceptor it launches.
ROS_DOMAIN = os.environ.get("ROS_DOMAIN_ID", "78")
os.environ["ROS_DOMAIN_ID"] = ROS_DOMAIN

import cosysairsim as airsim  # noqa: E402
import rclpy  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.qos import qos_profile_sensor_data  # noqa: E402
from quadrotor_msgs.msg import ControlCommand  # noqa: E402
from geometry_msgs.msg import TwistStamped  # noqa: E402
from sensor_msgs.msg import Imu  # noqa: E402
from std_msgs.msg import Bool, Header, Int8  # noqa: E402
from vision_msgs.msg import Detection2D  # noqa: E402
from mavros_msgs.msg import RCIn  # noqa: E402

VEHICLE = "Copter"
TARGET = "TargetDrone"
LINK_WAIT = 30.0
TRACK_LOCK_WAIT = 45.0
# A tracker reading older than this is a tracker that has stopped (its LOS lags 35-165 ms in flight).
TRACKER_LOS_MAX_AGE_S = 1.0
# Hand-held launcher, scripted trigger: the pilot fires when the balloon sits where they hold it,
# not at any phase of the hand's wander. Both real launches (2026-12-11) were within half a degree
# of their launch position over the 3 s before MISSION.
HAND_TRIGGER_TOLERANCE_DEG = 2.0       # from where the hand is asked to keep the balloon, plus
HAND_TRIGGER_TREMOR_SHARE = 0.25       # a quarter of the tremor (deg per deg/s)
HAND_TRIGGER_DWELL_S = 0.5
HAND_TRIGGER_WAIT_S = 20.0
LOST_LOCK_GRACE_S = 2.0                # as long as the engagement gives a lost target
NO_RETURN_WAIT_S = 20.0                 # --no-return: at least this long for the craft to come down...
NO_RETURN_DESCENT_M_S = 4.0             # ...and height / this + 10 s when the craft ends higher
NO_RETURN_REST_M_S = 0.4                # ...and this still for a second counts as down
MISSION_WAIT = 100.0
RTH_WAIT = 240.0
# A return has landed when the craft comes to rest on a surface this close to home, horizontally
# (the home altitude is the launch origin's: for a launcher-mounted start that is about 2 m above
# the ground beside it, where the rescue often sets down).
RTH_LANDING_RADIUS_M = 2.0
RTH_LANDING_HEIGHT_M = (-3.5, 1.0)   # ... and 3.5 m below at most, 1 m above at most, the home
                                     # altitude (`height` = home altitude minus craft altitude)
RTH_SETTLE_SAMPLES = 6               # polls after the disarm edge: a landed craft stays, a dropped one falls
# No multirotor here flies this fast: the simulator's state has blown up. A tumbling craft hit the
# ground at 27 m/s, the collision response gave it 367 m/s and then 1e8 m/s (2026-12-07), and the
# return was "supervised" for minutes. The return ends at once with that reason instead.
DIVERGED_SPEED_M_S = 100.0
HIT_DISTANCE = 1.0  # m, common-world ground-truth intercept threshold
ARM_TRIGGER_WAIT = 60.0

# RC switch thresholds on the bridge-mirrored channels (us): above the lower
# bound of every aux band used here; the dial's GPS-Rescue detent is 2000.
RC_SWITCH_HIGH_US = 1700
RC_DIAL_RTH_US = 1900

INTERACTIVE_CONTROLS = (
    "interactive mode - pilot controls via sitl_joystick.py:",
    "  ch7 AUX3  ARM switch      high = arm / props up (momentary button: pass",
    "                            --joystick-args \"--arm-mode latch\" to toggle per press)",
    "  ch8 AUX4  trigger button  hold >=0.5 s: start MISSION when vision locks /",
    "                            dismiss a running MISSION (vision keeps running)",
    "  ch5 AUX1  6-pos dial      detent 6 = one-key GPS-Rescue RTH, anytime",
    "  sticks                    manual flight while no MISSION is engaged",
    "  OFFBOARD engages at MISSION and releases when it ends (bridge linkage)",
)


# The simulator's camera: the image the simulator delivers (airsim_settings.json, checked against
# --img-w/--img-h) at the horizontal FOV --hfov (applied with simSetCameraFov on launcher runs).
# Also what both nodes must assume for these flights: drone_interceptor's yaml carries the REAL
# camera's intrinsics (the bridge's simulator profile already carries these values).
SIM_IMAGE_PX = (1536, 960)
SIM_HFOV_DEG = 72.0
# What describes the SIMULATOR rather than the vehicle. apply_interceptor_profile writes it on top
# of the yaml's tuning, and nothing else (user decision 2026-12-14: the mission script does not
# tune the nodes - drone_interceptor's parameters come from config/relative_imm_ukf_params.yaml
# and apm_bridge's from parameters/sitl_parameters.yaml; a per-run change goes through --param).
# The simulator balloon's effective visual width (m), the IMM-UKF's range scale (imm_ukf backend):
# the yaml's w_guess is the real target's (0.8 m) and must not reach a simulator flight. The width
# prior is FROZEN at it: the monocular w_est converged 0.56..0.81 run to run (3x r_est scale
# error), which mistimed every range-keyed gate; 1.3 m = bbox width x range / focal measured on a
# recording (1.26-1.48 m over 6-70 m). The leso backend uses no width (2026-12-21: its range is
# the ownship closing speed over the box's optical expansion) and is not written one.
SIM_TARGET_WIDTH_M = 1.3
# [LESO backend] Aim this far BELOW the bbox centre (m): the detector locks the balloon's envelope,
# whose centre sits above the pawn origin the mission scores. Measured mean vertical miss at the
# closest approach: aim 0.675 -> 0.39 m low (v2), 0.27 -> 0.20 low (v3), 0.20 -> 0.14 low (A).
# The yaml's 0.1 m is the real target's.
SIM_AIM_DROP_M = 0.20
# [LESO backend] Full-rate LESO diagnostics stream, read by the offline recorder
# (drone_interceptor tools/airsim_diag/recorder.py). The vehicle's yaml does not publish it.
SIM_LESO_DEBUG_TOPIC = "/fpv/leso/debug"
# (m/s^2)/(m/s)^2: the simulator plant's aerodynamic drag along the craft's up axis, per unit mass.
# The node's thrust command adds coeff x v_up x |v_up| (controller.axis_drag_coeff), so that the
# acceleration its laws ask for is delivered up to the plant's full thrust. The plant's own value
# (cosys-airsim MultiRotorPhysicsBody::dragFactorUnit: the body's 0.065 x 0.065 m top and bottom
# faces plus four rotor discs of pi x 0.1778^2 / 4 each, counted four times over by the simulator's
# rotor drag factor, times the drag factor 1.3/4 / 2, times the air density 1.225, on the 2.0 kg
# vehicle). The yaml's coefficient is the real machine's, from its geometry with the same model.
SIM_AXIS_DRAG_COEFF = 0.0396
# The node's image brake is the yaml's controller.visual_speed_slope, a camera- and target-
# independent form (closing speed the cap allows per metre of range): the node turns it into a
# per-pixel gain with the focal length and target width actually flown. The yaml's value is the
# simulator brake, 2000 px*m/s on this camera for this balloon; the unit test pins that relation.


def apply_interceptor_profile(params, args, overrides=()):
    """The simulator's sensors and environment on top of the yaml's tuning - nothing else.

    drone_interceptor's parameters come from config/relative_imm_ukf_params.yaml (the vehicle's
    profile). The mission does not tune the node (user decision 2026-12-14; until then it wrote
    the leso.* block, the gimbal window, the heading-rate limit, the speed caps and more from
    here, which is how the simulator came to fly a different gimbal loop from the vehicle). It
    writes only what describes the simulator:
      - camera: the image the simulator delivers (--img-w/--img-h/--hfov). The yaml's intrinsics
        would take precedence over fov_deg, so they are dropped.
      - imu_bias: zeros (the simulator's IMU is bias-free; the yaml's is the vehicle's calibration).
      - controller.v_des: --guidance-speed.
      - controller.axis_drag_coeff: the simulator plant's thrust-axis drag (SIM_AXIS_DRAG_COEFF).
      - estimation.w_guess / freeze_width (imm_ukf backend only): the simulator balloon's visual
        width (the yaml's is the real target's). The leso backend uses no width and keeps the yaml's.
      - leso backend (the yaml's guidance.backend): leso.aim_drop_m and the diagnostics topic.
      - the airborne handover's standing start (controller.standing_start), leso backend only.
    `overrides` are the keys the user set with --param; those always win.

    云台俯仰参数域为相机相对机身的 ROS FLU 俯仰 (X 轴向 +Z 旋转为负, 向上 = -90°, 过天顶连续):
    AIM 期望 = -90+pitch_aim, MISSION 窗口 = [-90+pitch_mission_min, -90+pitch_mission_max],
    桥把窗口经安装换算到关节域 - 都在 apm_bridge 的 yaml 里, 任务脚本不再写。
    """
    def put(section, key, value):
        """Write a simulator value unless the user set this key with --param."""
        if f"{section}.{key}" not in overrides:
            params.setdefault(section, {})[key] = value

    # The yaml is the REAL machine's profile (2026-12-07): what describes the vehicle must not
    # reach the simulator, but its tuning does - the simulator flies the vehicle's parameters.
    if "imu_bias" not in overrides:
        params["imu_bias"] = [0.0, 0.0, 0.0]
    # (three literal put() calls rather than a loop over the keys: drone_interceptor's
    # test/leso_params_consistency_test.py reads every parameter write from this function's source
    # and can only follow literal keys)
    put("camera", "width_px", int(getattr(args, "img_w", SIM_IMAGE_PX[0])))
    put("camera", "height_px", int(getattr(args, "img_h", SIM_IMAGE_PX[1])))
    put("camera", "fov_deg", float(getattr(args, "hfov", SIM_HFOV_DEG)))
    if "camera.intrinsics" not in overrides:
        params.setdefault("camera", {}).pop("intrinsics", None)
    put("controller", "v_des", args.guidance_speed)
    put("controller", "axis_drag_coeff", SIM_AXIS_DRAG_COEFF)
    # for the backend the node will run (the yaml's, unless --param changed it)
    leso_run = params.get("guidance", {}).get("backend") == "leso"
    if not leso_run:
        # The IMM-UKF's monocular range scale is the simulator balloon's width. The leso backend
        # uses no width: its range is the ownship closing speed over the box's optical expansion,
        # so the width prior is left as the yaml's (unread by that backend).
        put("estimation", "freeze_width", True)
        put("estimation", "w_guess", SIM_TARGET_WIDTH_M)

    if leso_run:
        put("leso", "debug_topic", SIM_LESO_DEBUG_TOPIC)
        put("leso", "aim_drop_m", SIM_AIM_DROP_M)

    # A hover handover (--no-launcher, scripted) is a standing start: the craft is at rest when
    # the mission triggers, as one on its launcher is. Not in an interactive session, where the
    # pilot may pulse MISSION at any speed. The node's from-rest lateral laws then apply - the
    # quarantine law (controller.ground_launch_pn) and the observer's two azimuth floors - without
    # the launch boost (it is already flying). A target crossing while the craft has yet to build
    # speed is a ground launch's first seconds without its tray: with the airborne law a 5 m/s
    # orbit engaged at its far point was passed 0.8-0.9 m to the side, every time (2026-12-07,
    # interleaved: 3 of 3 on the standing-start law at 0.24 m or less to the side).
    # ...with the leso backend only: the from-rest laws are the observer's, and without them the
    # node would not call it a standing start.
    if (not getattr(args, "launcher", False) and not getattr(args, "interactive", False)
            and leso_run):
        put("controller", "standing_start", True)
    return params


def prepare_interceptor_profile(profile, destination, args, param_items):
    """The interceptor node's profile for this flight, written to `destination`: its yaml's
    parameters with the explicit --param overrides first and the simulator's values on top
    (apply_interceptor_profile; they skip every key the user set). Returns the overrides.
    The order matters: the node refuses a parameter of another type than the yaml declares (so
    the overrides read the yaml's types), and the simulator's leso values must follow the backend
    the node will run (the yaml's, unless --param moved it)."""
    params = profile["interceptor_node_relative_imm_ukf"]["ros__parameters"]
    overrides = apply_param_overrides(params, param_items)
    apply_interceptor_profile(params, args, overrides)
    destination.write_text(yaml.safe_dump(profile))
    return overrides


def prepare_bridge_profile(source, destination, args):
    """The bridge's profile for this flight, written to `destination`: parameters/sitl_parameters.yaml
    plus the simulator's camera (apply_bridge_profile) - nothing else, the bridge's tuning is the
    yaml's. Returns the launch arguments that pass the file and, if given, --pitch_aim."""
    profile = yaml.safe_load(source.read_text())
    apply_bridge_profile(profile, args)
    destination.write_text(yaml.safe_dump(profile))
    return [f"parameters:={destination}",
            *([f"pitch_aim:={args.pitch_aim}"] if args.pitch_aim is not None else [])]


def apply_param_overrides(params, items):
    """--param k=v overrides, applied BEFORE the simulator's values, which skip every key set
    here (dotted keys). The value is inferred: true/false -> bool; a number -> the type the key already has in the profile (the
    node refuses a parameter of another type); an array parameter (imu_bias, camera.intrinsics)
    -> a list of numbers written [a, b, c]; anything else -> the raw text. {dotted key: value}."""
    overrides = {}
    for item in items:
        key, _, raw = item.partition("=")
        key, raw = key.strip(), raw.strip()
        if not key or "=" not in item:
            raise RuntimeError(f"--param expects key=value, got {item!r}")
        node = params
        parts = key.split(".")
        for part in parts[:-1]:
            node = node.setdefault(part, {})
        existing = node.get(parts[-1])
        if raw.startswith("[") or isinstance(existing, list):
            # an array parameter: the node declares a list of numbers and refuses a string
            try:
                value = yaml.safe_load(raw)
            except yaml.YAMLError:
                value = None
            if not (isinstance(value, list) and all(
                    isinstance(entry, (int, float)) and not isinstance(entry, bool) for entry in value)):
                raise RuntimeError(f"--param {key} expects a list of numbers, e.g. [0.1, 0, 0], got {raw!r}")
        elif raw.lower() in ("true", "false"):
            value = raw.lower() == "true"
        elif isinstance(existing, float):
            try:
                value = float(raw)
            except ValueError:
                value = raw
        elif isinstance(existing, int) and not isinstance(existing, bool):
            try:
                value = int(raw)
            except ValueError:
                try:
                    value = float(raw)
                except ValueError:
                    value = raw
        else:
            try:
                value = int(raw)
            except ValueError:
                try:
                    value = float(raw)
                except ValueError:
                    value = raw
        node[parts[-1]] = value
        overrides[key] = value
    return overrides


BRIDGE_PARAMETERS = "install/apm_bridge/share/apm_bridge/parameters/sitl_parameters.yaml"


def bridge_parameters_path(ros_ws):
    return ros_ws / BRIDGE_PARAMETERS


def bridge_gimbal_pitch_aim(ros_ws):
    """gimbal.pitch_aim (deg) of the bridge profile the flight will run, None if it cannot be read.
    The virtual launcher is laid out for this AIM line (90 - pitch_aim above the nose)."""
    try:
        profile = yaml.safe_load(bridge_parameters_path(Path(ros_ws).expanduser()).read_text())
        return float(profile["custom_link_bridge"]["ros__parameters"]["gimbal"]["pitch_aim"])
    except (OSError, KeyError, TypeError, ValueError, yaml.YAMLError):
        return None


def apply_bridge_profile(profile, args):
    """apm_bridge's parameters come from parameters/sitl_parameters.yaml - the vehicle's gimbal
    included: upright C20S mount, encoder travel, AIM, MISSION window (converted to the joint
    domain through the mount) and the tracking loop. The mission does not tune the bridge
    (user decision 2026-12-14; until then its launcher profile wrote the AIM and window numbers
    and a tracking loop of its own: 140 deg/s and no rate feedforward against the vehicle's
    600 deg/s and 1.0). It writes only the simulator's camera, the same --img-w/--img-h/--hfov
    the interceptor node gets: the MISSION gimbal loop derives the target line of sight from box
    pixels and needs the intrinsics of the image the simulator delivers.
    """
    params = profile["custom_link_bridge"]["ros__parameters"]
    for key, value in (("width_px", int(getattr(args, "img_w", SIM_IMAGE_PX[0]))),
                       ("height_px", int(getattr(args, "img_h", SIM_IMAGE_PX[1]))),
                       ("fov_deg", float(getattr(args, "hfov", SIM_HFOV_DEG)))):
        params.setdefault("camera", {})[key] = value
    params.setdefault("camera", {}).pop("intrinsics", None)   # would take precedence over fov_deg
    return profile


SITL_CONFIG_BASE = (
    "profile 0",
    "set simplified_pids_mode = OFF",
    "set p_roll = 37",
    "set i_roll = 62",
    "set d_roll = 22",
    "set f_roll = 95",
    "set p_pitch = 32",
    "set i_pitch = 57",
    "set d_pitch = 22",
    "set f_pitch = 84",
    "set p_yaw = 10",
    "set i_yaw = 0",
    "set d_yaw = 0",
    "set f_yaw = 8",
    "feature GPS",
    "set gps_provider = VIRTUAL",
    "set trust_mag = ON",
    "set imu_dcm_kp = 2500",
    "set small_angle = 45",
    "set pwr_on_arm_grace = 5",
    "set failsafe_procedure = AUTO-LAND",
    # ALT HOLD / flight-plan feedforward for the simulated 2 kg / 4 x 22.76 N airframe: 1211
    # on the altitude-hold scale (1050..2000 us -> collective 0..1) is the hover collective
    # 0.1695. The firmware default 1275 feeds 1.29 g and leaves the altitude loop trimming
    # 0.29 g (see the SITL README and AirLibUnitTests/BetaFlightParamsTest.hpp).
    "set ap_hover_throttle = 1211",
    "set custom_link_motors_stream = ON",
    "set airmode_start_throttle_percent = 15",
    "set mag_declination = 20",
    "set debug_mode = CUSTOM_LINK",  # uplink frame counters (MSP_DEBUG) for feeder-stall diagnosis
    *SIM_RESCUE_CONFIG,
    *joystick.CLI_CONFIG_LINES,
    "aux 7 56 5 1700 2100 0 0",  # flight-plan box on AUX6 (rescue plan executor)
)


def rescue_controller(modes):
    """Either the legacy GPS-Rescue box or the synthesized rescue flight plan."""
    if 46 in modes:
        return "legacy-gps-rescue"
    if {56, 3, 11} <= set(modes):
        return "flight-plan-rescue"
    return None


def tracker_launch_args(conf=None):
    """The tracker's launch arguments: the debug image on, the prediction off - and with
    --tracker-conf a lower YOLO confidence threshold for this flight (a balloon the detector keeps
    losing: small, or seen against trees; its score at 70 m is about 0.55 even on open sky).
    Without it the tracker's own default (0.4) stands, as in every flight before 2026-12-18."""
    args = ["show_video:=True", "publish_prediction:=False"]
    if conf is not None:
        # positional decimals: launch_ros reads the argument with yaml.safe_load, and "1e-05" is a
        # string to it - the tracker then dies on a parameter of the wrong type
        args.append(f"yolo_conf_threshold:={conf:.6f}".rstrip("0"))
    return args


def mission_passed(phases, error):
    # "skipped": --no-return, a control-tuning flight in the simulator whose return was not flown
    return (error is None and phases.get("intercept", {}).get("outcome") == "hit"
            and phases.get("rth", {}).get("outcome") in ("returned", "skipped"))


def landed_at_home(distance, height, velocity):
    """The return's landing condition at the disarm edge: at rest within RTH_LANDING_RADIUS_M of
    home horizontally, at an altitude a landed craft can have (a launcher's mounted home is
    above the ground it sets down on)."""
    return (distance <= RTH_LANDING_RADIUS_M
            and RTH_LANDING_HEIGHT_M[0] <= height <= RTH_LANDING_HEIGHT_M[1]
            and velocity < 0.3)


# The handover may fire this far from the orbit phase asked for (the balloon moves 14 deg/s at
# 20 m / 5 m/s, the supervision polls at 10 Hz).
HANDOVER_PHASE_TOLERANCE_DEG = 3.0
# Facing the balloon before the handover, on the yaw stick: the bearing error that counts as
# faced, the stick per degree of error and per deg/s of the balloon's bearing rate, the stick's cap,
# how long the stick is trusted before the heading it turned is checked, and how long to keep
# trying before the handover fires with the craft as it is. (AirSim, Betaflight's default yaw
# rates: about 0.3-0.4 deg/s of yaw per us of stick.)
HOVER_FACING_TOLERANCE_DEG = 3.0        # the handover may fire with the balloon this far off
HOVER_FACING_DEADBAND_DEG = 0.5         # inside this the stick is centred
HOVER_YAW_US_PER_DEG = 8.0
HOVER_YAW_US_PER_DEG_S = 3.5
HOVER_YAW_US_MAX = 60.0
HOVER_YAW_SIGN_CHECK_S = 2.5
HOVER_FACING_TIMEOUT_S = 12.0


def orbit_phase_deg(pos, center):
    """Angle (deg, -180..180] of an orbiting balloon about its orbit's centre in the horizontal
    plane, from north toward east - the angle of its orbit_reference."""
    return math.degrees(math.atan2(pos[1] - center[1], pos[0] - center[0]))


def phase_error_deg(phase, wanted):
    """Signed shortest angular difference (deg) of two orbit phases."""
    return (phase - wanted + 180.0) % 360.0 - 180.0


def interactive_passed(phases, error):
    """Interactive session: clean end, every launched mission a hit (a pilot
    RTH abort or DISMISS pulse is a deliberate end, not a miss), RTH once used
    must return."""
    if error is not None:
        return False
    missions = phases.get("interactive_missions", [])
    if any(m.get("outcome") not in ("hit", "user_rth", "dismissed") for m in missions):
        return False
    rth = phases.get("rth")
    return rth is None or rth.get("outcome") in ("returned", "not-launched-home")


def parse_truth_snaps(values):
    """[(t, roll, pitch, yaw)] in seconds and degrees, sorted, from --truth-snap items."""
    snaps = []
    for item in values or ():
        parts = item.split(":")
        if len(parts) != 4:
            raise ValueError(f"--truth-snap expects T:ROLL:PITCH:YAW, got {item!r}")
        try:
            t, roll, pitch, yaw = (float(v) for v in parts)
        except ValueError as exc:
            raise ValueError(f"--truth-snap expects numbers, got {item!r}") from exc
        if t < 0 or not all(math.isfinite(v) for v in (t, roll, pitch, yaw)):
            raise ValueError(f"--truth-snap expects finite values and T >= 0, got {item!r}")
        snaps.append((t, roll, pitch, yaw))
    return sorted(snaps)


def parse_twist_freezes(values):
    """[(t, ms, attitude)] in seconds and milliseconds, sorted, from --twist-freeze items."""
    freezes = []
    for item in values or ():
        parts = item.split(":")
        if len(parts) not in (2, 3) or (len(parts) == 3 and parts[2] != "attitude"):
            raise ValueError(f"--twist-freeze expects T:MS[:attitude], got {item!r}")
        try:
            t, ms = (float(v) for v in parts[:2])
        except ValueError as exc:
            raise ValueError(f"--twist-freeze expects numbers, got {item!r}") from exc
        if t < 0 or ms <= 0 or not all(math.isfinite(v) for v in (t, ms)):
            raise ValueError(f"--twist-freeze expects finite values, T >= 0 and MS > 0, got {item!r}")
        freezes.append((t, ms, len(parts) == 3))
    return sorted(freezes)


def dump_attitude_trace(client, workdir, tag=""):
    """DIAGNOSTIC: the simulator plugin's trace of the attitude-continuity link (test builds)
    to <workdir>/attitude_trace<tag>.csv. Nothing happens without the console command."""
    try:
        client.simRunConsoleCommand(f"airsim.AttitudeDump.{VEHICLE} {workdir}/attitude_trace{tag}.csv")
        return True
    except Exception as exc:  # noqa: BLE001
        log(f"attitude trace{tag} not written: {exc}")
        return False


def log(message):
    print(f"[mission {time.strftime('%H:%M:%S')}] {message}", flush=True)


def fmt_or(value, spec=".2f", placeholder="n/a"):
    """Format possibly-None telemetry (e.g. visual distance without a static
    target calibration) without killing the supervisor with a TypeError."""
    return format(value, spec) if value is not None else placeholder


def camera_target_error_degrees(camera_flu_to_enu, relative_ned):
    forward_enu = rotate(airsim.Quaternionr(*camera_flu_to_enu), (1, 0, 0))
    forward_ned = (forward_enu[1], forward_enu[0], -forward_enu[2])
    length = math.hypot(*relative_ned) * math.hypot(*forward_ned)
    if not math.isfinite(length) or length <= 1e-6:
        raise RuntimeError("invalid camera boresight or target displacement")
    return math.degrees(math.acos(max(-1, min(1, sum(
        a*b for a, b in zip(forward_ned, relative_ned)) / length))))


def connect_airsim(host, port, timeout):
    deadline = time.monotonic() + timeout
    last_error = None
    while time.monotonic() < deadline:
        client = airsim.MultirotorClient(ip=host, port=port, timeout_value=5)
        try:
            with socket.create_connection((host, port), timeout=1):
                pass
            if not client.ping():
                raise ConnectionError("AirSim RPC ping returned false")
            missing = {VEHICLE, TARGET} - set(client.listVehicles())
            if missing:
                raise RuntimeError(f"AirSim missing required vehicles: {sorted(missing)}")
        except (OSError, TransportError, RpcTimeoutError) as exc:
            client.client.close()
            last_error = exc
            log(f"waiting for AirSim RPC {host}:{port}: {exc}")
            time.sleep(.5)
        except Exception:
            client.client.close()
            raise
        else:
            return client
    raise RuntimeError(f"AirSim RPC {host}:{port} not ready after {timeout:.0f}s; "
                       f"ensure UE game/Play and its RPC server are running: {last_error}") from last_error


class RosInterface(Node):
    def __init__(self):
        super().__init__("intercept_mission")
        self.tracker_state = -1
        self.mission_state = None
        self.imu_count = 0
        self.gimbal_quat = None
        self.gimbal_stamp = 0.0
        self.imu_quat = None
        self.imu_acceleration = None
        self.target_los = None
        self.target_bbox = None
        self.control_sequence = 0
        self.trigger_control_sequence = 0
        self.control_seen = {}            # control sequence -> monotonic arrival time (launch hold)
        self.trigger_started_at = None
        self.mission_event = None
        self.mission_active_since = 0.0
        self.create_subscription(ControlCommand, "/fpv/control_command", self.control_received, 10)
        self.create_subscription(TwistStamped, "/fpv/target_los",
                                 lambda m: setattr(self, "target_los", m), 10)
        self.create_subscription(Detection2D, "/fpv/target_bbox",
                                 lambda m: setattr(self, "target_bbox", m), 10)
        self.create_subscription(Int8, "/fpv/tracker_state",
                                 lambda m: setattr(self, "tracker_state", m.data), 10)
        self.create_subscription(Bool, "/fpv/mission_state",
                                 self.record_mission_state, 10)
        self.triggers = []
        self.create_subscription(Header, "/fpv/tracker_trigger", self.record_trigger, 10)
        self.create_subscription(Imu, "/mavros/imu/data",
                                 lambda m: (setattr(self, "imu_count", self.imu_count + 1),
                                            setattr(self, "imu_quat", (m.orientation.x, m.orientation.y,
                                                                       m.orientation.z, m.orientation.w)),
                                            setattr(self, "imu_acceleration", (m.linear_acceleration.x,
                                                                                m.linear_acceleration.y,
                                                                                m.linear_acceleration.z))),
                                 qos_profile_sensor_data)
        self.create_subscription(
            Imu, "/fpv/gimbal",
            lambda m: (setattr(self, "gimbal_quat", (m.orientation.x, m.orientation.y,
                                                     m.orientation.z, m.orientation.w)),
                       setattr(self, "gimbal_stamp", time.monotonic())), 10)
        # The bridge mirrors the FC's 16 RC channels (100 Hz) from the custom
        # link medium frames; interactive mode watches the pilot's switches here.
        self.rc_in = None
        self.rc_in_stamp = 0.0
        self.create_subscription(RCIn, "/mavros/rc/in",
                                 self.record_rc,
                                 qos_profile_sensor_data)

    def control_received(self, message):
        if message.armed and message.control_mode == ControlCommand.BODY_RATES:
            self.control_sequence += 1
            self.control_seen[self.control_sequence] = time.monotonic()
            for seq in [s for s in self.control_seen if s < self.control_sequence - 50]:
                del self.control_seen[seq]

    def launch_hold_expired(self, control_before_launch, delay):
        """True once `delay` seconds have passed since the first control command after
        `control_before_launch` (at once when the delay is 0)."""
        if delay <= 0:
            return True
        first = self.control_seen.get(control_before_launch + 1)
        return first is None or time.monotonic() - first >= delay

    def record_trigger(self, message):
        received = time.monotonic()
        if message.frame_id == "MISSION":
            start = received if self.trigger_started_at is None else self.trigger_started_at
            self.mission_event = (start, self.trigger_control_sequence)
        self.triggers.append((received, message.frame_id))

    def record_mission_state(self, message):
        self.mission_state = message.data
        if message.data:
            self.mission_active_since = time.monotonic()

    def record_rc(self, message):
        received = time.monotonic()
        index = joystick.RC_CHANNEL_INDICES["trigger"]
        channels = list(message.channels)
        # Capture before the >0.5 s RC latch, not after MISSION is observed:
        # a control frame may already have arrived when supervision starts.
        was_high = self.rc_in is not None and len(self.rc_in) > index and self.rc_in[index] > 1900
        if len(channels) > index and channels[index] > 1900 and not was_high:
            self.trigger_control_sequence = self.control_sequence
            self.trigger_started_at = received
        self.rc_in, self.rc_in_stamp = channels, received

    def trigger_seen(self, frame_id, since=None):
        return any(f == frame_id and (since is None or t >= since)
                   for t, f in self.triggers)


class ManagedProcess:
    def __init__(self, name, argv, cwd=None, log_path=None, shell_env=None, new_session=True):
        self.name = name
        self.argv = argv
        self.cwd = cwd
        self.log_path = log_path
        self.shell_env = shell_env
        self.new_session = new_session
        self.process = None
        self.log_file = None

    def start(self):
        if self.log_path:
            self.log_file = open(self.log_path, "w")
            stream = self.log_file
        else:
            stream = subprocess.DEVNULL
        self.process = subprocess.Popen(
            self.argv, cwd=self.cwd, stdout=stream, stderr=subprocess.STDOUT,
            env={**os.environ, **(self.shell_env or {})},
            start_new_session=self.new_session)
        log(f"started {self.name} (pid {self.process.pid})")
        return self.process

    def wait_for_log(self, marker, timeout):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self.check_running()
            if self.log_path and self.log_path.exists():
                text = self.log_path.read_text(errors="replace")
                if "process has died" in text:
                    raise RuntimeError(f"{self.name} ROS node died; log={self.log_path}\n"
                                       + "\n".join(text.splitlines()[-12:]))
                if marker in text:
                    return text
            time.sleep(0.2)
        raise TimeoutError(f"{self.name} log never showed {marker!r} within {timeout:.0f}s")

    def check_running(self):
        if self.process is not None and self.process.poll() is not None:
            tail = ""
            if self.log_path and self.log_path.exists():
                tail = "\n" + "\n".join(self.log_path.read_text(errors="replace").splitlines()[-12:])
            raise RuntimeError(f"{self.name} exited early (code {self.process.returncode}); "
                               f"log={self.log_path}{tail}")

    def exited(self):
        """The exit code once the process has ended, else None. Unlike check_running() this
        never raises, so callers that can carry on without the process can ask first."""
        if self.process is not None and self.process.poll() is not None:
            return self.process.returncode
        return None

    def stop(self):
        if self.process is None:
            return
        if self.process.poll() is None and self.new_session:
            with contextlib.suppress(ProcessLookupError, PermissionError):
                os.killpg(self.process.pid, signal.SIGTERM)
            try:
                self.process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                with contextlib.suppress(ProcessLookupError, PermissionError):
                    os.killpg(self.process.pid, signal.SIGKILL)
                self.process.wait(timeout=5)
        elif self.process.poll() is None:
            self.process.terminate()
            try:
                self.process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait(timeout=5)
        if self.log_file:
            self.log_file.close()
        log(f"stopped {self.name}")


class InterceptMission:
    def __init__(self, args):
        self.args = args
        self.report = {"phases": {}, "passed": False}
        self.armed_once = False
        self.ros_iface = None
        self.spin_thread = None
        self.client = None
        self.msp = None
        self.msp_lock = threading.Lock()
        self.rc = None
        self.sitl = None
        self.processes = []
        self.balloon = None
        # Cleared by sample() once the engagement is over (rth/cleanup) and the balloon script
        # has exited: the return flight must not keep failing on the liveness check.
        self.balloon_required = True
        self.box_ids = []
        self.origin = None
        self.geo_origin = None
        self.min_distance = None
        self.min_visual_distance = None
        self.visual_target_pos = None
        self.trajectory = None
        self.trajectory_file = None
        self.workdir = None
        self.stage = "preflight"
        self.bridge = None
        self.max_tilt_deg = None  # physics.max_tilt_deg of the interceptor profile (start_ros)
        self.pitch_aim = None  # None = the bridge yaml's pitch_aim; set by the handover's AIM calibration
        self.airborne_timestamp = None
        self.launcher = None
        self.hard_collision = False
        self.world_ready = False
        self.external_rc = False  # interactive: a user bridge already streams UDP 9004
        self.hover_pwm = None
        self.link_diag = None      # throttled FC GPS-fix + custom-link uplink counters
        self.link_diag_stamp = 0.0

    # ---------------------------------------------------------------- helpers

    def msp_request(self, command):
        with self.msp_lock:
            return self.msp.request(command)

    def modes(self):
        payload = self.msp_request(101)
        modes, flags = control.decode_status(payload, self.box_ids)
        return sorted(modes), flags

    def gt(self, name=VEHICLE):
        k = self.client.simGetGroundTruthKinematics(vehicle_name=name)
        # Kinematics/vehicle APIs use each vehicle's own spawn origin.
        # Object poses use the common world NED origin for inter-vehicle distance.
        p, v = self.client.simGetObjectPose(name).position, k.linear_velocity
        q = k.orientation
        if not all(math.isfinite(value) for value in
                   (p.x_val, p.y_val, p.z_val, v.x_val, v.y_val, v.z_val,
                    q.x_val, q.y_val, q.z_val, q.w_val)):
            raise RuntimeError(f"invalid AirSim ground truth for {name}")
        roll = math.degrees(math.atan2(2 * (q.w_val * q.x_val + q.y_val * q.z_val),
                                       1 - 2 * (q.x_val ** 2 + q.y_val ** 2)))
        pitch = math.degrees(math.asin(max(-1.0, min(1.0, 2 * (q.w_val * q.y_val - q.z_val * q.x_val)))))
        yaw = math.degrees(math.atan2(2 * (q.w_val * q.z_val + q.x_val * q.y_val),
                                      1 - 2 * (q.y_val ** 2 + q.z_val ** 2)))
        return {"pos": (p.x_val, p.y_val, p.z_val),
                "vel": (v.x_val, v.y_val, v.z_val),
                "rpy": (roll, pitch, yaw),
                "omega": (k.angular_velocity.x_val, k.angular_velocity.y_val, k.angular_velocity.z_val)}

    def calibrate_visual_target(self, duration=2.0):
        """Measure the VISUAL balloon position (what the camera/tracker actually aims at) vs the
        pawn GT origin, over the locked-static prelaunch window: the tracker's camera-frame LOS
        (/fpv/target_los) rotated to world by the current /fpv/gimbal pose, scaled by the GT range.
        A pawn whose visual mesh is offset from its origin (e.g. the balloon mesh hanging off the
        root) otherwise biases the GT hit metric by the same offset on every run regardless of
        guidance tuning. Averages samples; a mesh aligned with the origin calibrates to ~0."""
        samples = []
        deadline = time.monotonic() + duration
        seen = None
        while time.monotonic() < deadline:
            state = self.sample()
            los = self.ros_iface.target_los if self.ros_iface else None
            camera = getattr(self.ros_iface, "gimbal_quat", None)
            if los is None or camera is None or self.ros_iface.tracker_state != 2:
                time.sleep(0.02)
                continue
            stamp = los.header.stamp.sec + los.header.stamp.nanosec * 1e-9
            key = (stamp, round(los.twist.linear.y, 6), round(los.twist.linear.z, 6))
            if key == seen:
                time.sleep(0.02)
                continue
            seen = key
            # /fpv/target_los: linear.y is the pitch (down positive), linear.z the yaw (left
            # positive) in the camera - the order los_angles() returns and the tracker publishes.
            el_cam, az_cam = los.twist.linear.y, los.twist.linear.z
            ray_flu = (math.cos(el_cam) * math.cos(az_cam),
                       math.cos(el_cam) * math.sin(az_cam),
                       -math.sin(el_cam))
            ray_enu = rotate(airsim.Quaternionr(*camera), ray_flu)
            ray_ned = (ray_enu[1], ray_enu[0], -ray_enu[2])
            rel_ned = tuple(t - o for t, o in zip(state["target_pos"], state["pos"]))
            rng = math.hypot(*rel_ned)
            if rng < 1e-3:
                continue
            visual_pos = tuple(o + rng * r for o, r in zip(state["pos"], ray_ned))
            samples.append(visual_pos)
            time.sleep(0.02)
        if len(samples) < 10:
            log(f"visual target calibration skipped ({len(samples)} samples)")
            return
        n = len(samples)
        self.visual_target_pos = tuple(sum(c[i] for c in samples) / n for i in range(3))
        state = self.sample()
        offset = tuple(v - g for v, g in zip(self.visual_target_pos, state["target_pos"]))
        off = math.hypot(*offset)
        log(f"visual target calibrated: offset {off:.2f} m from pawn origin "
            f"(dx={offset[0]:+.2f} dy={offset[1]:+.2f} dz={offset[2]:+.2f}, {n} samples)")
        self.report["phases"]["visual_target_calibration"] = {
            "offset_m": off, "offset_ned_m": offset,
            "visual_pos_ned_m": self.visual_target_pos, "samples": n}

    def poll_link_diagnostics(self, min_age=0.5):
        """Throttled FC-side GPS-fix state and custom-link uplink counters
        (MSP_STATUS GPS + MSP_DEBUG, debug_mode=CUSTOM_LINK). The uplink
        counters localize a stalled feeder: env stopping while imu keeps
        counting means the 0x22 GPS feed died at the host, not in the FC."""
        now = time.monotonic()
        if self.link_diag is not None and now - self.link_diag_stamp < min_age:
            return
        diag = dict(self.link_diag or {})
        try:
            gps = self.msp_request(106)
            if len(gps) >= 2:
                diag["gps_fix"], diag["gps_sats"] = gps[0], gps[1]
            dbg = self.msp_request(254)  # MSP_DEBUG (this branch): 8 x int16 debug[]
            if len(dbg) >= 12:
                (diag["frames"], diag["env"], diag["imu"], diag["rc"],
                 diag["ringdrop"], diag["bytes"]) = struct.unpack_from("<6h", dbg)
            if len(dbg) >= 16:
                # Rescue-plan triage (debug[6]/[7]): low nibble = FP_NAV state,
                # 0x20 XY estimate valid, 0x40 rescue descent latched,
                # 0x80 injected plan active; [7] = flightPlanAbortReason.
                diag["navstate"], diag["abort"] = struct.unpack_from("<2h", dbg, 12)
        except Exception as exc:  # noqa: BLE001 - diagnostics must never kill supervision
            log(f"link diagnostics poll failed: {exc}")
        self.link_diag, self.link_diag_stamp = diag, now

    def sample(self):
        balloon = self.balloon
        if balloon is not None and getattr(self, "balloon_required", True):
            if self.stage in ("rth", "cleanup") and balloon.exited() is not None:
                # The engagement is over, so a balloon script that has died must not abort
                # the return flight or the landing supervision: stop supervising it. (Before
                # 2026-12-04 this raised here, the return never started and cleanup disarmed
                # the craft in the air.) run() still reports the exit as the run's error.
                log(f"balloon script has exited (code {balloon.exited()}); "
                    f"no longer supervised during {self.stage}")
                self.balloon_required = False
            else:
                balloon.check_running()
        if self.launcher is not None and self.launcher.error is not None:
            raise RuntimeError(f"launcher actuator failed: {self.launcher.error}")
        if self.rc is not None and self.rc.error is not None:
            raise RuntimeError(f"RC stream failed: {self.rc.error}")
        state = self.gt()
        target = self.gt(TARGET)
        distance = math.dist(state["pos"], target["pos"])
        if self.stage == "mission":
            hist = getattr(self, "gt_hist", None)
            if hist is None:
                hist = self.gt_hist = []
            hist.append((time.monotonic(), tuple(state["pos"]), tuple(target["pos"])))
            del hist[:-80]
        if self.stage == "mission" and (self.min_distance is None or distance < self.min_distance):
            self.min_distance = distance
        vpos = getattr(self, "visual_target_pos", None)
        if self.stage == "mission" and vpos is not None:
            vdist = math.dist(state["pos"], vpos)
            if self.min_visual_distance is None or vdist < self.min_visual_distance:
                self.min_visual_distance = vdist
        modes, flags = self.modes()
        if self.msp is not None and self.args is not None:
            self.poll_link_diagnostics()
        diag = self.link_diag or {}
        los = self.ros_iface.target_los if self.ros_iface else None
        bbox = self.ros_iface.target_bbox if self.ros_iface else None
        los_age = None if los is None else (
            self.ros_iface.get_clock().now().nanoseconds / 1e9 -
            (los.header.stamp.sec + los.header.stamp.nanosec / 1e9))
        camera = getattr(self.ros_iface, "gimbal_quat", None)
        camera_error = None if camera is None else camera_target_error_degrees(
            camera, tuple(t-p for t, p in zip(target["pos"], state["pos"])))
        row = (self.stage, round(time.monotonic() - self.t0, 2),
               *state["pos"], *state["vel"], *state["rpy"],
               ";".join(map(str, modes)), flags,
               distance, self.min_distance,
               self.ros_iface.tracker_state if self.ros_iface else -1,
               self.ros_iface.mission_state if self.ros_iface else None,
               *target["pos"], bbox.bbox.size_x if bbox else None,
               los.header.frame_id if los else "", los_age, camera_error,
               *target["vel"],
               math.degrees(self.launcher.yaw) if self.launcher else None,
               math.degrees(self.launcher.pitch) if self.launcher else None,
               *(self.ros_iface.imu_quat if self.ros_iface and self.ros_iface.imu_quat
                 else (None,) * 4),
               diag.get("gps_fix"), diag.get("gps_sats"),
               diag.get("frames"), diag.get("env"), diag.get("imu"), diag.get("rc"),
               diag.get("ringdrop"), diag.get("bytes"),
               diag.get("navstate"), diag.get("abort"))
        if self.trajectory:
            self.trajectory.writerow(row)
        state["modes"] = modes
        state["flags"] = flags
        state["distance"] = distance
        state["target_pos"] = target["pos"]
        state["target_vel"] = target["vel"]
        state["camera_error_deg"] = camera_error
        self.last_state = state      # what launch_conditions() reads: no sampling on the launch path
        return state

    def wait(self, description, predicate, timeout=30, dwell=0.0, period=0.1):
        deadline, since = time.monotonic() + timeout, None
        last = None
        while time.monotonic() < deadline:
            last = self.sample()
            if predicate(last):
                if since is None:
                    since = time.monotonic()
                if time.monotonic() - since >= dwell:
                    log(f"PASS: {description}")
                    return last
            else:
                since = None
            time.sleep(period)
        raise AssertionError(f"timeout: {description}; last modes={last['modes'] if last else None} "
                             f"dist={last['distance'] if last else None:.1f}" if last else description)

    def wait_for_trigger(self, frame_id, since, timeout):
        """Observe a /fpv/tracker_trigger acknowledgement from the bridge."""
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if self.ros_iface.trigger_seen(frame_id, since):
                return True
            time.sleep(0.05)
        return False

    def rc_channel(self, role, max_age=1.0):
        """Live RC channel value (us) mirrored by the bridge, or None if stale."""
        iface = self.ros_iface
        index = joystick.RC_CHANNEL_INDICES[role]
        if iface is None or iface.rc_in is None or len(iface.rc_in) <= index \
                or time.monotonic() - iface.rc_in_stamp > max_age:
            return None
        return iface.rc_in[index]

    def rth_dial_active(self):
        """True while the pilot holds the 6-pos dial in the GPS-Rescue detent."""
        dial = self.rc_channel("mode6")
        return (dial or 0) >= RC_DIAL_RTH_US

    def envelope_exceeded(self, state):
        """(horizontal, height) when the flight leaves the safety envelope, else None."""
        horizontal = math.hypot(state["pos"][0] - self.origin[0],
                                state["pos"][1] - self.origin[1])
        height = self.origin[2] - state["pos"][2]
        # Attitude bound: the interceptor's terminal phase legitimately pulls to
        # the quaternion attitude layer's +-90 deg validity limit (an overhead
        # target demands a near-vertical attitude; observed peaks 85-86 deg).
        # Keep a margin below the limit so a genuine flip/derange still trips.
        tilt_limit = max(89.0, (getattr(self, "max_tilt_deg", None) or 0.0) + 4.0)
        if horizontal > 300 or height > 150 or max(abs(state["rpy"][0]),
                                                   abs(state["rpy"][1])) > tilt_limit:
            return horizontal, height
        return None

    def ros_launch_argv(self, package, launch_file, extra=()):
        script = (f"source /opt/ros/jazzy/setup.bash && "
                  f"source {shlex.quote(str(self.args.ros_ws / 'install/setup.bash'))} && "
                  f"export ROS_DOMAIN_ID={ROS_DOMAIN} && "
                  f"exec ros2 launch {package} {launch_file} " + shlex.join(extra))
        return ["/bin/bash", "-c", script]

    def wait_for_ros_topic(self, topic, timeout=30, publishers=True):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            names_types = self.ros_iface.get_topic_names_and_types()
            found = any(name == topic for name, _ in names_types)
            if found and (not publishers or self.ros_iface.count_publishers(topic) > 0):
                return
            time.sleep(0.3)
        raise TimeoutError(f"ROS topic {topic} never appeared")

    # ----------------------------------------------------------------- phases

    def preflight(self):
        self.stage = "preflight"
        self.workdir = Path(self.args.workdir or f"/tmp/bf_intercept_{os.getpid()}")
        self.workdir.mkdir(parents=True, exist_ok=False)
        log(f"artifacts: {self.workdir}")
        self.report["inputs"] = {
            "firmware_sha256": hashlib.sha256(self.args.binary.read_bytes()).hexdigest(),
            "fc_cli": list(getattr(self.args, "fc_cli", ()) or ())}
        if self.args.eeprom:
            self.report["inputs"]["source_eeprom_sha256"] = hashlib.sha256(
                self.args.eeprom.read_bytes()).hexdigest()
        control.require_free_ports()
        if self.args.interactive:
            # Adopt a user-run joystick bridge when one is already streaming;
            # otherwise start_sitl launches sitl_joystick.py itself.
            self.external_rc = control.rc_sender_active()
            log("interactive: adopting the RC sender already streaming on UDP 9004"
                if self.external_rc else
                f"interactive: joystick bridge will start on {self.args.joystick_device}")
        else:
            control.require_quiet_rc()
        self.client = connect_airsim(self.args.host, self.args.rpc_port, self.args.rpc_wait)
        self.client.confirmConnection()
        self.client.cancelLastTask(vehicle_name=TARGET)
        self.client.reset()
        if self.client.simIsPause():
            self.client.simPause(False)
        time.sleep(1.0)
        self.world_ready = True
        if self.client.isApiControlEnabled(vehicle_name=TARGET):
            raise RuntimeError("AirSim reset did not release target API control")
        # Reset the interceptor to a known pose: earlier runs or manual
        # debugging may have left it rotated/moved on the ground.
        pose = self.client.simGetVehiclePose(vehicle_name=VEHICLE)
        # Approach the launch surface from above; its height differs between
        # editor Play and standalone game origins.
        if self.args.launcher:
            # The virtual launcher is laid out for the bridge's AIM line (90 - gimbal.pitch_aim
            # above the nose), which only parameters/sitl_parameters.yaml sets.
            pitch_aim = bridge_gimbal_pitch_aim(self.args.ros_ws)
            if pitch_aim is None:
                raise RuntimeError(f"cannot read the bridge's gimbal.pitch_aim from "
                                   f"{bridge_parameters_path(self.args.ros_ws)}: the launcher needs it")
            hand = HandHeldLaunch(self.args.handheld_target_up, self.args.handheld_target_left,
                                  self.args.handheld_roll, self.args.handheld_tremor,
                                  self.args.handheld_seed) if self.args.handheld_launcher else None
            self.launcher = AirsimLauncher(self.client, self.args.host, self.args.rpc_port,
                                           self.args.reference_camera, self.args.launcher_forward,
                                           aim_pitch_deg=pitch_aim, handheld=hand)
            if self.args.launcher_overview:
                # Debug-only overhead view of the launcher; off by default for
                # performance (settings check + two pose RPCs + a capture).
                settings = json.loads(self.client.getSettingsString())
                if "LauncherOverview" not in settings.get("Vehicles", {}).get(VEHICLE, {}).get("Cameras", {}):
                    raise RuntimeError("LauncherOverview camera is not configured; apply airsim_settings.json and restart UE")
                overview = airsim.Pose(airsim.Vector3r(),
                                       quaternion_rpy(0, math.radians(10), self.launcher.heading))
                self.client.simSetCameraPose("LauncherOverview", overview, vehicle_name=VEHICLE)
                measured = self.client.simGetCameraInfo("LauncherOverview", vehicle_name=VEHICLE).pose.position
                anchor = self.launcher.anchor.position
                o = self.launcher.spawn_offset
                overview.position = airsim.Vector3r(anchor.x_val-measured.x_val-o[0],
                                                    anchor.y_val-measured.y_val-o[1],
                                                    anchor.z_val-measured.z_val-o[2])
                self.client.simSetCameraPose("LauncherOverview", overview, vehicle_name=VEHICLE)
            x, y = self.launcher.ground_xy
            o = self.launcher.spawn_offset
            pose.position = airsim.Vector3r(x-o[0], y-o[1],
                                            self.launcher.anchor.position.z_val-20-o[2])
            pose.orientation = quaternion_rpy(0, 0, self.launcher.heading)
        else:
            pose.position = airsim.Vector3r(self.args.launch_x, self.args.launch_y, -30.0)
            pose.orientation = airsim.Quaternionr(0.0, 0.0, 0.0, 1.0)
        self.client.simSetVehiclePose(pose, True, vehicle_name=VEHICLE)
        if self.client.simIsPause():
            self.client.simPause(False)
        deadline = time.monotonic() + 10
        contact = False
        since = None
        while time.monotonic() < deadline:
            drone = self.gt()
            collision = self.client.simGetCollisionInfo(vehicle_name=VEHICLE)
            contact = contact or (collision.has_collided and collision.normal.z_val < -0.5)
            if contact and math.hypot(*drone["vel"]) < 0.1:
                since = since or time.monotonic()
                if time.monotonic() - since >= 1.0:
                    break
            else:
                since = None
            time.sleep(0.1)
        else:
            raise RuntimeError(f"launch surface not reached safely: {drone}")
        if self.launcher is not None:
            # The constructor's first pose pair can straddle a falling reset frame.
            # Re-measure only after physical contact and stationary render/physics poses.
            self.launcher.refresh_spawn_offset()
            ground_z = collision.impact_point.z_val + self.launcher.spawn_offset[2]
            self.launcher.build(ground_z)
            time.sleep(1.0)
            self.report["phases"]["launcher"] = self.launcher.description()
        try:
            self.geo_origin = self.client.getGpsData(vehicle_name=VEHICLE).gnss.geo_point
        except Exception:  # noqa: BLE001 - waypoint line is optional
            self.geo_origin = None
            log("GPS geo point unavailable; provisioning without waypoint")
        drone = self.gt()
        self.origin = drone["pos"]
        self.report["origin_ned_m"] = self.origin
        log(f"drone origin {self.origin}")
        self.trajectory_file = open(self.workdir / "trajectory.csv", "w", newline="")
        import csv
        self.trajectory = csv.writer(self.trajectory_file)
        self.trajectory.writerow(("stage", "t", "px", "py", "pz", "vx", "vy", "vz",
                                  "roll", "pitch", "yaw", "modes", "flags",
                                  "dist_target", "min_dist", "tracker_state", "mission_state",
                                  "target_px", "target_py", "target_pz", "bbox_width",
                                  "los_frame", "los_age", "camera_error_deg",
                                  "target_vx", "target_vy", "target_vz",
                                  "launcher_yaw_deg", "launcher_pitch_deg",
                                  "fc_qx", "fc_qy", "fc_qz", "fc_qw",
                                  "gps_fix", "gps_sats",
                                  "cl_frames", "cl_env", "cl_imu", "cl_rc",
                                  "cl_ringdrop", "cl_bytes",
                                  "cl_navstate", "cl_abort"))

    def fc_config_lines(self):
        """The Betaflight CLI lines the SITL is provisioned with, in order: the simulator's
        profile, then this flight's additions, then --fc-cli (the last line wins)."""
        config = list(SITL_CONFIG_BASE)
        if self.launcher is not None:
            config.append("set small_angle = 65")  # Mounted launcher tilt, simulation only.
        geo = self.geo_origin
        if geo is not None:
            latitude = geo.latitude + 20.0 / 111319.49
            config.append(f"waypoint insert 0 {latitude:.7f} {geo.longitude:.7f} "
                          f"{round((geo.altitude + 5) * 100)} 250 flyover 0 none")
        config.extend(getattr(self.args, "fc_cli", ()) or ())
        return config

    def start_sitl(self):
        self.stage = "sitl"
        config = self.fc_config_lines()
        if self.args.eeprom:
            shutil.copy2(self.args.eeprom.resolve(), self.workdir / "eeprom.bin")
        control.provision(self.args.binary, self.workdir, config, log_name="provision")
        self.hover_pwm = control.read_hover_pwm(self.args.binary, self.workdir)
        log_file = open(self.workdir / "sitl.log", "w")
        self.sitl = subprocess.Popen([str(self.args.binary)], cwd=self.workdir,
                                     stdout=log_file, stderr=subprocess.STDOUT)
        import socket
        deadline = time.monotonic() + 20
        sock = None
        while time.monotonic() < deadline:
            if self.sitl.poll() is not None:
                raise RuntimeError("SITL exited during startup; see sitl.log")
            try:
                sock = socket.create_connection(("127.0.0.1", 5761), timeout=0.5)
                break
            except (ConnectionRefusedError, OSError):
                time.sleep(0.2)
        if sock is None:
            raise TimeoutError("SITL MSP did not become responsive")
        self.msp = control.MspClient(sock)
        self.box_ids = list(self.msp_request(119))
        self.verify_rate_profile()
        if self.args.interactive:
            self.rc = None  # the pilot's joystick owns the RC link
            self.start_joystick_bridge()
        else:
            self.rc = control.RcStream("127.0.0.1")
            self.rc.thread.start()
        log("SITL up (MSP 5761), RC streaming on UDP 9004")

    def start_joystick_bridge(self):
        """Interactive RC: launch sitl_joystick.py unless the user runs one."""
        if self.external_rc:
            log("interactive: using the RC sender already streaming on UDP 9004")
            return
        argv = [sys.executable,
                str(Path(__file__).resolve().parent / "sitl_joystick.py"),
                "--device", self.args.joystick_device,
                # momentary buttons cannot hold the ARM level; latch emulates a
                # 2-pos switch (explicit --joystick-args after this still win)
                # "--arm-mode", "latch",
                *shlex.split(self.args.joystick_args)]
        bridge = ManagedProcess("joystick", argv, log_path=self.workdir / "joystick.log")
        bridge.start()
        self.processes.append(bridge)
        bridge.wait_for_log("streaming", 10)
        log(f"joystick bridge streaming from {self.args.joystick_device} "
            f"(device mapping in joystick.log)")

    def verify_rate_profile(self):
        actual = list(self.msp_request(112)[:9])  # MSP_PID: roll/pitch/yaw P,I,D.
        expected = expected_rate_pid(self.fc_config_lines())  # --fc-cli may have changed it
        if actual != expected:
            raise RuntimeError(f"SITL rate profile did not load: expected {expected}, got {actual}")
        self.report["flight_controller_rate_pid"] = {
            axis: dict(zip(("p", "i", "d"), actual[i*3:i*3+3]))
            for i, axis in enumerate(("roll", "pitch", "yaw"))}
        log(f"verified SITL rate PID profile over MSP: {actual}")

    def start_ros(self):
        self.stage = "ros"
        rclpy.init()
        self.ros_iface = RosInterface()
        self.spin_thread = threading.Thread(target=rclpy.spin, args=(self.ros_iface,), daemon=True)
        self.spin_thread.start()

        # The bridge runs a profile written for this flight: parameters/sitl_parameters.yaml plus
        # the simulator's camera. restart_bridge relaunches with the same file, so an AIM
        # calibration restart (airborne handover only) keeps all of it.
        self.bridge_parameters = self.workdir / "bridge_parameters.yaml"
        bridge_args = prepare_bridge_profile(
            bridge_parameters_path(self.args.ros_ws), self.bridge_parameters, self.args)
        self.bridge = ManagedProcess(
            "apm_bridge", self.ros_launch_argv("apm_bridge", "sitl.launch.py",
                bridge_args),
            log_path=self.workdir / "bridge.log")
        self.bridge.start()
        self.processes.append(self.bridge)
        self.bridge.wait_for_log("Custom link up", LINK_WAIT)
        log("bridge custom link up")

        # AirSim's BetaFlight adapter reconnects to the relay (~1 s) and DDS
        # discovery needs its own moment — poll for a sustained telemetry rate.
        deadline = time.monotonic() + 15
        rate = 0
        while time.monotonic() < deadline:
            base = self.ros_iface.imu_count
            time.sleep(1.0)
            rate = self.ros_iface.imu_count - base
            if rate >= 50:
                break
        if rate < 50:
            raise RuntimeError(f"FC telemetry too slow ({rate} imu/s); "
                               "is the AirSim<->bridge<->SITL chain alive?")
        log(f"imu telemetry {rate} msg/s")

        def gps_ready():
            gps = self.msp_request(106)
            return len(gps) >= 2 and gps[0] and gps[1] >= 8
        deadline = time.monotonic() + 30
        while time.monotonic() < deadline and not gps_ready():
            time.sleep(0.5)
        if not gps_ready():
            raise RuntimeError("FC never got a GPS fix from the sim (virtual GPS)")
        log("FC GPS fix acquired (>=8 sats)")

        self.start_tracker()
        log("tracker up (/fpv/target_bbox present)")

        config_path = self.args.ros_ws / "install/drone_interceptor/share/drone_interceptor/config/relative_imm_ukf_params.yaml"
        profile = yaml.safe_load(config_path.read_text())
        params = profile["interceptor_node_relative_imm_ukf"]["ros__parameters"]
        # --param overrides first, then the simulator's values (prepare_interceptor_profile)
        profile_path = self.workdir / "interceptor_parameters.yaml"
        overrides = prepare_interceptor_profile(profile, profile_path, self.args, self.args.param)
        camera = params.get("camera", {})
        if camera.get("intrinsics") is None and (
                camera.get("width_px"), camera.get("height_px"), camera.get("fov_deg")) != (
                getattr(self.args, "img_w", SIM_IMAGE_PX[0]), getattr(self.args, "img_h", SIM_IMAGE_PX[1]),
                float(getattr(self.args, "hfov", SIM_HFOV_DEG))):
            log("WARNING: --param moved the node's camera away from the simulator's image and "
                "FOV (--img-w/--img-h/--hfov): the node and the simulator now disagree")
        self.report.setdefault("configuration", {})["param_overrides"] = overrides
        self.max_tilt_deg = float(params["physics"]["max_tilt_deg"])   # the safety envelope's attitude bound
        self.report["configuration"] = {
            "guidance_speed_m_s": params["controller"]["v_des"],
            "climb_speed_limit_m_s": params["physics"]["v_climb"],
            "turn_cap_factor": params["controller"]["turn_radius_cap_factor"],
            "sitl_imu_dcm_kp": 2500,
            "rate_control_attenuation": params["control"]["rate_control_attenuation"],
            "balloon_motion": self.args.balloon_motion,
            "balloon_orbit_radius_m": self.args.balloon_orbit_radius,
            "balloon_orbit_speed_m_s": self.args.balloon_orbit_speed,
            "visual_speed_gain": params["controller"]["visual_speed_gain"],
            "visual_speed_floor_m_s": params["controller"]["visual_speed_floor"],
            "terminal_speed_floor_m_s": params["controller"]["terminal_speed_floor"],
            "terminal_speed_bbox_threshold_px": params["controller"]["terminal_speed_bbox_threshold"],
            "terminal_speed_los_rate_threshold_rad_s": params["controller"]["terminal_speed_los_rate_threshold"],
            "vertical_brake_accel_m_s2": params["controller"]["vertical_brake_accel"],
            "gyro_attitude_during_mission": params["estimation"]["gyro_attitude_during_mission"],
            "target_axial_feedforward_limit_m_s": params["controller"]["target_axial_feedforward_limit"],
            "ros_domain_id": ROS_DOMAIN,
            "hit_distance_m": HIT_DISTANCE,
            "param_overrides": self.report["configuration"].get("param_overrides", {})}
        interceptor = ManagedProcess(
            "interceptor", self.ros_launch_argv(
                "drone_interceptor", "launch_relative_imm_ukf.py",
                ["use_simulation:=False", "use_radar:=False",
                 f"parameters:={profile_path}"]),
            log_path=self.workdir / "interceptor.log")
        interceptor.start()
        self.processes.append(interceptor)
        interceptor.wait_for_log("Relative IMM-UKF node ready", 30)
        self.wait_for_ros_topic("/fpv/control_command", 30)
        log("interceptor up (/fpv/control_command present)")

    def start_tracker(self):
        """The tracker node with the mission's launch arguments (tracker_launch_args: --tracker-conf
        when given), started and among this flight's processes."""
        tracker_conf = getattr(self.args, "tracker_conf", None)
        if tracker_conf is not None:
            log(f"tracker: YOLO confidence threshold {tracker_conf}")
        tracker = ManagedProcess(
            "airsim_tracker", self.ros_launch_argv("airsim_tracker", "launch.py", tracker_launch_args(tracker_conf)),
            log_path=self.workdir / "tracker.log")
        tracker.start()
        self.processes.append(tracker)
        self.wait_for_ros_topic("/fpv/target_bbox", 30)

    def start_balloon(self):
        dx, dy = self.args.balloon_x, self.args.balloon_y
        if self.launcher is not None:
            c, s = math.cos(self.launcher.heading), math.sin(self.launcher.heading)
            dx, dy = c*dx-s*dy, s*dx+c*dy
        self._balloon_center = (self.origin[0] + dx, self.origin[1] + dy,
                                self.origin[2] + self.args.balloon_z)
        argv = [sys.executable, str(self.args.balloon_script),
                "--host", str(self.args.host), "--rpc-port", str(self.args.rpc_port),
                "--x", str(self._balloon_center[0]),
                "--y", str(self._balloon_center[1]),
                "--z", str(self._balloon_center[2]),
                "--motion", self.args.balloon_motion,
                "--orbit-radius", str(self.args.balloon_orbit_radius),
                "--orbit-speed", str(self.args.balloon_orbit_speed), "--reset"]
        self.balloon = ManagedProcess("balloon", argv, new_session=False,
                                      log_path=self.workdir / "balloon.log")
        self.balloon.start()
        self.processes.append(self.balloon)

    def wait_balloon(self):
        self.stage = "balloon"
        self.balloon.wait_for_log("target ready", 120)
        target = self.gt(TARGET)
        horizontal = math.hypot(target["pos"][0] - self.origin[0],
                                target["pos"][1] - self.origin[1])
        altitude = self.origin[2] - target["pos"][2]
        log(f"balloon at {target['pos']}: horizontal {horizontal:.1f} m, alt {altitude:.1f} m")
        center = getattr(self, "_balloon_center", target["pos"])
        self.report["phases"]["balloon"] = {
            "horizontal_distance_m": horizontal, "height_m": altitude,
            "motion": self.args.balloon_motion,
            "center_world_ned_m": center,
            "orbit_radius_m": self.args.balloon_orbit_radius,
            "orbit_speed_m_s": self.args.balloon_orbit_speed,
            "ready_speed_m_s": math.hypot(*target["vel"])}

    def launch_balloon(self):
        self.start_balloon()
        self.wait_balloon()

    def fc_yaw(self):
        return struct.unpack("<hhh", self.msp_request(108))[2] / 10.0

    def imu_yaw_math(self):
        """FC yaw estimate from /mavros/imu/data, converted from the bridge's
        ENU angle (0=east, CCW+) to NED compass heading (0=north, CW+)."""
        quat = self.ros_iface.imu_quat
        if quat is None:
            return None
        x, y, z, w = quat
        enu = math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))
        return (90.0 - enu + 180.0) % 360.0 - 180.0

    def align_ground_yaw(self):
        """Point the grounded drone at the balloon before the props spin up.

        The adapter's FRD/NED -> FLU/NWU conversion must agree with the
        synthetic magnetic field and the bridge's ENU orientation.
        Physical stick yaw on the ground is only a fallback: the yaw rate loop
        against ground friction oscillates and can trip the FC's crash
        protection (motors stop mid-spin), so it uses gentle deflections.
        """
        self.stage = "align"
        if self.launcher is not None:
            self.launcher.aim_at(self.gt(TARGET)["pos"])
            self.launcher.start_aiming()
            def aligned(state):
                quat = self.ros_iface.imu_quat
                acceleration = self.ros_iface.imu_acceleration
                if quat is None or acceleration is None:
                    return False
                imu = control.euler_degrees(airsim.Quaternionr(*quat))
                r, p, y = state["rpy"]
                # What the craft was last given, sway included: a hand-held launcher is not
                # held still, and the craft is where the hand put it, not where the launcher is.
                _, held_pitch, _ = self.launcher.attitude_deg()
                self.report["phases"]["mounted_alignment"] = {
                    "truth_rpy_deg": state["rpy"], "imu_rpy_enu_deg": imu,
                    "specific_force_m_s2": math.hypot(*acceleration),
                    "render_position_error_m": math.dist(state["pos"], self.launcher.position),
                    "launcher_pitch_deg": held_pitch}
                return (abs(imu[0]-r) < 3 and abs(imu[1]+p) < 3
                        and abs(control.angle_error(imu[2], 90-y)) < 3
                        and 8 < math.hypot(*acceleration) < 12
                        and math.dist(state["pos"], self.launcher.position) < .05
                        and abs(held_pitch-p) < 2
                        and abs(held_pitch) > 30)
            self.wait("mounted body pose, FC IMU and gravity agree", aligned,
                      timeout=20, dwell=1)
            self.origin = self.gt()["pos"]
            self.report["origin_ned_m"] = self.origin
            self.report["phases"]["launcher"] = self.launcher.description()
            log(f"Camera8 launcher aimed: {self.report['phases']['launcher']}")
            return
        target = self.gt(TARGET)["pos"]
        drone = self.gt()["pos"]
        bearing = (math.degrees(math.atan2(target[1] - drone[1], target[0] - drone[0])) + 180) % 360 - 180
        # The heading the craft is teleported to. post_arm_yaw_check compares the FC's heading with
        # THIS one: the balloon keeps moving during the gimbal calibration and the arming (5 m/s on
        # the hover scenario's 20 m orbit is 1.3-1.6 deg/s from 74 m), and against the live bearing
        # the 4-5 s old alignment reads 5.6-6.5 deg off - on both sides of the 6 deg threshold, at
        # random. Past it, the stick correction chases a moving bearing from the ground, where the
        # craft cannot yaw: 45 s later "post-arm yaw correction failed", then the RTH of a craft
        # that never took off cannot engage (2 of 4 and 1 of 4 hover flights, 2026-12-16).
        self.ground_bearing = bearing
        elevation = math.degrees(math.atan2(-(target[2] - drone[2]),
                                            math.hypot(target[0] - drone[0], target[1] - drone[1])))
        log(f"aligning ground yaw to balloon bearing {bearing:.1f} deg "
            f"(elevation {elevation:.1f} deg)")

        pose = self.client.simGetVehiclePose(vehicle_name=VEHICLE)
        half = math.radians(bearing) / 2.0
        pose.orientation = airsim.Quaternionr(0.0, 0.0, math.sin(half), math.cos(half))
        self.client.simSetVehiclePose(pose, True, vehicle_name=VEHICLE)
        time.sleep(2.0)  # let the mag fusion settle onto the new heading
        sim_yaw = self.gt()["rpy"][2]
        imu_yaw = self.imu_yaw_math()
        imu_yaw_s = f"{imu_yaw:.1f}" if imu_yaw is not None else "None"
        sim_err = (sim_yaw - bearing + 180) % 360 - 180
        imu_err = None if imu_yaw is None else (imu_yaw - bearing + 180) % 360 - 180
        log(f"after teleport: sim {sim_yaw:.1f} deg (err {sim_err:.1f}), "
            f"imu {imu_yaw_s} deg (err {imu_err if imu_err is None else round(imu_err, 1)})")
        if abs(sim_err) < 5.0 and imu_err is not None and abs(imu_err) < 8.0:
            log("yaw aligned via teleport (camera + estimator agree)")
            return
        raise RuntimeError("camera and FC heading disagree after ground alignment")

    def handheld(self):
        """The hand holding the launcher, or None when the launcher aims itself (or there is none)."""
        hand = getattr(self.launcher, "handheld", None) if self.launcher is not None else None
        return hand if isinstance(hand, HandHeldLaunch) else None

    @staticmethod
    def mean_angle_deg(values):
        """Circular mean of angles in degrees."""
        s = sum(math.sin(math.radians(v)) for v in values)
        c = sum(math.cos(math.radians(v)) for v in values)
        return math.degrees(math.atan2(s, c))

    def mean_imu_yaw(self, samples=5, period=0.07):
        """The FC's heading averaged over `samples` (a hand-held craft sways, and one sample of
        it is not its heading). None when the IMU stream is not up."""
        found = []
        while len(found) < samples:
            yaw = self.imu_yaw_math()
            if yaw is None:
                return None
            found.append(yaw)
            if len(found) < samples:
                time.sleep(period)
        return self.mean_angle_deg(found)

    def post_arm_yaw_check(self):
        """After arming, gently nudge the estimator onto the balloon bearing
        if the teleport alignment did not take (needs spinning motors).

        A hand-held launcher is not pointed at the balloon: it is rolled and keeps the
        balloon off the image centre, so the craft's own heading is what the estimator
        has to agree with - averaged over a moment, because the hand sways the craft."""
        hand = self.handheld()
        imu_yaw = self.mean_imu_yaw()
        if imu_yaw is None:
            return
        target = self.gt(TARGET)["pos"]
        drone = self.gt()["pos"]
        bearing = (math.degrees(math.atan2(target[1] - drone[1], target[0] - drone[0]))
                   + 180) % 360 - 180
        if hand is None:
            # the bearing the craft was aligned to (align_ground_yaw), not the balloon's live one
            wanted, which = getattr(self, "ground_bearing", bearing), "bearing at alignment"
        else:
            wanted, which = math.degrees(self.launcher.yaw), "held heading"   # no sway
        tolerance = 3.0 if hand is None else max(3.0, hand.tremor_dps)
        error = (wanted - imu_yaw + 180) % 360 - 180
        if abs(error) < 6.0:
            log(f"post-arm yaw ok (imu {imu_yaw:.1f} vs {which} {wanted:.1f})")
            return
        log(f"post-arm yaw correction: imu {imu_yaw:.1f} -> {wanted:.1f}")
        deadline = time.monotonic() + 45
        while time.monotonic() < deadline:
            imu_yaw = self.mean_imu_yaw()
            if imu_yaw is None:
                time.sleep(0.1)
                continue
            error = (wanted - imu_yaw + 180) % 360 - 180
            if abs(error) < tolerance:
                self.rc.set(yaw=1500, throttle=1000)
                time.sleep(0.5)
                # ...and once more with the stick centred: the loop decides on a 0.28 s boxcar
                # mean, and a craft that does yaw can still be swinging through the tolerance.
                settled = self.mean_imu_yaw()
                settled_error = (None if settled is None
                                 else (wanted - settled + 180) % 360 - 180)
                log(f"post-arm yaw corrected to {imu_yaw:.1f}"
                    + ("" if settled is None else f", {settled:.1f} after the stick was centred"))
                if settled_error is None or abs(settled_error) < tolerance:
                    return
                error = settled_error
            deflection = max(-90.0, min(90.0, error * 4.0))
            # A positive error turns the nose clockwise (heading +): the yaw stick goes the
            # same way as in the hover's facing loop - 1500 + demand. Until 2026-12-17 this
            # pushed 1500 - deflection, away from the wanted heading: the error could only grow.
            # In the simulator this correction has never turned the craft (6 of 6 recorded
            # attempts, 0.000 deg): at 1120 us the motors are below the 15 % airmode threshold
            # and the yaw loop has no torque against the ground friction. It is kept for the
            # real vehicle, where the FC's own mixer answers the stick; the throttle stays at
            # 1120 - 1193 us or more latches the firmware's "throttle raised" and changes what
            # the one-key RTH does afterwards.
            self.rc.set(yaw=int(round(1500 + deflection)), throttle=1120)
            time.sleep(0.05)
        self.rc.set(yaw=1500, throttle=1000)
        raise RuntimeError(f"post-arm yaw correction failed at imu {imu_yaw:.1f} "
                           f"(wanted {wanted:.1f})")

    def gimbal_boresight_elevation(self):
        """World elevation (deg) of the camera boresight, from /fpv/gimbal."""
        if self.ros_iface.gimbal_quat is None or \
                time.monotonic() - self.ros_iface.gimbal_stamp > 1.0:
            return None
        x, y, z, w = self.ros_iface.gimbal_quat
        return math.degrees(math.asin(max(-1.0, min(1.0, 2.0 * (x * z - w * y)))))

    def restart_bridge(self):
        marker = time.monotonic()
        self.ros_iface.gimbal_stamp = 0.0
        self.bridge.stop()
        self.processes.remove(self.bridge)
        # the same profile file the flight started with (the bridge yaml and the simulator's camera)
        restart_args = [f"parameters:={self.bridge_parameters}"]
        if self.pitch_aim is not None:
            restart_args.append(f"pitch_aim:={self.pitch_aim:.1f}")
        argv = self.ros_launch_argv("apm_bridge", "sitl.launch.py", restart_args)
        self.bridge = ManagedProcess("apm_bridge", argv,
                                     log_path=self.workdir / "bridge.log")
        self.bridge.start()
        self.processes.append(self.bridge)
        self.bridge.wait_for_log("Custom link up", LINK_WAIT)
        deadline = time.monotonic() + 10
        while time.monotonic() < deadline:
            if self.ros_iface.gimbal_stamp > marker:
                return True
            time.sleep(0.2)
        return False

    def calibrate_gimbal_aim(self):
        """Point the AIM boresight at the balloon elevation before detection.

        AIM requests body-relative pitch -90+pitch_aim (ROS FLU 域, 向上 = -90°;
        光轴高出机头的仰角 = 90-pitch_aim, 与安装无关: 关节角 = 该仰角 - 安装零位仰角,
        立装下 AIM 关节是 -pitch_aim). The bridge yaml's default (10 -> 80 deg up)
        overshoots a ~33 deg-elevation target, so measure the actual boresight
        via /fpv/gimbal and correct pitch_aim, estimating the response slope
        empirically across bridge restarts (slope = -1 in this convention).

        Airborne handover only. A launcher flight keeps the yaml's pitch_aim: the virtual
        launcher is laid out for that AIM line, which is an operating step of the handover
        (where the craft is to point before the trigger), not a tuning of the bridge - the only
        bridge parameter this script still sets.
        """
        if self.launcher is not None:
            log("launcher flight: AIM is the bridge yaml's gimbal.pitch_aim (not calibrated)")
            return
        if self.args.pitch_aim is not None:
            self.pitch_aim = self.args.pitch_aim
            log(f"gimbal pitch_aim fixed at {self.pitch_aim} (manual)")
            return
        target = self.gt(TARGET)["pos"]
        drone = self.gt()["pos"]
        wanted = math.degrees(math.atan2(
            -(target[2] - drone[2]),
            math.hypot(target[0] - drone[0], target[1] - drone[1])))
        deadline = time.monotonic() + 8
        boresight = None
        while time.monotonic() < deadline:
            boresight = self.gimbal_boresight_elevation()
            if boresight is not None:
                break
            time.sleep(0.2)
        if boresight is None:
            raise RuntimeError("no fresh /fpv/gimbal AIM feedback")
        log(f"gimbal boresight {boresight:.1f} deg, balloon elevation {wanted:.1f} deg")
        if abs(wanted - boresight) <= 2.0:
            log("boresight within 2 deg of balloon; no pitch_aim correction")
            return
        default_pitch_aim = self.pitch_aim if self.pitch_aim is not None else bridge_gimbal_pitch_aim(self.args.ros_ws)
        if default_pitch_aim is None:
            raise RuntimeError(f"cannot read the bridge's gimbal.pitch_aim from "
                               f"{bridge_parameters_path(self.args.ros_ws)}: the AIM calibration starts from it")
        pairs = [(default_pitch_aim, boresight)]
        slope = -1.0
        for iteration in range(3):
            p0, b0 = pairs[-1]
            if abs(slope) < 1e-3:
                raise RuntimeError("AIM pitch is at a joint limit; calibration cannot converge")
            p1 = (90.0 - wanted if iteration == 0 else p0 + (wanted - b0) / slope)
            p1 = max(-90.0, min(90.0, p1))
            self.pitch_aim = p1
            log(f"gimbal calibration iter {iteration + 1}: pitch_aim={p1:.1f}")
            if not self.restart_bridge():
                raise RuntimeError("bridge did not come back after pitch_aim change")
            time.sleep(1.0)
            b1 = self.gimbal_boresight_elevation()
            if b1 is None:
                raise RuntimeError("no /fpv/gimbal feedback after bridge restart")
            pairs.append((p1, b1))
            log(f"  boresight now {b1:.1f} deg (wanted {wanted:.1f})")
            if abs(wanted - b1) <= 2.0:
                log(f"gimbal calibration converged: pitch_aim={p1:.1f}, boresight {b1:.1f}")
                return
            if abs(p1 - p0) > 1e-3:
                slope = (b1 - b0) / (p1 - p0)
        raise RuntimeError(f"gimbal calibration did not converge: {pairs}")

    def arm_fc(self):
        """Arm via the pilot RC ARM switch (AUX3), NOT the /fpv/arm host request.

        A held host arm request makes the bridge stream 0x20 frames (arm level
        semantics), which engages OFFBOARD authority immediately — the FC then
        ignores RC sticks and the ground yaw alignment cannot rotate the
        airframe. Pilot-switch arming keeps stick authority until the
        bridge accepts the AUX4 MISSION pulse and requests OFFBOARD.

        Arming (props spinning) must make the bridge auto-publish
        /fpv/tracker_trigger ON on the arm edge; verified here so a bridge
        regression cannot silently disable the vision pipeline.
        """
        self.stage = "arm"
        self.rc.set(roll=1500, pitch=1500, yaw=1500, throttle=1000,
                    mode6=joystick.MODE6_VALUES_US[0 if self.launcher is not None else 1],
                    switch3=joystick.RC_MIN_US,
                    arm=joystick.RC_MIN_US, trigger=joystick.RC_MIN_US)
        self.wait("FC arming checks clear with ARM low",
                  lambda s: s["flags"] == 0, timeout=60, dwell=.5)
        arm_since = time.monotonic()
        self.rc.set(arm=joystick.RC_MAX_US)
        try:
            state = self.wait("pilot-switch arm accepted (props spinning)",
                              lambda s: 0 in s["modes"], timeout=12)
        except AssertionError:
            _, flags = self.modes()
            raise RuntimeError(f"arming failed; arming-disable flags=0x{flags:08x}")
        log(f"armed, modes={state['modes']} (props up)")
        self.verify_arm_edge(state, arm_since)

    def verify_arm_edge(self, state, since):
        """Apply the same arm/vision acknowledgement to either RC source."""
        self.armed_once = True
        if 0 not in state["modes"]:
            raise RuntimeError("FC did not confirm RC arming")
        if not self.wait_for_trigger("ON", since, ARM_TRIGGER_WAIT):
            raise RuntimeError("bridge did not auto-publish /fpv/tracker_trigger ON "
                               "on the arm edge (props spinning)")
        log("arm edge auto-published /fpv/tracker_trigger ON (bridge)")

    def pulse_rc_trigger(self, expected, on_poll=None):
        """Hold AUX4 long enough for the bridge latch and require its response."""
        if self.rc is None:
            raise RuntimeError(f"{expected} requires a simulated RC stream")
        self.rc.set(trigger=joystick.RC_MIN_US)
        time.sleep(.15)  # The bridge must see the release that resets its latch.
        since = time.monotonic()
        self.rc.set(trigger=joystick.RC_MAX_US)
        try:
            while time.monotonic() - since < 5.0:
                if self.rc.error is not None:
                    raise RuntimeError(f"RC stream failed: {self.rc.error}")
                if on_poll is not None:
                    on_poll()
                if self.ros_iface.trigger_seen(expected, since):
                    log(f"bridge emitted {expected} after simulated AUX4 pulse")
                    return
                time.sleep(.02)
            raise RuntimeError(f"bridge did not emit {expected} after simulated AUX4 pulse")
        finally:
            self.rc.set(trigger=joystick.RC_MIN_US)

    def start_tracking(self, preview=False):
        """Wait for the vision tracker to lock onto the balloon.

        The armed path relies on the bridge's arm-edge auto ON trigger (verified
        in arm_fc); preview uses the bridge's disarmed AirSim AUX4 path.
        """
        self.stage = "track"
        self.capture_png("0", "ground_camera.png")
        if self.launcher is not None and getattr(self.args, "launcher_overview", False):
            self.capture_png("LauncherOverview", "launcher_overview.png")
        if preview:
            self.pulse_rc_trigger("ON")
        first = self.sample()
        yaw_start = self.launcher.yaw if self.launcher else None
        pitch_start = self.launcher.pitch if self.launcher else None
        dynamic = getattr(self.args, "balloon_motion", "hover") == "orbit"
        evidence = {"target_displacement_m": 0.0, "target_peak_speed_m_s": 0.0,
                    "launcher_yaw_change_deg": 0.0, "launcher_pitch_change_deg": 0.0,
                    "max_locked_camera_error_deg": 0.0}
        # The balloon within 5 deg of the camera axis - plus, for a hand-held launcher, as far
        # off it as the hand holds it and sways it (the balloon is then not held on the axis).
        hand = self.handheld()
        camera_limit = 5 + (hand.target_offset_deg() + hand.tremor_dps if hand is not None else 0)
        camera_limit = min(camera_limit, 20)      # still well inside the image's half width
        deadline, since = time.monotonic() + TRACK_LOCK_WAIT, None
        while time.monotonic() < deadline:
            state = self.sample()
            speed = math.hypot(*state["target_vel"])
            displacement = math.dist(state["target_pos"], first["target_pos"])
            evidence["target_displacement_m"] = max(evidence["target_displacement_m"], displacement)
            evidence["target_peak_speed_m_s"] = max(evidence["target_peak_speed_m_s"], speed)
            if self.launcher:
                evidence["launcher_yaw_change_deg"] = max(evidence["launcher_yaw_change_deg"],
                    abs(math.degrees(self.launcher.yaw-yaw_start)))
                evidence["launcher_pitch_change_deg"] = max(evidence["launcher_pitch_change_deg"],
                    abs(math.degrees(self.launcher.pitch-pitch_start)))
            camera_ok = self.launcher is None or (
                state["camera_error_deg"] is not None and state["camera_error_deg"] < camera_limit)
            moving = not dynamic or speed > .5 * self.args.balloon_orbit_speed
            if self.ros_iface.tracker_state == 2 and camera_ok and moving:
                if state["camera_error_deg"] is not None:
                    evidence["max_locked_camera_error_deg"] = max(
                        evidence["max_locked_camera_error_deg"], state["camera_error_deg"])
                if since is None:
                    since = time.monotonic()
                if time.monotonic() - since >= (3.0 if dynamic else 1.0) and (
                        not dynamic or evidence["target_displacement_m"] > .5):
                    self.report["phases"]["prelaunch_tracking"] = evidence
                    if not dynamic:
                        self.calibrate_visual_target()
                    log(f"tracker locked with {'moving' if dynamic else 'static'} target; "
                        f"platform tracking={evidence}")
                    return
            else:
                since = None
            time.sleep(0.2)
        raise RuntimeError(f"tracking/aim readiness failed; tracker_state={self.ros_iface.tracker_state}, "
                           f"motion={self.args.balloon_motion}; "
                           f"see {self.workdir}/tracker.log")

    def capture_png(self, camera, filename):
        for _ in range(3):
            image = self.client.simGetImages(
                [airsim.ImageRequest(camera, airsim.ImageType.Scene, False, True)],
                vehicle_name=VEHICLE)[0]
            data = bytes(image.image_data_uint8)
            if image.width > 0 and image.height > 0 and data.startswith(b"\x89PNG\r\n\x1a\n"):
                if camera == "0" and (image.width, image.height) != (self.args.img_w, self.args.img_h):
                    raise RuntimeError(f"vision image shape {image.width}x{image.height} differs from configured intrinsics")
                (self.workdir / filename).write_bytes(data)
                return
            time.sleep(.05)
        raise RuntimeError(f"camera {camera} did not provide a valid RGB PNG")

    def check_launcher_clearance(self):
        self.client.simSetCameraFov("0", self.args.hfov, vehicle_name=VEHICLE)
        self.capture_png("0", "aim_camera.png")
        ranges = {name: self.client.getDistanceSensorData(
            "launcher_range_" + name, vehicle_name=VEHICLE).distance for name in ("center", "left", "right")}
        if not all(math.isfinite(d) and d > 0 for d in ranges.values()):
            raise RuntimeError("invalid launcher collision-ray distances")
        clearance = min(ranges.values())
        self.report["phases"]["clearance"] = {"collision_rays_m": ranges, "half_width_m": 1.0}
        if clearance < 20:
            raise RuntimeError(f"near obstacle in launcher sight cone: {clearance:.1f} m")
        log(f"launcher three-ray collision corridor clear for {clearance:.1f} m")

    def hover_handover(self):
        """Take off on pilot RC, then let the FC hold position and altitude."""
        if self.rc is None or self.hover_pwm is None:
            raise RuntimeError("RC takeoff requires a stream and configured hover throttle")
        self.stage = "takeoff"
        log("taking off via RC throttle, then POSHOLD+ALTHOLD")
        self.rc.set_mode("ANGLE")
        self.rc.set(throttle=min(1900, self.hover_pwm + (10 if self.hover_pwm < 1200 else 40)))
        self.wait("RC takeoff above 3 m",
                  lambda s: self.origin[2] - s["pos"][2] > 3.0, timeout=25)
        self.rc.set(throttle=control.alt_hold_neutral_pwm(self.hover_pwm))
        self.rc.set_mode("POSHOLD+ALTHOLD")
        self.wait("FC hover ready for RC mission trigger",
                  lambda s: {0, 3, 11} <= set(s["modes"]) and 58 not in s["modes"]
                  and 2.0 < self.origin[2] - s["pos"][2] < 10.0
                  and abs(s["vel"][2]) < .3 and math.hypot(*s["vel"][:2]) < .5,
                  timeout=40, dwell=1.0)
        log(f"hover at {self.origin[2] - self.gt()['pos'][2]:.1f} m; "
            f"tracker={self.ros_iface.tracker_state}")
        self.hold_hover_for_handover()
        self.airborne_timestamp = self.client.getMultirotorState(vehicle_name=VEHICLE).timestamp

    def handover_phase(self, state=None):
        """The balloon's angle on its orbit in degrees (None: no orbit of this script's), i.e. the
        reference's own angle: 0 at the entry point, growing with the balloon's motion. With
        balloon_y = 0 (the packaged profile) the entry point is the orbit point farthest from the
        takeoff site, where the balloon crosses the line of sight at its full speed."""
        center = getattr(self, "_balloon_center", None)
        if center is None or getattr(self.args, "balloon_motion", "hover") != "orbit":
            return None
        pos = state["target_pos"] if state else self.gt(TARGET)["pos"]
        return orbit_phase_deg(pos, center)

    def balloon_bearing_deg(self):
        """Compass bearing (deg, -180..180] from the craft to the balloon."""
        craft, target = self.gt(), self.gt(TARGET)
        return (math.degrees(math.atan2(target["pos"][1] - craft["pos"][1],
                                        target["pos"][0] - craft["pos"][0])) + 180.0) % 360.0 - 180.0

    def bearing_error_deg(self):
        """Signed angle (deg, -180..180] from the craft's heading to the balloon; positive: right."""
        return (self.balloon_bearing_deg() - self.gt()["rpy"][2] + 180.0) % 360.0 - 180.0

    def hold_hover_for_handover(self):
        """From the FC's hover to the handover: the pilot's part of a handover from a hover.
        Face the balloon with the yaw stick and keep it faced; with --handover-phase, wait until
        the balloon reaches that orbit angle.

        Without the phase the trigger fires as soon as the hover is ready, wherever the balloon
        is: the takeoff's settling (6-12 s) then picks the geometry, 14 deg/s of orbit later per
        second.

        Facing (--face-target, off by default). The ground alignment pointed the craft at the
        balloon before takeoff and the balloon has moved since: 22 of 26 handovers of
        2026-12-04..07 began with it 18-20 deg off the camera axis (u = 400 of 1536 px), and the
        interceptor's heading law then sweeps the image at its 0.15 rad/s limit for 2 s. Facing
        brings it onto the axis (0.5-1.3 deg at the handover, 5 flights), but did not keep the
        tracker on it - that drops a 16x20 px balloon within 3 s of the trigger either way, and
        2 of the 3 standing-start flights that began faced were lost in those seconds against 0
        of 3 unfaced - so it is not the default until it has flown more."""
        info = self.report["phases"].setdefault("hover_handover", {})
        wanted = getattr(self.args, "handover_phase", None)
        facing = getattr(self.args, "face_target", False)
        start = time.monotonic()
        acquire_deadline = start + HOVER_FACING_TIMEOUT_S   # to bring the balloon onto the axis
        deadline = acquire_deadline
        if wanted is not None:
            phase = self.handover_phase()
            if phase is None:
                raise RuntimeError("--handover-phase needs an orbiting balloon started by this script "
                                   "(--balloon-motion orbit)")
            info["phase_at_hover_deg"] = round(phase, 1)
            deadline += 2 * math.pi * self.args.balloon_orbit_radius / self.args.balloon_orbit_speed + 15.0
        error = self.bearing_error_deg()
        info["bearing_at_hover_deg"] = round(error, 1)
        if facing and abs(error) > HOVER_FACING_TOLERANCE_DEG:
            log(f"hover: yawing {abs(error):.1f} deg to face the balloon")
        # The yaw stick is a rate command: right (above 1500 us) for a balloon to the right of the
        # compass heading, proportional to the bearing error, plus the balloon's own bearing rate
        # so the nose keeps up with an orbiting balloon instead of trailing it. While the balloon is
        # off the axis, the heading the stick actually turns is checked against that (a reversed
        # channel is flipped, a dead one pushed harder, and after the balloon was faced once a dead
        # one gives up) - never while it is held on the axis: a craft holding it there does not
        # turn, and must not be pushed.
        # HOVER_FACING_TIMEOUT_S only bounds bringing the balloon onto the axis the first time:
        # once there, the stick keeps it there for as long as the phase takes.
        drive, reversed_once = 1.0, False
        check = dict(t=start, yaw=self.gt()["rpy"][2], error=error)
        last_bearing, last_t, rate = None, start, 0.0
        acquired, gave_up, faced = False, False, False
        try:
            while True:
                state = self.sample()                 # the supervision the other waits run
                error = self.bearing_error_deg()
                bearing = self.balloon_bearing_deg()
                now = time.monotonic()
                if last_bearing is not None and now > last_t:
                    rate += 0.5 * ((bearing - last_bearing + 180.0) % 360.0 - 180.0) / (now - last_t) - 0.5 * rate
                last_bearing, last_t = bearing, now
                phase_ok = (wanted is None or
                            abs(phase_error_deg(self.handover_phase(state), wanted)) <= HANDOVER_PHASE_TOLERANCE_DEG)
                faced = False
                if facing and not gave_up:
                    faced = abs(error) <= HOVER_FACING_TOLERANCE_DEG
                    acquired = acquired or faced
                    if not faced and not acquired and now >= acquire_deadline:
                        gave_up = True
                        log(f"WARNING: the balloon could not be brought onto the camera axis in "
                            f"{HOVER_FACING_TIMEOUT_S:.0f} s; the handover fires with the craft as it is")
                if phase_ok and (faced or not facing or gave_up):
                    break
                if now >= deadline:
                    if facing and not faced and not gave_up:
                        raise RuntimeError(f"balloon did not come to the handover with the balloon within "
                                           f"{HOVER_FACING_TOLERANCE_DEG:.0f} deg of the camera axis in "
                                           f"{deadline - acquire_deadline:.0f} s of hover")
                    raise RuntimeError(f"balloon did not reach the handover phase {wanted:g} deg within "
                                       f"{deadline - acquire_deadline:.0f} s of hover")
                if facing and not gave_up and abs(error) > HOVER_FACING_DEADBAND_DEG:   # off the axis: steer
                    demand = max(-HOVER_YAW_US_MAX, min(HOVER_YAW_US_MAX,
                                                        drive * (HOVER_YAW_US_PER_DEG * error
                                                                 + HOVER_YAW_US_PER_DEG_S * rate)))
                    if not reversed_once and (not acquired or not faced) and \
                            now - check["t"] >= HOVER_YAW_SIGN_CHECK_S:
                        turned = (self.gt()["rpy"][2] - check["yaw"] + 180.0) % 360.0 - 180.0
                        if turned * check["error"] < -0.5:      # it turned away from the balloon
                            reversed_once = True
                            log("WARNING: the yaw stick turns the craft away from the balloon; reversing it")
                        elif abs(turned) < 0.5 and abs(error) > 0.7 * abs(check["error"]):
                            if acquired:
                                # the balloon only swept across a heading the stick does not turn
                                gave_up = True
                                log("WARNING: the yaw stick no longer turns the craft towards the balloon; "
                                    "the handover fires with the craft as it is")
                            else:
                                drive *= 2.0                     # it did not turn: push harder
                        check = dict(t=now, yaw=self.gt()["rpy"][2], error=error)
                    self.rc.set(yaw=int(round(1500 + (-demand if reversed_once else demand))))
                else:
                    self.rc.set(yaw=1500)
                    # a check after a quiet stretch measures only the steering that came since
                    check = dict(t=now, yaw=self.gt()["rpy"][2], error=error)
                time.sleep(0.1)
        finally:
            self.rc.set(yaw=1500)
        info.update(bearing_at_trigger_deg=round(error, 1), hover_s=round(time.monotonic() - start, 1))
        if wanted is not None:
            phase = self.handover_phase()
            info.update(phase_requested_deg=wanted, phase_at_handover_deg=round(phase, 1))
            log(f"handover at orbit phase {phase:.1f} deg (asked {wanted:g} deg), balloon "
                f"{error:+.1f} deg off the camera axis, after {info['hover_s']:.1f} s of hover")
        else:
            log(f"handover: balloon {error:+.1f} deg off the camera axis, after {info['hover_s']:.1f} s of hover")

    def launch_conditions(self):
        """What the craft is launched from, as last sampled while it was still held: the
        balloon's angle off the camera axis and, from the tracker, where it is in the image
        (deg up / left of the centre); the true attitude and angular velocity; the rms body
        rate of the last five seconds of aiming (a hand's sway). Reads what is already in
        memory: it runs on the launch path, between the first command and the release."""
        def finite(values, size):
            """The tuple, or None when it is not that many finite numbers (a Mock, a gap).
            Accepts an rclpy geometry_msgs Vector3 (x/y/z), which is not a tuple."""
            if hasattr(values, "x") and hasattr(values, "y") and hasattr(values, "z"):
                values = (values.x, values.y, values.z)
            if not (isinstance(values, (tuple, list)) and len(values) == size
                    and all(isinstance(v, (int, float)) and math.isfinite(v) for v in values)):
                return None
            return tuple(values)
        state = getattr(self, "last_state", None)
        state = state if isinstance(state, dict) else {}
        omega = state.get("omega")
        conditions = {"camera_error_deg": state.get("camera_error_deg"),
                      "truth_rpy_deg": finite(state.get("rpy"), 3),
                      "truth_angular_velocity_dps": (tuple(math.degrees(v) for v in finite(omega, 3))
                                                     if finite(omega, 3) else None),
                      "held_rate_rms_dps": finite(
                          getattr(self.launcher, "held_rate_rms_dps", lambda: None)(), 3),
                      "sway_rate_rms_dps": finite(
                          getattr(self.launcher, "sway_rate_rms_dps", lambda: None)(), 3)}
        image = self.tracker_image_deg()
        if image is not None:
            conditions.update(tracker_up_deg=image[0], tracker_left_deg=image[1])
        conditions["hand_trigger"] = getattr(self, "hand_trigger", None)
        return conditions

    def los_age_s(self):
        """Seconds since the tracker stamped its /fpv/target_los (None when it cannot be told)."""
        los = getattr(self.ros_iface, "target_los", None) if self.ros_iface is not None else None
        try:
            stamp = los.header.stamp.sec + los.header.stamp.nanosec * 1e-9
            return self.ros_iface.get_clock().now().nanoseconds / 1e9 - stamp
        except (AttributeError, TypeError):
            return None

    def tracker_image_deg(self, max_age_s=TRACKER_LOS_MAX_AGE_S):
        """Where the tracker has the balloon in the image, (up, left) in degrees; None without a
        valid /fpv/target_los (its frame_id is "" once the balloon is lost) or one older than
        `max_age_s` (a tracker whose thread has died leaves its last reading standing). Its
        linear.y is the pitch (down positive) and linear.z the yaw (left positive)."""
        los = getattr(self.ros_iface, "target_los", None) if self.ros_iface is not None else None
        frame = getattr(getattr(los, "header", None), "frame_id", None)
        if not (isinstance(frame, str) and frame):
            return None
        age = self.los_age_s()
        if max_age_s is not None and age is not None and not 0 <= age <= max_age_s:
            return None
        linear = getattr(getattr(los, "twist", None), "linear", None)
        try:                          # a geometry_msgs Vector3 on a real run, a tuple in tests
            pitch, yaw = ((linear[1], linear[2]) if isinstance(linear, (tuple, list))
                          else (linear.y, linear.z))
            image = (-math.degrees(pitch), math.degrees(yaw))
        except (AttributeError, IndexError, TypeError):
            return None
        return image if all(math.isfinite(v) for v in image) else None

    def hand_trigger_tolerance_deg(self):
        """Hand-held: how far the balloon may be, in up or in left, from where the hand is asked
        to keep it when the pilot fires; None when the launcher aims itself."""
        hand = self.handheld()
        return (None if hand is None else
                HAND_TRIGGER_TOLERANCE_DEG + HAND_TRIGGER_TREMOR_SHARE * hand.tremor_dps)

    def hand_offset_deg(self):
        """Hand-held: how far the tracker's balloon is, in up or in left, from where the hand is
        asked to keep it (deg); None without a valid tracker LOS."""
        hand, image = self.handheld(), self.tracker_image_deg()
        if hand is None or image is None:
            return None
        return max(abs(image[0] - hand.target_up_deg), abs(image[1] - hand.target_left_deg))

    def wait_for_the_hand(self):
        """Hand-held launcher, scripted trigger: the pilot fires when the balloon sits where they
        hold it, not at any phase of the hand's wander. Waits, at most HAND_TRIGGER_WAIT_S, for
        the tracker to have the balloon within the tolerance of the asked image position for
        HAND_TRIGGER_DWELL_S. A hand too rough to settle there is launched from anyway, and the
        launch record says so. Returns what happened, for that record."""
        tolerance = self.hand_trigger_tolerance_deg()
        dwell = self.hand_dwell_s()
        began, since, lost_since = time.monotonic(), None, None
        # the aiming time is always available: the hand keeps its HAND_TRIGGER_WAIT_S to settle
        while time.monotonic() - began < HAND_TRIGGER_WAIT_S + dwell:
            self.sample()                         # the supervision every other wait runs
            if self.ros_iface.tracker_state != 2:
                # The lock was good when this wait began (run_intercept's lock test): a balloon
                # lost meanwhile is not the hand's doing, and must not be launched at blind.
                lost_since = lost_since or time.monotonic()
                if time.monotonic() - lost_since >= LOST_LOCK_GRACE_S:
                    raise RuntimeError("vision lock lost while waiting for the hand to settle "
                                       f"(tracker_state={self.ros_iface.tracker_state})")
                since = None
                time.sleep(0.05)
                continue
            lost_since = None
            offset = self.hand_offset_deg()
            if offset is not None and offset <= tolerance:
                since = since if since is not None else time.monotonic()
                if time.monotonic() - since >= dwell:
                    break
            else:
                since = None
            time.sleep(0.05)
        self.hand_trigger = {"waited_s": time.monotonic() - began, "tolerance_deg": tolerance,
                             "dwell_s": dwell,
                             "within_tolerance": since is not None
                             and time.monotonic() - since >= dwell}
        log(f"hand-held launch: the balloon "
            f"{'settled within' if self.hand_trigger['within_tolerance'] else 'did not settle within'} "
            f"{tolerance:.1f} deg of where it is held after {self.hand_trigger['waited_s']:.1f} s "
            f"(aimed {dwell:.1f} s)")
        return self.hand_trigger

    def hand_dwell_s(self):
        """How long the balloon must sit where the hand holds it before the pilot fires
        (--hand-dwell; HAND_TRIGGER_DWELL_S unless given): the aiming time. Longer when the
        detector keeps losing the balloon in the first seconds after the launch - the tracker's
        template and the gimbal's AIM loop get longer to settle on it (user, 2026-12-18)."""
        dwell = getattr(self.args, "hand_dwell", None)
        return HAND_TRIGGER_DWELL_S if dwell is None else dwell

    def wait_for_the_handheld_phase(self):
        """Hand-held launcher, --handheld-phase: the pilot holds the launch until the balloon
        reaches that orbit angle AND sits where the hand holds it, the craft still held and the
        launcher still following the balloon. Without the phase the trigger is whatever the
        start-up timing gave (run_intercept); with it two flights, or two control variants, are
        launched into the same geometry, from the same hold. A balloon that comes round while
        the hand is off its hold is let pass: the launch waits for the next orbit, as a pilot
        would. The balloon lost for longer than the grace ends the wait as the wait for the hand
        does - nothing is launched at a balloon the tracker does not have. Returns what
        happened, for the launch record."""
        wanted = self.args.handheld_phase
        info = {"phase_requested_deg": wanted, "phase_at_wait_deg": round(self.handover_phase(), 1),
                "passes_let_by": 0}
        began, lost_since, inside = time.monotonic(), None, False
        orbit_s = 2 * math.pi * self.args.balloon_orbit_radius / self.args.balloon_orbit_speed
        deadline = began + 2 * orbit_s + 10.0
        while True:
            if time.monotonic() >= deadline:
                raise RuntimeError(f"balloon did not come to the hand-held launch phase {wanted:g} deg with "
                                   f"the balloon settled in the hand within {deadline - began:.0f} s")
            self.sample()                         # the supervision every other wait runs
            if self.ros_iface.tracker_state != 2:
                lost_since = lost_since or time.monotonic()
                if time.monotonic() - lost_since >= LOST_LOCK_GRACE_S:
                    raise RuntimeError("vision lock lost while waiting for the hand-held launch phase "
                                       f"(tracker_state={self.ros_iface.tracker_state})")
                time.sleep(0.05)
                continue
            lost_since = None
            phase = self.handover_phase()
            near = abs(phase_error_deg(phase, wanted)) <= HANDOVER_PHASE_TOLERANCE_DEG
            if not near:
                inside = False
            else:
                offset = self.hand_offset_deg()   # None: no valid reading, i.e. not seen settled
                if offset is not None and offset <= self.hand_trigger_tolerance_deg():
                    break
                if not inside:                    # this pass counts once, on entering the window
                    info["passes_let_by"] += 1
                inside = True
            time.sleep(0.05)
        info.update(phase_at_trigger_deg=round(phase, 1), offset_at_trigger_deg=round(offset, 1),
                    waited_s=round(time.monotonic() - began, 1))
        log(f"hand-held launch: the balloon at orbit phase {phase:.1f} deg (asked {wanted:g} deg), "
            f"{offset:.1f} deg from where it is held, after {info['waited_s']:.1f} s"
            + (f" and {info['passes_let_by']} pass(es) let by" if info["passes_let_by"] else ""))
        return info

    def release_launcher_on_command(self, control_before_launch, start, result):
        hold = getattr(self.args, "launcher_release_delay", 0.0)
        if self.launcher is not None and not self.launcher.released \
                and self.ros_iface.control_sequence > control_before_launch \
                and self.ros_iface.launch_hold_expired(control_before_launch, hold):
            try:
                # as held, captured before the MISSION trigger (the gimbal starts recentring
                # then); a live read only if that is missing
                held = getattr(self, "held_conditions", None)
                result["launch_conditions"] = held if held is not None else self.launch_conditions()
            except Exception as exc:  # noqa: BLE001 - a record must not hold up the launch
                log(f"WARNING: launch conditions not recorded: {type(exc).__name__}: {exc}")
            self.launcher.release()
            result["launcher_release_s"] = time.monotonic() - start
            log(f"launcher released on the first interceptor control command"
                + (f" (+{hold:.2f} s launch hold)" if hold > 0 else ""))

    def interp_cpa(self):
        """Interpolated closest approach from the sampled ground truth: cubic fit of the
        relative position over the samples around the minimum sample. The supervision
        loop samples at ~15 Hz (60 ms; 1-1.5 m of travel per sample at 20-25 m/s), so
        the sampled minimum OVERSTATES the true closest approach (by 0.1-0.5 m for a
        pass at 20-25 m/s; a first-inside hit sample by up to 0.7 m). Returns
        (distance_m, wall_time) or (None, None)."""
        hist = getattr(self, "gt_hist", None) or []
        if len(hist) < 6:
            return None, None
        t = np.array([s[0] for s in hist])
        rel = np.array([[tp - p for tp, p in zip(s[2], s[1])] for s in hist])
        dist = np.linalg.norm(rel, axis=1)
        k = int(np.argmin(dist))
        mask = np.abs(t - t[k]) <= 0.4
        if mask.sum() < 5:
            mask = np.zeros(len(t), dtype=bool)
            mask[max(0, k - 3):k + 4] = True
        tw, rw = t[mask] - t[k], rel[mask]
        deg = 3 if mask.sum() >= 6 else 2
        tt = np.linspace(tw[0], tw[-1], 801)
        fit = np.stack([np.polyval(np.polyfit(tw, rw[:, i], deg), tt) for i in range(3)], 1)
        d = np.linalg.norm(fit, axis=1)
        j = int(np.argmin(d))
        return float(d[j]), float(t[k] + tt[j])

    def target_contact(self, since):
        """The simulator's collision records name the target and the interceptor against each other
        since `since`. In the simulator's Burst contact mode the engine publishes the burst as
        exactly this record (airsim_balloon_target.py, struck_on_record). It is reported with the
        verdict, never the verdict: a pass is judged by its closest approach. False when no record
        does or the simulator cannot be asked."""
        try:
            for vehicle, other in ((VEHICLE, TARGET), (TARGET, VEHICLE)):
                collision = self.client.simGetCollisionInfo(vehicle_name=vehicle)
                if collision.has_collided and collision.time_stamp > since and collision.object_name == other:
                    return True
        except Exception:  # noqa: BLE001 - an RPC failure here must not mask the sampled verdict
            return False
        return False

    def pass_distance(self, min_distance, min_visual_distance):
        """What to judge a pass by: (distance or None, "sampled" or "interpolated").

        The rule stays the closest approach against HIT_DISTANCE; what changes is that the
        interpolated closest approach (interp_cpa) can stand in for the sampled one. This loop
        samples the range at about 15 Hz, 1.5-1.8 m of travel per sample at 25 m/s, so the samples
        straddle the closest approach of a direct strike and read over the hit distance
        ("missed pass ... from 1.02 m" on a pass that came within 0.26 m and burst the balloon,
        2026-12-25). On the recorded passes the interpolation lies 0.05-0.3 m under a strike's
        true minimum and within 0.04 m of a miss's, so it tells the two apart where the samples
        do not; a contact record on its own does not (the distance threshold stands)."""
        distance = min_visual_distance if min_visual_distance is not None else min_distance
        interp = self.interp_cpa()[0]
        if interp is not None and interp <= HIT_DISTANCE and (min_distance is None or interp < min_distance):
            return interp, "interpolated"
        return distance, "sampled"

    def run_intercept(self, abort=None, trigger_mission=True):
        """Fly one engagement; `abort` (interactive RTH dial) ends it early.
        trigger_mission=False supervises the pilot's existing RC MISSION."""
        self.stage = "mission"
        self.min_distance = None
        self.min_visual_distance = None
        self.gt_hist = []
        self.truth_snaps = parse_truth_snaps(getattr(self.args, "truth_snap", None))
        self.twist_freezes = parse_twist_freezes(getattr(self.args, "twist_freeze", None))
        if trigger_mission:
            # The scripted pilot may wait before pressing AUX4. Once the bridge
            # emits MISSION, both sources must supervise immediately.
            # HOW LONG THIS TAKES IS PART OF THE HAND-HELD GEOMETRY: nothing pins the balloon's
            # orbit phase at the trigger there, so the phase is whatever the start-up timing
            # gives - every second spent before the trigger is 28.6 deg of a 0.5 rad/s orbit -
            # and the hit rate of a hand-held launch depends on that phase (2026-12-17: 22 of 23
            # at -13..+3 deg, 4 of 10 at +19..+29 deg with the same control values). A lock
            # that has to hold for a second was tried here (the tracker drops a 16x20 px balloon
            # at 92 m and re-initializes on it; 2 of 34 hover handovers triggered on one good
            # sample inside such a flap and were dismissed at once): it moved the phase by 27 deg
            # and the hit rate with it, so it is not in place. The hover handover pins its phase
            # (--handover-phase) and is not exposed; --handheld-phase pins it here for flights
            # that compare control variants on one geometry. The default leaves it to the timing.
            deadline = time.monotonic() + 10
            while time.monotonic() < deadline and self.ros_iface.tracker_state != 2:
                self.sample()
                time.sleep(0.05)
            if self.ros_iface.tracker_state != 2:
                raise RuntimeError(f"vision lock did not recover at handover "
                                   f"(tracker_state={self.ros_iface.tracker_state})")
            if self.handheld() is not None:
                # The pilot fires when the balloon sits still. The craft is still only held
                # meanwhile: nothing is engaged, so the stage stays the tracking one - a
                # supervision failure in the wait must not go down as an intercept attempt.
                self.stage = "track"
                try:
                    self.wait_for_the_hand()
                    if getattr(self.args, "handheld_phase", None) is not None:
                        self.hand_trigger["phase"] = self.wait_for_the_handheld_phase()
                finally:
                    self.stage = "mission"
        control_before_launch = self.ros_iface.control_sequence
        start = time.monotonic()
        result = {"took_off": False, "terminated_by_node": False}
        lost_since = None
        bad_view_since = None
        next_log = 0.0
        attitude_dumped = False
        attitude_dumped_late = False
        peak_speed = 0.0
        peak_horizontal_speed, peak_climb_speed = 0.0, 0.0
        target_start, target_previous = None, None
        target_path = 0.0
        launch_timestamp = self.client.getMultirotorState(vehicle_name=VEHICLE).timestamp
        # What the launch is, recorded while the craft is still held and the camera still on its
        # AIM line (from the last sample, taken by the lock wait just before): the trigger hands
        # the gimbal to MISSION, which starts driving the boresight onto the balloon, so the held
        # offset is gone by the release ~0.5 s later. Under a pilot's own MISSION (interactive)
        # this is the best moment left: the snapshot is taken as the supervision starts.
        try:
            self.held_conditions = self.launch_conditions()
        except Exception as exc:  # noqa: BLE001 - a record must not stop the launch
            self.held_conditions = None
            log(f"WARNING: held launch conditions not captured: {type(exc).__name__}: {exc}")
        if trigger_mission:
            self.pulse_rc_trigger(
                "MISSION", on_poll=lambda: self.release_launcher_on_command(
                    control_before_launch, start, result))
        event = self.ros_iface.mission_event
        if event is None:
            raise RuntimeError("MISSION supervision requires a bridge RC trigger acknowledgement")
        event_time, control_before_launch = event
        handover = self.report["phases"].get("hover_handover") or {}
        if handover.get("phase_at_handover_deg") is not None:
            # The balloon moves about 14 deg/s and the trigger costs 0.65 s: what the engagement
            # started with, next to the phase the wait ended on.
            handover["phase_at_mission_deg"] = round(self.handover_phase(), 1)
            handover["bearing_at_mission_deg"] = round(self.bearing_error_deg(), 1)
        if "launcher_release_s" in result:
            result["launcher_release_s"] -= event_time - start
        start = event_time
        airborne_deadline = start + 20
        progress_mark = (start, self.min_distance)
        abort = self.rth_dial_active if abort is None else abort
        while time.monotonic() - start < MISSION_WAIT:
            state = self.sample()
            if abort():
                result["outcome"] = "user_rth"
                result["closest_distance_m"] = self.min_distance
                result["duration_s"] = time.monotonic() - start
                log(f"pilot RTH requested mid-mission at min distance "
                    f"{self.min_distance:.2f} m; handing over to GPS Rescue")
                return result
            if 0 not in state["modes"]:
                raise RuntimeError("FC disarmed during MISSION")
            if "target_vel" in state:
                result["target_peak_speed_m_s"] = max(
                    result.get("target_peak_speed_m_s", 0), math.hypot(*state["target_vel"]))
                target_start = state["target_pos"] if target_start is None else target_start
                if target_previous is not None:
                    target_path += math.dist(state["target_pos"], target_previous)
                target_previous = state["target_pos"]
                result["target_path_length_m"] = target_path
                result["target_displacement_m"] = math.dist(state["target_pos"], target_start)
            peak_speed = max(peak_speed, math.hypot(*state["vel"]))
            result["peak_speed_m_s"] = peak_speed
            peak_horizontal_speed = max(peak_horizontal_speed, math.hypot(*state["vel"][:2]))
            peak_climb_speed = max(peak_climb_speed, -state["vel"][2])
            result["peak_horizontal_speed_m_s"] = peak_horizontal_speed
            result["peak_climb_speed_m_s"] = peak_climb_speed
            if self.launcher is not None:
                self.release_launcher_on_command(control_before_launch, start, result)
                if self.launcher.released and not self.launcher.stowed and \
                        math.dist(state["pos"], self.origin) > 5.0:
                    self.launcher.stow()
                    result["launcher_stow_s"] = time.monotonic() - start
                    result["launcher_stow_distance_m"] = math.dist(state["pos"], self.origin)
                    log(f"launcher stowed after {result['launcher_stow_distance_m']:.1f} m separation")
            height = self.origin[2] - state["pos"][2]
            distance = state["distance"]
            elapsed = time.monotonic() - start
            # T is counted from the launch (the first control command, launcher_release_s),
            # which follows the MISSION trigger by ~0.5 s: the trigger pulse is issued first and
            # the bridge emits MISSION when the FC acknowledges it.
            if result.get("launcher_release_s") is not None:
                # DIAGNOSTIC (--attitude-trace): the simulator plugin's trace of the
                # attitude-continuity link, around the launch and again 12 s later (test builds
                # only). Writing it stalls the simulator's physics and IMU for 50-330 ms, i.e.
                # it is a sensor blackout in flight, so it is not done by default.
                since = elapsed - result["launcher_release_s"]
                attitude_trace = getattr(self.args, "attitude_trace", False)
                if attitude_trace and not attitude_dumped and since >= 5.0:
                    attitude_dumped = True
                    dump_attitude_trace(self.client, self.workdir)
                if attitude_trace and not attitude_dumped_late and since >= 12.0:
                    attitude_dumped_late = True
                    dump_attitude_trace(self.client, self.workdir, "_12s")
            launch = result.get("launcher_release_s")
            since_launch = None if launch is None else elapsed - launch
            while self.truth_snaps and since_launch is not None and since_launch >= self.truth_snaps[0][0]:
                # DIAGNOSTIC fault injection (plugin console command, test builds): the true
                # attitude turns in one step while the kinematics twist stays as it is.
                t_snap, roll, pitch, yaw = self.truth_snaps.pop(0)
                self.client.simRunConsoleCommand(
                    f"airsim.AttitudeSnap.{VEHICLE} {roll:.4f} {pitch:.4f} {yaw:.4f}")
                wall = time.time()   # after the command returned: the step is in the physics by now
                self.report["phases"].setdefault("truth_snaps", []).append(
                    {"at_s": t_snap, "done_s": since_launch, "since_trigger_s": elapsed, "wall": wall,
                     "roll_deg": roll, "pitch_deg": pitch, "yaw_deg": yaw, "height_m": height,
                     "distance_m": distance})
                log(f"DIAGNOSTIC: turned the true attitude by roll {roll:+.1f} pitch {pitch:+.1f} "
                    f"yaw {yaw:+.1f} deg at LAUNCH+{since_launch:.2f} s")
            while self.twist_freezes and since_launch is not None and since_launch >= self.twist_freezes[0][0]:
                # FAULT INJECTION (plugin console command, test builds): the simulator's IMU
                # reports a twist that stands still for a while while the body keeps turning -
                # for the attitude-increment chain. (The launch jams of 2026-11-26/27 looked like
                # this from the controller but were its own scheduler starving the gyro task.)
                t_frz, ms, attitude = self.twist_freezes.pop(0)
                self.client.simRunConsoleCommand(
                    f"airsim.TwistFreeze.{VEHICLE} {ms:g}" + (" attitude" if attitude else ""))
                wall = time.time()   # after the command returned: the freeze is on from now
                self.report["phases"].setdefault("twist_freezes", []).append(
                    {"at_s": t_frz, "done_s": since_launch, "since_trigger_s": elapsed, "wall": wall,
                     "ms": ms, "attitude": attitude, "height_m": height, "distance_m": distance})
                log(f"FAULT INJECTION: IMU twist frozen for {ms:g} ms"
                    f"{' (attitude too)' if attitude else ''} at LAUNCH+{since_launch:.2f} s")
            collision = self.client.simGetCollisionInfo(vehicle_name=VEHICLE)
            if (collision.has_collided and collision.time_stamp > launch_timestamp
                    and collision.object_name != TARGET
                    and not (collision.object_name.startswith("BFLauncher_") and height < 1)):
                self.hard_collision = True
                self.report["phases"]["collision"] = {
                    "object": collision.object_name, "time_s": elapsed, "position": state["pos"]}
                if self.rc is not None:
                    self.rc.set(trigger=joystick.RC_MIN_US,
                                arm=joystick.RC_MIN_US, throttle=1000, switch3=joystick.RC_MIN_US)
                else:
                    log("PILOT: collision detected - disarm now (AUX3 low)")
                raise RuntimeError(f"non-target collision with {collision.object_name}; emergency stop")
            if getattr(self.args, "launcher", False) and self.ros_iface.gimbal_quat is not None:
                error_deg = camera_target_error_degrees(
                    self.ros_iface.gimbal_quat,
                    tuple(t-p for t, p in zip(state["target_pos"], state["pos"])))
                result["peak_camera_error_deg"] = max(result.get("peak_camera_error_deg", 0), error_deg)
                if distance > 12:
                    result["peak_midcourse_camera_error_deg"] = max(
                        result.get("peak_midcourse_camera_error_deg", 0), error_deg)
                vertical_half_fov = math.degrees(math.atan(
                    math.tan(math.radians(self.args.hfov) / 2) * self.args.img_h / self.args.img_w))
                if distance > 12 and error_deg > vertical_half_fov + 3:
                    bad_view_since = bad_view_since or time.monotonic()
                    if time.monotonic() - bad_view_since > .5:
                        raise RuntimeError(f"MISSION camera points away from target: {error_deg:.1f} deg; "
                                           "ending engagement before blind flight")
                else:
                    bad_view_since = None
            if self.ros_iface.tracker_state != 2:
                lost_since = lost_since or time.monotonic()
                if time.monotonic() - lost_since >= 2.0:
                    log(f"target lost for 2 s; closest approach {self.min_distance:.2f} m")
                    result["outcome"] = "lost"
                    result["closest_distance_m"] = self.min_distance
                    result["duration_s"] = elapsed
                    return result
            else:
                lost_since = None
            if result["took_off"] and distance > self.min_distance + 8.0:
                # A kinetic pass ALWAYS reopens the range right after the closest approach
                # (~12 m/s through-pass); judge the hit from the closest approach itself, not
                # from the reopen event ordering - sampled, or interpolated where the samples
                # straddle it (pass_distance).
                hit_distance, source = self.pass_distance(self.min_distance, self.min_visual_distance)
                result["closest_visual_distance_m"] = self.min_visual_distance
                result["closest_distance_interp_m"], result["closest_time_interp_s"] = self.interp_cpa()
                result["duration_s"] = elapsed
                if hit_distance is not None and hit_distance <= HIT_DISTANCE:
                    # the simulator's own record of the strike, for the log only
                    contact = ("; the simulator records contact with the target"
                               if self.target_contact(launch_timestamp) else "")
                    log(f"INTERCEPT: closest approach {hit_distance:.2f} m "
                        f"({source}: sampled {self.min_distance:.2f} m, visual "
                        f"{fmt_or(self.min_visual_distance)} m, t+{elapsed:.1f}s{contact})")
                    result["outcome"] = "hit"
                    result["closest_distance_m"] = hit_distance
                    result["hit_source"] = source
                    return result
                log(f"missed pass: range reopened to {distance:.1f} m "
                    f"from {self.min_distance:.2f} m (visual "
                    f"{self.min_visual_distance if self.min_visual_distance is not None else float('nan'):.2f} m); "
                    f"ending engagement")
                result["outcome"] = "opening_range"
                result["closest_distance_m"] = self.min_distance
                return result
            # Stagnation watchdog: no closing progress for 20 s while tracking is
            # up means the guidance is circling/blind — end it and go home.
            if result["took_off"] and elapsed > 25:
                mark_time, mark_dist = progress_mark
                if self.min_distance is not None and mark_dist is not None \
                        and mark_dist - self.min_distance < 1.0 \
                        and time.monotonic() - mark_time >= 20:
                    raise RuntimeError(f"intercept stagnated at min distance "
                                       f"{self.min_distance:.1f} m for 20 s")
                if time.monotonic() - mark_time >= 20 or \
                        (self.min_distance is not None and mark_dist is not None
                         and mark_dist - self.min_distance >= 1.0):
                    progress_mark = (time.monotonic(), self.min_distance)
            hit_distance, source = self.pass_distance(self.min_distance, self.min_visual_distance)
            in_range = hit_distance is not None and hit_distance <= HIT_DISTANCE
            if in_range:
                # keep sampling past the first inside sample so the interpolated closest
                # approach is defined (the sampled value is the FIRST sample inside 1 m)
                if len(self.gt_hist) >= 6:
                    settle = time.monotonic() + 0.35
                    while time.monotonic() < settle:
                        self.sample()
                        time.sleep(0.03)
                result["closest_distance_interp_m"], result["closest_time_interp_s"] = self.interp_cpa()
                log(f"INTERCEPT: closest approach {hit_distance:.2f} m "
                    f"({source}: sampled {self.min_distance:.2f} m, interpolated "
                    f"{fmt_or(result['closest_distance_interp_m'])} m, "
                    f"visual {fmt_or(self.min_visual_distance)} m, t+{elapsed:.1f}s, "
                    f"height {height:.1f} m)")
                result["outcome"] = "hit"
                result["closest_distance_m"] = hit_distance
                result["hit_source"] = source
                result["closest_visual_distance_m"] = self.min_visual_distance
                result["duration_s"] = elapsed
                return result
            if self.ros_iface.mission_state is False and self.ros_iface.mission_active_since >= start:
                result["terminated_by_node"] = True
                outcome = ("hit" if hit_distance <= HIT_DISTANCE
                           else "lost")
                # A pilot DISMISS pulse cancelled the interception - deliberate
                # end, not a capability miss (same standing as user_rth).
                if self.ros_iface.trigger_seen("DISMISS", start):
                    outcome = "dismissed"
                log(f"mission terminated by interceptor: {outcome} "
                    f"(min distance {self.min_distance:.2f} m)")
                result["outcome"] = outcome
                result["closest_distance_m"] = self.min_distance
                result["duration_s"] = elapsed
                return result
            if self.ros_iface.mission_active_since < start and elapsed >= 5:
                raise RuntimeError("interceptor did not acknowledge the bridge MISSION")
            if not result["took_off"]:
                if height > 2.0:
                    result["took_off"] = True
                    self.airborne_timestamp = self.client.getMultirotorState(vehicle_name=VEHICLE).timestamp
                    log(f"airborne at t+{elapsed:.1f}s (height {height:.1f} m)")
                elif time.monotonic() > airborne_deadline:
                    raise RuntimeError("interceptor never took off after MISSION trigger")
            envelope = self.envelope_exceeded(state)
            if envelope:
                raise RuntimeError(f"safety envelope exceeded: horiz={envelope[0]:.0f} m "
                                   f"height={envelope[1]:.0f} m attitude={state['rpy'][:2]}")
            if elapsed >= next_log:
                log(f"t+{elapsed:5.1f}s alt {height:5.1f} m dist {distance:5.1f} m "
                    f"min {self.min_distance:5.1f} m tracker={self.ros_iface.tracker_state} "
                    f"mission={self.ros_iface.mission_state}")
                next_log += 5.0
            time.sleep(0.05)
        raise RuntimeError("mission timeout: intercept did not conclude")

    def stop_live_mission(self, settle=2.0):
        """Make sure no MISSION still owns the custom link before the RTH dial.
        The bridge normally ends the engagement itself (target lost / dismiss);
        when it has not, a second AUX4 pulse publishes DISMISS through the
        bridge's RC trigger latch."""
        if self.ros_iface is None:
            return
        deadline = time.monotonic() + settle
        while time.monotonic() < deadline:
            state = self.sample()
            if self.ros_iface.mission_state is not True and 58 not in state["modes"]:
                return
            time.sleep(0.1)
        log("MISSION still live before RTH; sending an AUX4 dismiss pulse")
        try:
            self.pulse_rc_trigger("DISMISS")
        except RuntimeError as exc:
            log(f"dismiss pulse unanswered ({exc}); dialing RTH anyway - the FC "
                "strips host authority the instant the rescue switch is active")
        deadline = time.monotonic() + 3.0
        while time.monotonic() < deadline:
            state = self.sample()
            if self.ros_iface.mission_state is not True and 58 not in state["modes"]:
                return
            time.sleep(0.1)

    def rth_diagnostics(self):
        """One-line FC state for RTH failure messages: dial as mirrored by the
        FC, GPS fix, and the custom-link uplink counters."""
        diag = self.link_diag or {}
        return (f"dial={self.rc_channel('mode6')}us gps_fix={diag.get('gps_fix')} "
                f"sats={diag.get('gps_sats')} cl_frames={diag.get('frames')} "
                f"cl_env={diag.get('env')} cl_imu={diag.get('imu')} "
                f"cl_ringdrop={diag.get('ringdrop')} "
                f"nav={diag.get('navstate')} abort={diag.get('abort')}")

    def rescue_degraded(self, state):
        """The ENABLE_RESCUE_PLAN no-GPS-fix degrade: the rescue plan cannot
        stage without STATE(GPS_FIX), so the switch flies the designed
        altitude-only rescue descent instead - ARM+ANGLE+ALTHOLD with the dial
        latched in the rescue detent (a combination impossible from the dial's
        disjoint aux ranges otherwise)."""
        dial = self.rc_channel("mode6")
        return (dial or 0) >= RC_DIAL_RTH_US and set(state["modes"]) == {0, 1, 3}

    def on_the_ground(self):
        """Armed for a mission it never flew: nothing holds it on a launcher, no takeoff has been
        seen (airborne_timestamp is unset) and the craft is within half a metre of the launch
        origin's height. A failure after the arming and before the takeoff - the post-arm yaw
        check, a lock lost in the hover - leaves such a craft, and then there is nothing to
        return. The one-key RTH of 2026-12-16 asked the firmware for a rescue anyway and
        reported "GPS Rescue controller did not engage" as an RTH FAIL (2 of 4 hover flights
        that had already been aborted) although the cleanup disarms the craft where it stands.

        Decided by the height alone, never by craft_airborne(): that answers "safe to disarm"
        (armed and above 2.5 m), and a craft that did leave the ground and sits lower - an RC
        takeoff that stopped at 2 m - still gets its return requested as before (the firmware
        flies the rescue once the throttle has passed 15 % since the arming). A craft the pilot
        flew and landed without a MISSION (interactive) is on the ground too: nothing to
        return, and the message says so by its height."""
        if self.launcher is not None or self.airborne_timestamp is not None or self.origin is None:
            return False
        try:
            height = self.origin[2] - self.gt()["pos"][2]
        except Exception:            # noqa: BLE001 - an unreadable state is no verdict: return as before
            return False
        return height < 0.5

    def return_home(self, dial_engaged=False):
        """One-key RTH. dial_engaged: the pilot's own mode dial already selected
        GPS Rescue (interactive); otherwise the script drives its RC stream."""
        self.stage = "rth"
        if self.on_the_ground():
            log("nothing to return: the craft is on the ground; the cleanup disarms it")
            self.stop_live_mission()
            self.report["phases"]["rth"] = {"outcome": "not-launched-home", "reason": "on the ground"}
            return
        if self.launcher is not None and not self.launcher.released and self.launcher.pivot is not None:
            if self.rc is not None:
                self.rc.set(arm=joystick.RC_MIN_US, throttle=1000)
            else:
                log("launcher never released; disarm via the AUX3 switch when done")
            self.report["phases"]["rth"] = {"outcome": "not-launched-home"}
            return
        self.stop_live_mission()
        if not dial_engaged:
            if self.rc is None:
                raise RuntimeError("automated RTH requires an RC stream")
            self.rc.set(roll=1500, pitch=1500, yaw=1500, trigger=joystick.RC_MIN_US,
                        mode6=joystick.MODE6_VALUES_US[5])
            log("one-key RTH requested through simulated AUX1 sixth detent")
        else:
            log("one-key RTH engaged (pilot AUX1 sixth detent)")
        time.sleep(0.2)
        try:
            state = self.wait("GPS Rescue controller engaged",
                              lambda s: rescue_controller(s["modes"]) is not None
                              and 58 not in s["modes"], timeout=20)
        except AssertionError:
            state = self.sample()
            self.poll_link_diagnostics(min_age=0.0)
            if 0 not in state["modes"]:
                log("drone already disarmed before RTH engaged; nothing to return")
                raise RuntimeError("disarmed before RTH could engage") from None
            if self.rescue_degraded(state):
                log(f"RTH DEGRADED: GPS fix lost at the FC ({self.rth_diagnostics()}); "
                    "rescue plan cannot stage - firmware flying the altitude-only "
                    "rescue descent (lands at the current position, no homing)")
                return self.supervise_degraded_rth(time.monotonic())
            raise AssertionError(
                f"GPS Rescue controller did not engage; {self.rth_diagnostics()}") from None
        return self.supervise_rth_return(time.monotonic())

    def end_without_return(self):
        """--no-return: the end of a flight that tunes the interceptor's control in the simulator.
        The engagement over, the craft is not flown home: MISSION is taken off the link, the
        sticks are centred with the throttle low, and the craft comes down where it is. Once it
        has been still for a second it is disarmed through the RC stream and the disarm
        confirmed, as the cleanup does for a craft on the ground: the simulator's rotors take the
        FC's last motor frame and keep it, so a flight that ends with the motors turning leaves a
        craft that sinks at a walk, and the next flight's launch check fails (2026-12-18). The
        return is recorded as skipped; nothing about it is judged. A craft that has not come
        down within the wait - NO_RETURN_WAIT_S, or its height over NO_RETURN_DESCENT_M_S plus
        10 s when it ends high (a hover handover descends under alt-hold at 5 m/s from 80 m) - is
        disarmed anyway, and that is a failed return, not a skipped one. A craft on the ground
        or never released ends as in return_home."""
        self.stage = "rth"
        if self.on_the_ground():
            log("nothing to return: the craft is on the ground; the cleanup disarms it")
            self.stop_live_mission()
            self.report["phases"]["rth"] = {"outcome": "not-launched-home", "reason": "on the ground"}
            return
        if self.launcher is not None and not self.launcher.released and self.launcher.pivot is not None:
            if self.rc is not None:
                self.rc.set(arm=joystick.RC_MIN_US, throttle=1000)
            self.report["phases"]["rth"] = {"outcome": "not-launched-home"}
            return
        self.stop_live_mission()
        if self.rc is None:
            raise RuntimeError("--no-return needs the RC stream")
        self.rc.set(roll=1500, pitch=1500, yaw=1500, throttle=1000, trigger=joystick.RC_MIN_US)
        try:
            height = max(0.0, self.origin[2] - self.gt()["pos"][2])
        except Exception:            # noqa: BLE001 - an unreadable height leaves the floor
            height = 0.0
        wait_s = max(NO_RETURN_WAIT_S, height / NO_RETURN_DESCENT_M_S + 10.0)
        log("return skipped (--no-return): MISSION off, throttle low; the craft is left to come down")
        began, still_since = time.monotonic(), None
        while time.monotonic() - began < wait_s:
            state = self.sample()
            self.check_not_diverged(state)    # as the return supervisions do
            if 0 not in state["modes"]:          # the bridge's collision stop, a failsafe: down already
                break
            if math.hypot(*state["vel"]) < NO_RETURN_REST_M_S:
                still_since = still_since or time.monotonic()
                if time.monotonic() - still_since >= 1.0:
                    break
            else:
                still_since = None
            time.sleep(0.1)
        came_down_s = time.monotonic() - began
        armed = 0 in self.modes()[0]
        at_rest = not armed or (still_since is not None and time.monotonic() - still_since >= 1.0)
        if armed:
            self.rc.set(arm=joystick.RC_MIN_US, throttle=1000, yaw=1500,
                        trigger=joystick.RC_MIN_US, switch3=joystick.RC_MIN_US)
            self.rc.set_mode("ACRO")
            deadline = time.monotonic() + 5.0
            while 0 in self.modes()[0]:
                if time.monotonic() >= deadline:
                    raise RuntimeError("FC did not confirm the --no-return disarm")
                time.sleep(0.05)
        if not at_rest:
            self.report["phases"]["rth"] = {"outcome": "failed", "reason": "--no-return",
                                            "down_s": round(came_down_s, 1)}
            raise RuntimeError(f"--no-return: the craft had not come down within {wait_s:.0f} s "
                               "and was disarmed in the air")
        log(f"craft disarmed {came_down_s:.1f} s after the engagement (return skipped)")
        self.report["phases"]["rth"] = {"outcome": "skipped", "reason": "--no-return",
                                        "down_s": round(came_down_s, 1)}

    def supervise_rth_return(self, start):
        """Homing supervision: watch the rescue fly home, land and auto-disarm."""
        quality = ReturnFlightMetrics()
        rth_report = {"quality": {}}
        self.report["phases"]["rth"] = rth_report
        closest = None
        ground_contact = False
        ground_contact_info = None
        next_log = 0.0
        lost_controller_since = None
        disarm_since = start  # previous poll before a disarm observation
        while time.monotonic() - start < RTH_WAIT:
            state = self.sample()
            if rescue_controller(state["modes"]) is None and 0 in state["modes"]:
                lost_controller_since = lost_controller_since or time.monotonic()
                navstate = (self.link_diag or {}).get("navstate") or 0
                descent_latched = bool(navstate & 0x40)
                # The firmware's bounded recovery re-stages the rescue plan for
                # up to two aborts (1 s dwell + healthy fix/XY estimate). While
                # the altitude-only descent latch (navstate 0x40) is flying,
                # the craft is under supervised control, not blind flight: wait
                # out the recovery window, then supervise the degraded landing
                # (which itself hands back if the fix recovers mid-descent).
                blind_limit = 6.0 if descent_latched else 2.0
                if time.monotonic() - lost_controller_since > blind_limit:
                    if descent_latched:
                        log("RTH controller lost with descent latched; "
                            "supervising the degraded landing")
                        return self.supervise_degraded_rth(time.monotonic())
                    raise RuntimeError("GPS Rescue aborted; stopping instead of continuing blind flight")
            else:
                lost_controller_since = None
            distance = math.hypot(state["pos"][0] - self.origin[0],
                                  state["pos"][1] - self.origin[1])
            closest = distance if closest is None else min(closest, distance)
            height = self.origin[2] - state["pos"][2]
            velocity = math.hypot(*state["vel"])
            self.check_not_diverged(state)
            quality.update(time.monotonic() - start,
                           tuple(p - o for p, o in zip(state["pos"][:2], self.origin[:2])),
                           state["vel"], state["rpy"])
            rth_report["quality"] = quality.summary()
            collision = self.client.simGetCollisionInfo(vehicle_name=VEHICLE)
            # Reported, not required: the simulator does not register every gentle touchdown
            # (2026-12-07, a hover flight that settled on its home pad with has_collided False).
            contact_at_home = (
                self.airborne_timestamp is not None
                and collision.has_collided
                and collision.time_stamp > self.airborne_timestamp
                and collision.normal.z_val < -0.5
                and math.hypot(collision.position.x_val - self.origin[0],
                               collision.position.y_val - self.origin[1]) <= RTH_LANDING_RADIUS_M
                and -RTH_LANDING_HEIGHT_M[1] <= collision.position.z_val - self.origin[2]
                <= -RTH_LANDING_HEIGHT_M[0])
            if contact_at_home:
                ground_contact = True
                ground_contact_info = {
                    "object": collision.object_name, "timestamp_ns": collision.time_stamp,
                    "position_ned_m": (collision.position.x_val, collision.position.y_val,
                                       collision.position.z_val)}
            if time.monotonic() - start >= next_log:
                log(f"RTH t+{time.monotonic() - start:5.1f}s home {distance:5.1f} m "
                    f"alt {height:5.1f} m |v| {velocity:4.1f} m/s modes={state['modes']}")
                next_log += 5.0
            if 0 not in state["modes"]:
                if landed_at_home(distance, height, velocity):
                    # 落地上锁边沿必须让桥自动发布 tracker OFF（与 RTH 开头的
                    # 手动 OFF 区分：只认上锁前一个轮询之后收到的帧）。
                    if not self.wait_for_trigger("OFF", disarm_since, 5.0):
                        raise RuntimeError("disarm edge did not auto-publish "
                                           "/fpv/tracker_trigger OFF (bridge)")
                    # At rest within the landing radius is what the disarm edge shows; a craft
                    # that was cut off in the air there is still falling, so watch it settle.
                    settled, z_settled = self.settled_after_disarm(state["pos"][2])
                    if not settled:
                        raise RuntimeError(
                            f"disarmed in the air {distance:.1f} m from home at height {height:.1f} m "
                            f"and fell {state['pos'][2] - z_settled:.1f} m")
                    log(f"RTH complete: home {distance:.1f} m, |v| {velocity:.2f} m/s, disarmed "
                        "(tracker auto-OFF confirmed)")
                    self.report["phases"]["rth"] = {
                        "outcome": "returned", "home_distance_m": distance,
                        "height_m": height, "speed_m_s": velocity,
                        "landing_radius_m": RTH_LANDING_RADIUS_M,
                        "auto_disarmed": True, "ground_contact": ground_contact,
                        "ground_contact_info": ground_contact_info,
                        "disarm_trigger_off": True,
                        "quality": quality.summary(),
                        "duration_s": time.monotonic() - start}
                    return
                raise RuntimeError(f"disarmed before home landing (landed means at rest within "
                                   f"{RTH_LANDING_RADIUS_M:.1f} m of home, on the ground): "
                                   f"home={distance:.1f} m height={height:.1f} m speed={velocity:.2f} m/s")
            disarm_since = time.monotonic()
            time.sleep(0.2)
        raise RuntimeError(f"RTH did not conclude (closest home distance {closest:.1f} m)")

    def settled_after_disarm(self, z_at_disarm):
        """(settled, z now): a craft that disarmed on a surface stays within 0.3 m of its
        altitude for the next polls; one that disarmed in the air falls."""
        for _ in range(RTH_SETTLE_SAMPLES):
            time.sleep(0.1)
            state = self.sample()
            if abs(state["pos"][2] - z_at_disarm) > 0.3:
                return False, state["pos"][2]
        return True, z_at_disarm

    def check_not_diverged(self, state):
        """Both return supervisions end at once when the simulator's state has blown up
        (DIVERGED_SPEED_M_S): there is nothing left to fly home."""
        velocity = math.hypot(*state["vel"])
        if velocity > DIVERGED_SPEED_M_S:
            distance = math.hypot(state["pos"][0] - self.origin[0], state["pos"][1] - self.origin[1])
            raise RuntimeError(f"simulator physics diverged (|v| {velocity:.3g} m/s, "
                               f"{distance:.3g} m from home): nothing is left to fly home")

    def supervise_degraded_rth(self, start):
        """Supervise the no-GPS-fix degrade descent. The firmware lands the
        craft where it is and auto-disarms; the mission reports a safe
        degraded landing (not a return home). If the GPS fix recovers
        mid-descent the firmware's staging retry engages the real rescue -
        hand back to the homing supervision."""
        rth_report = {"outcome": "degraded", "quality": {}}
        self.report["phases"]["rth"] = rth_report
        ground_contact_info = None
        next_log = 0.0
        disarm_since = start  # previous poll before a disarm observation
        while time.monotonic() - start < RTH_WAIT:
            state = self.sample()
            self.check_not_diverged(state)
            self.poll_link_diagnostics(min_age=1.0)
            if rescue_controller(state["modes"]) is not None and 58 not in state["modes"]:
                log("GPS fix recovered mid-descent: rescue controller engaged; "
                    "resuming homing supervision")
                return self.supervise_rth_return(time.monotonic())
            if 0 not in state["modes"]:
                height = self.origin[2] - state["pos"][2]
                velocity = math.hypot(*state["vel"])
                distance = math.hypot(state["pos"][0] - self.origin[0],
                                      state["pos"][1] - self.origin[1])
                if height < 1.5 and velocity < 1.0:
                    if not self.wait_for_trigger("OFF", disarm_since, 5.0):
                        raise RuntimeError("degraded-landing disarm edge did not auto-publish "
                                           "/fpv/tracker_trigger OFF (bridge)")
                    log(f"RTH degraded landing complete: {distance:.1f} m from home, "
                        f"|v| {velocity:.2f} m/s, disarmed (tracker auto-OFF confirmed)")
                    rth_report.update({
                        "outcome": "degraded-landed", "home_distance_m": distance,
                        "height_m": height, "speed_m_s": velocity,
                        "auto_disarmed": True, "disarm_trigger_off": True,
                        "diagnostics": self.rth_diagnostics(),
                        "duration_s": time.monotonic() - start})
                    return
                raise RuntimeError(f"disarmed mid-air during degraded descent: "
                                   f"height={height:.1f} m |v|={velocity:.2f} m/s; "
                                   f"{self.rth_diagnostics()}")
            height = self.origin[2] - state["pos"][2]
            velocity = math.hypot(*state["vel"])
            collision = self.client.simGetCollisionInfo(vehicle_name=VEHICLE)
            if (collision.has_collided and collision.time_stamp > (self.airborne_timestamp or 0)
                    and collision.normal.z_val < -0.5):
                ground_contact_info = {
                    "object": collision.object_name, "timestamp_ns": collision.time_stamp,
                    "position_ned_m": (collision.position.x_val, collision.position.y_val,
                                       collision.position.z_val)}
            if time.monotonic() - start >= next_log:
                log(f"RTH(degraded) t+{time.monotonic() - start:5.1f}s "
                    f"alt {height:5.1f} m |v| {velocity:4.1f} m/s modes={state['modes']} "
                    f"({self.rth_diagnostics()})")
                next_log += 5.0
            disarm_since = time.monotonic()
            time.sleep(0.2)
        raise RuntimeError(f"degraded rescue descent did not conclude "
                            f"({self.rth_diagnostics()})")

    # ------------------------------------------------------------ interactive

    def interactive_armed(self, state, since=None):
        """Verify the pilot-switch arm path end to end (props up + bridge ON).

        `since` anchors the ON-trigger wait. It must be the last sample time
        the craft was observed DISarmed: the bridge publishes ON at the
        physical arm edge, which can precede this loop's (much slower)
        detection of the armed mode — anchoring at detection time would miss
        an already-delivered ON frame."""
        arm_since = time.monotonic() if since is None else since
        height = self.origin[2] - state["pos"][2]
        log(f"pilot armed {'at {:.1f} m altitude'.format(height) if height > 2 else 'on the ground'} "
            "(props spinning)")
        self.verify_arm_edge(state, arm_since)
        if self.launcher is None and height <= 2:
            log("take off and hover above 2 m on sticks (ANGLE recommended), "
                "then hold AUX4 >=0.5 s to launch MISSION")
        else:
            log("hold AUX4 >=0.5 s to launch MISSION")

    def supervise_interactive_mission(self):
        """A MISSION trigger frame arrived (pilot AUX4 pulse through the
        bridge): supervise the engagement with the standard watchdogs; the
        RTH dial aborts it mid-flight. The bridge already engaged OFFBOARD."""
        state = self.sample()
        height = self.origin[2] - state["pos"][2]
        if self.launcher is None and height < 2.0:
            log("WARNING: MISSION triggered below 2 m - ground-launch guidance "
                "can trip the interceptor's collision detector; hover above 2 m "
                "before triggering")
        log("supervising MISSION (pilot AUX4 pulse; bridge engaged OFFBOARD)")
        result = self.run_intercept(trigger_mission=False, abort=self.rth_dial_active)
        self.report["phases"].setdefault("interactive_missions", []).append(result)
        log(f"MISSION finished: outcome={result['outcome']} "
            f"closest={result.get('closest_distance_m')}")

    def interactive_return_home(self):
        """Dial detent 6 strips host authority in the FC; observe the return."""
        if self.launcher is not None and not self.launcher.released and self.launcher.pivot is not None:
            log("RTH skipped: launcher never released (nothing airborne)")
            self.report["phases"]["rth"] = {"outcome": "not-launched-home"}
            return
        if self.on_the_ground():
            log("RTH skipped: the craft is on the ground - disarm via the AUX3 switch when done")
            self.report["phases"]["rth"] = {"outcome": "not-launched-home", "reason": "on the ground"}
            return
        log("pilot one-key RTH: dial detent 6 (GPS Rescue engaged by the FC)")
        self.return_home(dial_engaged=True)

    def interactive_mission(self):
        """Pilot-in-the-loop session: AUX3 arming is watched on the FC status,
        MISSION start/stop pulses arrive as tracker_trigger frames from the
        bridge, and the AUX1 dial's sixth detent requests one-key RTH."""
        self.stage = "interactive"
        for line in INTERACTIVE_CONTROLS:
            log(line)
        self.report["phases"]["interactive"] = {
            "controls": "AUX3 arm, AUX4 MISSION pulse, AUX1 detent-6 RTH",
            "started_s": round(time.monotonic() - self.t0, 1)}
        deadline = time.monotonic() + self.args.interactive_timeout
        armed_prev = None  # seeded by the first sample; pre-session arming needs a re-arm cycle
        awaiting_rearm = False  # pre-session arming: first disarm re-arms instead of ending
        unarmed_since = time.monotonic()  # last sample observed DISarmed
        warned_no_rc = False
        warned_dial_blocks_arming = False
        mission_mark = time.monotonic()   # MISSION frames older than this: seen
        restart_mark = 0.0                # last unexpected OFF already reported
        try:
            while time.monotonic() < deadline:
                state = self.sample()
                sampled_at = time.monotonic()
                rth_dial = self.rth_dial_active()
                if self.ros_iface.rc_in is None:
                    if not warned_no_rc:
                        warned_no_rc = True
                        log("no RC mirror on /mavros/rc/in yet - is the joystick "
                            "bridge streaming UDP 9004?")
                else:
                    warned_no_rc = False
                armed = 0 in state["modes"]
                if armed_prev is None:
                    armed_prev = armed
                    if armed:
                        awaiting_rearm = True
                        log("craft already armed when the interactive session "
                            "started - disarm (AUX3), then arm again so the "
                            "arm-edge tracker ON trigger can be verified")
                elif armed and not armed_prev:
                    self.interactive_armed(state, unarmed_since)
                elif not armed and armed_prev:
                    height = self.origin[2] - state["pos"][2]
                    if height > 2.0:
                        raise RuntimeError(f"pilot disarmed in flight at {height:.1f} m "
                                           "(motors stopped)")
                    if awaiting_rearm:
                        awaiting_rearm = False
                        log("disarmed after pre-session arming - arm again "
                            "(AUX3) to start the verified session")
                    else:
                        log(f"pilot disarmed on the ground ({height:.1f} m); "
                            "interactive session complete")
                        break
                elif rth_dial and not armed and not warned_dial_blocks_arming:
                    warned_dial_blocks_arming = True
                    log("dial sits on detent 6 (GPS Rescue) - move it back to "
                        "ACRO/ANGLE before arming")
                if armed and rth_dial:
                    self.interactive_return_home()
                    break
                if armed and self.ros_iface.trigger_seen("MISSION", mission_mark):
                    mission_mark = time.monotonic()
                    self.supervise_interactive_mission()
                    armed_prev = armed
                    continue
                triggers = self.ros_iface.triggers
                if (armed and triggers and triggers[-1][1] == "OFF"
                        and triggers[-1][0] > restart_mark
                        and self.ros_iface.mission_state is not True):
                    restart_mark = triggers[-1][0]
                    log("tracker stopped unexpectedly; land and re-arm to restart "
                        "vision through the bridge (no host trigger override)")
                if not armed:
                    unarmed_since = sampled_at
                armed_prev = armed
                envelope = self.envelope_exceeded(state)
                if envelope:
                    raise RuntimeError(f"safety envelope exceeded: "
                                       f"horiz={envelope[0]:.0f} m "
                                       f"height={envelope[1]:.0f} m "
                                       f"attitude={state['rpy'][:2]}")
                time.sleep(0.05)
            else:
                raise TimeoutError("interactive session timed out; "
                                   "raise --interactive-timeout")
        except KeyboardInterrupt:
            log("interactive session ended by user (Ctrl-C)")

    def craft_airborne(self):
        """Armed and more than 2.5 m above the launch origin.

        Deliberately not read through sample(): that raises as soon as a supervised process
        has died, and the exception was swallowed here, so a dead balloon script made cleanup
        take the grounded branch and disarm a craft that was still flying (2026-12-04).

        A simulator state that has blown up (speed beyond any flight) is not a flying craft
        whatever it reads: there is nothing to wait for, so cleanup disarms at once instead of
        cutting RC and waiting 90 s for a failsafe landing (2026-12-07)."""
        state = self.gt()
        modes, _ = self.modes()
        if math.hypot(*state["vel"]) > DIVERGED_SPEED_M_S:
            return False
        return 0 in modes and self.origin[2] - state["pos"][2] > 2.5

    def teardown(self, error=None):
        stage_reached = self.stage
        self.stage = "cleanup"
        if self.armed_once:
            # DIAGNOSTIC: whatever ended the flight, keep the simulator plugin's last 30 s of
            # the attitude-continuity link (a launch that failed before the +5 s dump above).
            with contextlib.suppress(Exception):
                dump_attitude_trace(self.client, self.workdir, "_final")
        if self.rc is not None:
            airborne = False
            if self.armed_once and self.origin is not None:
                with contextlib.suppress(Exception):
                    airborne = self.craft_airborne()
            try:
                if airborne:
                    # Never force-disarm a craft that is still flying: cutting the
                    # RC stream engages the configured failsafe AUTO-LAND instead.
                    log("teardown: craft airborne - cutting RC for failsafe AUTO-LAND")
                    self.rc.close()
                    landed = False
                    deadline = time.monotonic() + 90.0
                    while time.monotonic() < deadline:
                        state = self.sample()
                        if 0 not in state["modes"] and \
                                self.origin[2] - state["pos"][2] < 1.5:
                            landed = True
                            break
                        time.sleep(0.2)
                    if not landed:
                        log("WARNING: failsafe landing did not conclude within 90 s; "
                            "continuing cleanup with the craft possibly airborne")
                else:
                    self.rc.set(arm=joystick.RC_MIN_US, throttle=1000, yaw=1500,
                                trigger=joystick.RC_MIN_US, switch3=joystick.RC_MIN_US)
                    self.rc.set_mode("ACRO")
                    if self.sitl is not None and self.sitl.poll() is None:
                        deadline = time.monotonic() + 5.0
                        while 0 in self.modes()[0]:
                            if time.monotonic() >= deadline:
                                raise RuntimeError("FC did not confirm cleanup RC disarm")
                            time.sleep(.05)
            except Exception as exc:
                log(f"RC cleanup failed: {exc}")
                error = error or exc
        if self.launcher is not None and not self.launcher.released and self.launcher.pivot is not None:
            try:
                self.launcher.release()
                self.launcher.stow()
                position = (*self.launcher.pivot[:2], self.launcher.pivot[2]-self.launcher.MOUNT_OFFSET)
                self.launcher.set_vehicle_pose(position, quaternion_rpy(0, 0, self.launcher.heading))
            except Exception as exc:
                log(f"launcher cleanup failed: {exc}")
                error = error or exc
        if self.armed_once:
            with contextlib.suppress(Exception):
                self.client.enableApiControl(False, vehicle_name=VEHICLE)
        time.sleep(0.5)
        for process in reversed(self.processes):
            try:
                process.stop()
            except Exception as exc:
                log(f"{process.name} cleanup failed: {exc}")
                error = error or exc
        if self.world_ready and self.balloon is not None:
            try:
                park_target(self.client)
                self.report["phases"]["target_cleanup"] = {"parked": True, "api_control": False}
            except Exception as exc:
                log(f"target cleanup failed: {exc}")
                self.report["phases"]["target_cleanup"] = {"parked": False, "error": str(exc)}
                error = error or exc
        if self.rc is not None:
            with contextlib.suppress(Exception):
                self.rc.close()
        if self.sitl is not None:
            control.stop_process(self.sitl)
        with contextlib.suppress(Exception):
            rclpy.shutdown()
        if self.trajectory_file:
            self.trajectory_file.close()
        if self.client is not None:
            try:
                self.client.client.close()
            except Exception as exc:
                log(f"AirSim client cleanup failed: {exc}")
                error = error or exc
        if error is not None:
            self.report["passed"] = False
        self.report["error"] = str(error) if error else None
        self.report["min_distance"] = self.min_distance
        self.report["stage_reached"] = stage_reached
        if self.workdir is not None and self.workdir.is_dir():
            with open(self.workdir / "report.json", "w") as f:
                json.dump(self.report, f, indent=2)
            log(f"report: {self.workdir}/report.json (error={error})")

    def run(self):
        self.t0 = time.monotonic()
        error = None
        try:
            self.preflight()
            if self.args.balloon_script:
                # Start balloon deployment immediately once world/origin are ready so it runs
                # in parallel with SITL and ROS startup rather than blocking sequentially afterward.
                self.start_balloon()
            else:
                log("external balloon; skipping balloon launch")
            self.start_sitl()
            if self.balloon is not None:
                self.balloon.check_running()
            self.start_ros()
            if self.balloon is not None:
                self.wait_balloon()
            self.align_ground_yaw()
            self.calibrate_gimbal_aim()
            if self.launcher is not None:
                self.check_launcher_clearance()
            if self.args.aim_only:
                self.start_tracking(preview=True)
                self.report["phases"]["aim_check"] = {"passed": True}
            elif self.args.interactive:
                self.interactive_mission()
            else:
                self.arm_fc()
                self.post_arm_yaw_check()
                self.start_tracking()
                if self.launcher is None:
                    self.hover_handover()
                result = self.run_intercept()
                self.report["phases"]["intercept"] = result
        except Exception as exc:  # noqa: BLE001 - reported and re-raised after teardown
            error = exc
            log(f"FAIL: {exc}")
        finally:
            if self.args.interactive:
                # The pilot owns recovery (dial detent 6); the script must not
                # grab the RC stream it never had to attempt an automatic RTH.
                if self.armed_once and error is not None and not self.hard_collision:
                    log("PILOT ADVISORY: script exits after a failure with motors "
                        "possibly spinning - take control or dial detent 6 for RTH")
                self.report["check_type"] = "interactive"
                self.report["passed"] = interactive_passed(self.report["phases"], error)
            else:
                if self.armed_once and not self.hard_collision:
                    try:
                        if getattr(self.args, "no_return", False):
                            self.end_without_return()
                        else:
                            self.return_home()
                    except Exception as exc:
                        log(f"RTH FAIL: {exc}")
                        self.report["phases"]["rth"] = {"outcome": "failed", "error": str(exc)}
                        error = error or exc
                    if self.balloon is not None and self.balloon.exited() is not None:
                        # The return may have been flown without the balloon script (sample()
                        # stops supervising it once the engagement is over): its exit, even if
                        # no sample saw it happen, is still this run's error.
                        error = error or RuntimeError(
                            f"balloon exited early (code {self.balloon.exited()}); "
                            f"log={self.balloon.log_path}")
                else:
                    log("collision emergency stop; RTH inhibited" if self.hard_collision
                        else "never armed; skipping RTH")
                self.report["check_type"] = "aim-only" if self.args.aim_only else "intercept"
                self.report["passed"] = (
                    error is None and self.report["phases"].get("aim_check", {}).get("passed", False)
                    if self.args.aim_only else mission_passed(self.report["phases"], error))
            self.teardown(error)
        return 0 if self.report.get("passed") else 1


# Extra Betaflight CLI lines, provisioned after everything the mission writes itself (the last
# line wins): the flight controller profile of one flight or a test condition, e.g. the real
# vehicle's --fc-cli "feature -AIRMODE", a custom mixer, or --fc-cli "set blackbox_device =
# VIRTUAL". Configuration commands only: "defaults" would erase the tuned simulation EEPROM the
# mission clones, and anything that only prints is not a profile.
FC_CLI_COMMANDS = ("feature", "set", "aux", "map", "mmix", "mixer")


def normalize_fc_cli(values):
    """--fc-cli (or the YAML config's `fc_cli`) as the CLI lines the SITL is provisioned with."""
    lines = []
    for value in (values,) if isinstance(values, str) else values:
        line = " ".join(str(value).split())
        if not line:
            raise ValueError("--fc-cli lines must not be empty")
        if line.split(" ", 1)[0].lower() not in FC_CLI_COMMANDS:
            raise ValueError(f"--fc-cli accepts only {'/'.join(FC_CLI_COMMANDS)} lines, "
                             f"not {line!r}")
        lines.append(line)
    return lines


RATE_PID_LINE = re.compile(r"set ([pid])_(roll|pitch|yaw)\s*=\s*(\d+)$")   # with or without spaces


def expected_rate_pid(lines):
    """Roll/pitch/yaw P, I, D in MSP_PID order: the rate gains the `set` lines leave in force
    (a later line of the profile wins), which --fc-cli may have changed from SITL_CONFIG_BASE."""
    gains = {}
    for line in lines:
        match = RATE_PID_LINE.fullmatch(" ".join(line.split()))
        if match:
            gains[match[1], match[2]] = int(match[3])
    return [gains[term, axis] for axis in ("roll", "pitch", "yaw") for term in "pid"]


def load_yaml_config(path, parser):
    """Load and validate flat argparse destination names from YAML."""
    try:
        data = yaml.safe_load(path.expanduser().read_text())
    except (OSError, UnicodeError, yaml.YAMLError) as exc:
        raise ValueError(f"cannot read YAML config {path}: {exc}") from exc
    if data is None:
        return {}
    if not isinstance(data, dict):
        raise ValueError("YAML config root must be a mapping of option names to values")

    actions = {action.dest: action for action in parser._actions
               if action.dest not in ("config", "help")}
    unknown = set(data) - set(actions)
    if unknown:
        names = ', '.join(sorted(map(repr, unknown)))
        raise ValueError(f"unknown YAML config option(s): {names}")
    converted = {}
    for name, value in data.items():
        action = actions[name]
        if value is None:
            if action.default is not None and name != "balloon_script":
                raise ValueError(f"invalid YAML value for {name}: null")
        else:
            if isinstance(action, argparse.BooleanOptionalAction):
                valid = type(value) is bool
            elif isinstance(action, (argparse._StoreTrueAction, argparse._StoreFalseAction)):
                valid = type(value) is bool        # --no-return, --attitude-trace: never a quoted "false"
            elif action.type is int:
                valid = type(value) is int
            elif action.type is float:
                valid = type(value) in (int, float)
            elif name == "fc_cli":
                # a repeatable option: one line, or a list of them
                valid = isinstance(value, str) or (
                    isinstance(value, list) and all(isinstance(item, str) for item in value))
            else:
                valid = isinstance(value, str)
            if valid and name == "fc_cli" and isinstance(value, str):
                value = [value]
            if not valid:
                raise ValueError(f"invalid YAML value for {name}: {value!r}")
            if action.type is not None:
                try:
                    value = action.type(value)
                except (TypeError, ValueError, OverflowError) as exc:
                    raise ValueError(f"invalid YAML value for {name}: {value!r}") from exc
            if isinstance(value, float) and not math.isfinite(value):
                raise ValueError(f"invalid YAML value for {name}: must be finite")
            if action.choices is not None and value not in action.choices:
                raise ValueError(f"invalid YAML value for {name}: {value!r}; "
                                 f"choose from {action.choices}")
        converted[name] = value
    return converted


def parse_arguments(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=None,
                        help="optional YAML config; explicit CLI options override it")
    parser.add_argument("--binary", type=Path, default=None,
                        help="betaflight_SITL.elf to run")
    parser.add_argument("--eeprom", type=Path, default=Path("eeprom.bin"),
                        help="clone the tuned simulation EEPROM into the run directory")
    parser.add_argument("--ros-ws", type=Path, default=Path("/media/nick/data/workspace/fpv_ws"))
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--rpc-port", type=int, default=41451)
    parser.add_argument("--rpc-wait", type=float, default=30,
                        help="bounded wait for UE/AirSim RPC startup (seconds; never restarts UE)")
    parser.add_argument("--workdir", help="artifact directory (default /tmp/bf_intercept_<pid>)")
    parser.add_argument("--balloon-script", type=lambda value: Path(value) if value else None,
                        default=Path(__file__).resolve().parent / "airsim_balloon_target.py",
                        help="balloon motion script; empty string to skip (external balloon)")
    parser.add_argument("--balloon-x", type=float, default=60.0)
    parser.add_argument("--balloon-y", type=float, default=36.0)
    parser.add_argument("--balloon-z", type=float, default=-45.0)
    parser.add_argument("--balloon-motion", choices=("hover", "orbit"), default="hover")
    parser.add_argument("--balloon-orbit-radius", type=float, default=5.0,
                        help="dynamic target circle radius about balloon-x/y/z (m)")
    parser.add_argument("--balloon-orbit-speed", type=float, default=1.5,
                        help="dynamic target tangential speed (m/s)")
    parser.add_argument("--face-target", action=argparse.BooleanOptionalAction, default=False,
                        help="airborne handover (--no-launcher): in the hover, yaw until the camera looks at "
                             "the balloon and keep it there until the trigger (the balloon has moved since "
                             "the ground alignment: about 19 deg off the axis otherwise). Off by default: it "
                             "brings the balloon onto the axis (+0.5..+1.3 deg at the handover, 4 flights) "
                             "but did not keep the tracker on it - 2 of 3 standing-start flights that began "
                             "faced were lost in the first seconds, against 0 of 3 that began unfaced")
    parser.add_argument("--handover-phase", type=float, default=None, metavar="DEG",
                        help="airborne handover (--no-launcher, orbiting balloon): hold the hover until the "
                             "balloon reaches this orbit angle, then trigger MISSION: 0 = the orbit point "
                             "entry point - which, with balloon_y = 0 as in the packaged profile, is the "
                             "orbit point farthest from the takeoff site, where the balloon crosses the line "
                             "of sight at full speed; 90/180/270 = a quarter, half, three quarters of an "
                             "orbit on. Default: trigger as soon as the hover is ready, wherever it is")
    parser.add_argument("--launch-x", type=float, default=0.0,
                        help="airborne handover (--no-launcher): ground launch X in Copter-local NED (m); "
                             "the target is placed relative to this point. Default 0 = the Copter's own start, "
                             "inside the forest on this map; the packaged YAML carries a clear site. "
                             "Unused with the launcher")
    parser.add_argument("--launch-y", type=float, default=0.0,
                        help="airborne handover (--no-launcher): ground launch Y in Copter-local NED (m); "
                             "see --launch-x")
    parser.add_argument("--launcher", action=argparse.BooleanOptionalAction, default=False,
                        help="use a Camera8-referenced auto-aiming virtual platform")
    parser.add_argument("--handheld-launcher", action=argparse.BooleanOptionalAction, default=False,
                        help="launcher: a person holds it instead of its auto-aim. The balloon is kept "
                             "off the image centre, the craft is rolled and the hand sways "
                             "(--handheld-target-up, --handheld-target-left, --handheld-roll, "
                             "--handheld-tremor), as in the real launches from a hand-held launcher")
    parser.add_argument("--handheld-target-up", type=float, default=None, metavar="DEG",
                        help="hand-held launcher: how far above the image centre the balloon is held "
                             "(deg; negative: below). Default 9, that of the first 2026-12-11 launch. "
                             "Capped at 10 here: the launcher's tilt limit (small_angle) refuses a "
                             "hold that would take the craft past it during the orbit, and the two "
                             "real launches held 7.3-9")
    parser.add_argument("--handheld-target-left", type=float, default=None, metavar="DEG",
                        help="hand-held launcher: how far left of the image centre the balloon is held "
                             "(deg; negative: right). Default 3.5")
    parser.add_argument("--handheld-roll", type=float, default=None, metavar="DEG",
                        help="hand-held launcher: the craft's roll while held (deg; positive: right "
                             "side down). Default 19")
    parser.add_argument("--handheld-tremor", type=float, default=None, metavar="DEG_S",
                        help="hand-held launcher: rms angular rate of the hand's sway per axis (deg/s); "
                             "0 = a steady hand. Default 2 (the real launches measured 1.2-3.6 per "
                             "axis over the 5 s before MISSION)")
    parser.add_argument("--hand-dwell", type=float, default=None, metavar="S",
                        help="hand-held launcher: aim this long before the pilot fires - the balloon must sit "
                             "where the hand holds it for this many seconds (default 0.5). Longer when the "
                             "detector keeps losing the balloon in the first seconds after the launch; it moves "
                             "the balloon's orbit phase at the trigger unless --handheld-phase is given. The hand "
                             "keeps its own 20 s to settle on top")
    parser.add_argument("--handheld-seed", type=int, default=None,
                        help="hand-held launcher: seed of the hand's sway, to fly the same sway again "
                             "(the seed flown is in report.json). Default: a new one per flight")
    parser.add_argument("--handheld-phase", type=float, default=None, metavar="DEG",
                        help="hand-held launcher (scripted trigger, orbiting balloon): hold the launch "
                             "until the balloon reaches this orbit angle, then fire - the same angles as "
                             "--handover-phase (0 = the orbit's entry point, its farthest from the "
                             "launcher with balloon_y = 0). For comparing control variants on one "
                             "geometry; the launch record carries the phase flown. Default: fire as "
                             "soon as the balloon settles in the hand, at whatever phase it is")
    parser.add_argument("--tracker-conf", type=float, default=None, metavar="P",
                        help="the tracker's YOLO confidence threshold for this flight (0..1; default: the "
                             "tracker's own, 0.4). Lower it when the detector keeps losing the balloon at the "
                             "launch - small, or seen against trees rather than sky")
    parser.add_argument("--no-return", action="store_true",
                        help="simulator only, for flights that tune the interceptor's control: after the "
                             "engagement (hit, miss or abort) do not fly the one-key return. MISSION is taken "
                             "off the link, the throttle goes low and the craft is left to come down where it "
                             "is; once it is still (at least 20 s, longer when it ends high) it is disarmed and "
                             "the disarm confirmed, as the cleanup does on the ground. The return is recorded "
                             "as 'skipped' and nothing about it is judged; a craft that has not come down "
                             "within the wait is disarmed anyway and its return recorded as failed")
    parser.add_argument("--launcher-release-delay", type=float, default=0.0,
                        help="launch hold: keep the launcher constraint this many seconds after the "
                             "first interceptor control command before releasing (default 0 = release at "
                             "once). Stands in for a latch: the launch boost holds the mounted attitude at "
                             "thrust_g until the craft is free, so with a hold the guidance starts when "
                             "the constraint opens.")
    parser.add_argument("--truth-snap", action="append", default=None, metavar="T:ROLL:PITCH:YAW",
                        help="DIAGNOSTIC fault injection: at T seconds after the launch (the first "
                             "control command) turn the vehicle's "
                             "TRUE attitude by body roll/pitch/yaw degrees in one step, twist unchanged (the "
                             "signature of a teleport or kinematics lock). Needs the simulator plugin's "
                             "airsim.AttitudeSnap console command. Repeatable; off by default.")
    parser.add_argument("--attitude-trace", action="store_true",
                        help="DIAGNOSTIC: have the simulator plugin write its attitude-continuity trace 5 s and "
                             "12 s after the launch (test builds only). The write stalls the simulator's physics "
                             "and IMU for 50-330 ms - a sensor blackout in flight - so it is off by default; the "
                             "dump when the flight ends is always written.")
    parser.add_argument("--twist-freeze", action="append", default=None, metavar="T:MS[:attitude]",
                        help="FAULT INJECTION: at T seconds after the launch the simulator's IMU reports a twist "
                             "that stands still for MS milliseconds while the body keeps turning; "
                             "'attitude' also freezes the reported attitude. Needs the "
                             "simulator plugin's airsim.TwistFreeze console command. Repeatable; off by default.")
    parser.add_argument("--aim-only", action=argparse.BooleanOptionalAction, default=False,
                        help="verify mounted pose, clearance and vision lock without arming or releasing")
    parser.add_argument("--interactive", action=argparse.BooleanOptionalAction, default=False,
                        help="pilot-in-the-loop mode via sitl_joystick.py: AUX3 arm, "
                             "AUX4 MISSION trigger, AUX1 dial detent 6 one-key RTH")
    parser.add_argument("--joystick-device", default="/dev/input/js0",
                        help="interactive mode: joystick device for the launched bridge")
    parser.add_argument("--joystick-args", default="",
                        help="interactive mode: extra sitl_joystick.py args as one "
                             "quoted string (e.g. \"--invert pitch\")")
    parser.add_argument("--interactive-timeout", type=float, default=900.0,
                        help="interactive mode: session wall-clock cap in seconds")
    parser.add_argument("--reference-camera", default="CineCameraActor_0",
                        help="UE actor name for Camera8 (its editor label is Camera8)")
    parser.add_argument("--launcher-forward", type=float, default=8.0,
                        help="launcher distance ahead of the reference camera (m)")
    parser.add_argument("--launcher-overview", action=argparse.BooleanOptionalAction, default=False,
                        help="launcher mode: frame and capture the debug LauncherOverview "
                             "overhead camera (off by default for performance)")
    parser.add_argument("--guidance-speed", type=float, default=20.0,
                        help="interceptor desired closing speed, controller.v_des (m/s)")
    parser.add_argument("--param", action="append", default=[], metavar="K=V",
                        help="interceptor node parameter override on top of the yaml and the "
                             "simulator's values (repeatable), e.g. --param leso.wo=8 "
                             "--param controller.v_pn_ref=15; an array is written [a, b, c]. "
                             "Everything else comes from config/relative_imm_ukf_params.yaml "
                             "(interceptor) and parameters/sitl_parameters.yaml (bridge)")
    parser.add_argument("--pitch-aim", type=float, default=None,
                        help="airborne handover only: bridge gimbal.pitch_aim (deg) to hold "
                             "instead of calibrating the AIM line to the balloon. The virtual "
                             "launcher is laid out for the bridge yaml's value")
    parser.add_argument("--hfov", type=float, default=SIM_HFOV_DEG)
    parser.add_argument("--img-w", type=int, default=SIM_IMAGE_PX[0])
    parser.add_argument("--img-h", type=int, default=SIM_IMAGE_PX[1])
    parser.add_argument("--fc-cli", action="append", default=[], metavar="LINE",
                        help="extra Betaflight CLI line provisioned after the mission's own SITL "
                             "configuration (repeatable, the last line wins): feature, set, aux, "
                             "map, mmix or mixer, e.g. --fc-cli \"feature -AIRMODE\". The lines "
                             "land in the artifact directory's config.txt and report.json")

    config_probe, _ = parser.parse_known_args(argv)
    if config_probe.config is not None:
        try:
            parser.set_defaults(**load_yaml_config(config_probe.config, parser))
        except ValueError as exc:
            parser.error(str(exc))
    args = parser.parse_args(argv)
    try:
        args.fc_cli = normalize_fc_cli(args.fc_cli)
    except ValueError as exc:
        parser.error(str(exc))
    if args.binary is None:
        parser.error("--binary is required (CLI or YAML config)")
    try:
        validate_motion(args.balloon_motion, args.balloon_orbit_radius, args.balloon_orbit_speed)
    except ValueError as exc:
        parser.error(str(exc))
    if not math.isfinite(args.rpc_wait) or args.rpc_wait <= 0:
        parser.error("--rpc-wait must be finite and positive")
    if args.launcher and args.pitch_aim is not None:
        yaml_pitch_aim = bridge_gimbal_pitch_aim(args.ros_ws)
        if yaml_pitch_aim is None or args.pitch_aim != yaml_pitch_aim:
            parser.error("the virtual launcher is laid out for the bridge yaml's gimbal.pitch_aim "
                         f"({yaml_pitch_aim if yaml_pitch_aim is not None else 'unreadable'}): "
                         "--pitch-aim is for the airborne handover")
        args.pitch_aim = None   # the bridge yaml's value: not passed, not calibrated
    handheld = ("handheld_target_up", "handheld_target_left", "handheld_roll", "handheld_tremor",
                "handheld_seed", "handheld_phase", "hand_dwell")
    if not args.handheld_launcher:
        if any(getattr(args, name) is not None for name in handheld):
            parser.error("--handheld-target-up/-target-left/-roll/-tremor/-seed/-phase and --hand-dwell "
                         "describe a hand-held launcher: they need --handheld-launcher")
    elif not args.launcher:
        parser.error("--handheld-launcher holds the virtual launcher: it needs --launcher")
    else:
        # The image is 72 x 49 deg: a balloon held within these bounds is well inside it, and
        # the roll leaves the single-axis gimbal a balloon it can still keep in view.
        for name, low, high, unit in (("handheld_target_up", -15, 10, "deg"),
                                      ("handheld_target_left", -10, 10, "deg"),
                                      ("handheld_roll", -30, 30, "deg"), ("handheld_tremor", 0, 15, "deg/s")):
            value = getattr(args, name)
            if value is not None and not low <= value <= high:
                parser.error(f"--{name.replace('_', '-')} must be in [{low:g}, {high:g}] {unit}")
        if args.handheld_seed is not None and args.handheld_seed < 0:
            parser.error("--handheld-seed must not be negative")
    if args.handheld_phase is not None:
        # the phase hold runs between the hand settling and the trigger of a scripted hand-held
        # launch, and nowhere else: refuse before anything takes off
        if (args.interactive or not args.balloon_script or args.balloon_motion != "orbit"
                or not math.isfinite(args.handheld_phase)):
            parser.error("--handheld-phase needs a hand-held launcher (--handheld-launcher, not "
                         "--interactive) and a balloon this script orbits (--balloon-motion orbit), "
                         "and a finite angle in degrees")
    if args.interactive and args.aim_only:
        parser.error("--interactive and --aim-only are mutually exclusive")
    if args.handover_phase is not None:
        # the handover hold runs between the scripted hover and the trigger, and nowhere else:
        # refuse before anything takes off
        if (args.launcher or args.interactive or not args.balloon_script
                or args.balloon_motion != "orbit" or not math.isfinite(args.handover_phase)):
            parser.error("--handover-phase needs an airborne handover (--no-launcher, not "
                         "--interactive) of a balloon this script orbits (--balloon-motion orbit), "
                         "and a finite angle in degrees")
    if args.tracker_conf is not None and not 1e-4 <= args.tracker_conf < 1.0:
        parser.error("--tracker-conf must be at least 0.0001 and below 1")
    if args.hand_dwell is not None and (not math.isfinite(args.hand_dwell) or args.hand_dwell <= 0.0):
        parser.error("--hand-dwell must be a positive number of seconds")
    if not math.isfinite(args.interactive_timeout) or args.interactive_timeout <= 0:
        parser.error("--interactive-timeout must be finite and positive")
    if not 0 < args.guidance_speed <= 80:
        parser.error("guidance speed must be in (0,80]")
    args.binary = args.binary.expanduser().resolve()
    args.eeprom = args.eeprom.expanduser().resolve()
    args.ros_ws = args.ros_ws.expanduser().resolve()
    if args.balloon_script is not None:
        args.balloon_script = args.balloon_script.expanduser().resolve()
    if args.workdir is not None:
        args.workdir = str(Path(args.workdir).expanduser())
    if not args.binary.is_file() or not args.eeprom.is_file():
        parser.error("--binary and --eeprom must exist")
    if args.workdir and Path(args.workdir).exists():
        parser.error("--workdir must be a new directory")
    return args


def main():
    return InterceptMission(parse_arguments()).run()


if __name__ == "__main__":
    sys.exit(main())
