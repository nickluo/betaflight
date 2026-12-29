![Betaflight](https://raw.githubusercontent.com/betaflight/.github/main/profile/images/bf_logo.svg#gh-light-mode-only)
![Betaflight](https://raw.githubusercontent.com/betaflight/.github/main/profile/images/bf_logo_dark.svg#gh-dark-mode-only)

[![Latest version](https://img.shields.io/github/v/release/betaflight/betaflight)](https://github.com/betaflight/betaflight/releases) [![Build](https://img.shields.io/github/actions/workflow/status/betaflight/betaflight/push.yml?branch=master)](https://github.com/betaflight/betaflight/actions/workflows/push.yml) [![License: GPL v3](https://img.shields.io/badge/License-GPLv3-blue.svg)](https://www.gnu.org/licenses/gpl-3.0) [![Join us on Discord!](https://img.shields.io/discord/868013470023548938)](https://discord.gg/n4E6ak4u3c)

Betaflight is flight controller software (firmware) used to fly multi-rotor craft and fixed wing craft. Betaflight focuses on flight performance, leading-edge feature additions, and wide target support.

## Release Schedule

| Date       | Release | Stage             | Status    |
| ---------- | ------- | ----------------- | --------- |
| 26-12-2025 | 2025.12 | Release           | Completed |
| 01-04-2026 | 2026.6  | Beta              |           |
| 01-05-2026 | 2026.6  | Release Candidate |           |
| 01-06-2026 | 2026.6  | Release           |           |
| 01-10-2026 | 2026.12 | Beta              |           |
| 01-11-2026 | 2026.12 | Release Candidate |           |
| 01-12-2026 | 2026.12 | Release           |           |

## News

### 📣 Announcement: New Versioning Scheme & Release Cadence 📣

To create a more predictable release schedule, we're moving to a new versioning system and development cycle, starting with the next release.

**New Format**: `YYYY.M.PATCH` (e.g., `2025.12.1`)

**Release Cadence**: Two major releases per year.

**Target Months**: June and December.

This means the successor to our current `4.x` series will be Betaflight `2025.12.x`, followed by Betaflight `2026.6.x`. We will also align the Betaflight App and Firmware to the same `YYYY.M.PATCH` releases (and cadence).

**Our New Release Cycle**

To support this schedule, our development phases will be structured as follows:

**Alpha**: For new feature development. Alpha builds for the next version will be available shortly after a stable release is published.

**Beta**: A one-month feature freeze for bug fixes only, and existing pull requests currently being reviewed, starting approximately two months before a release.

**Release Candidate (RC)**: A one-month period for final stabilization and testing before the official release.

### Requirements for the submission of new and updated target configuration

The requirements for pull requests adding new targets or modifying existing targets are available on the [betaflight.com website](https://www.betaflight.com/docs/development/manufacturer/requirements-for-submission-of-targets).

## Features

Betaflight has the following features:

- Multi-color RGB LED strip support (each LED can be a different color using variable length WS2811 Addressable RGB strips - use for Orientation Indicators, Low Battery Warning, Flight Mode Status, Initialization Troubleshooting, etc)
- DShot (150, 300 and 600), Multishot, Oneshot (125 and 42) and Proshot1000 motor protocol support
- Blackbox flight recorder logging (to onboard flash or external microSD card where equipped)
- Support for targets that use the STM32 F4, G4, F7 and H7 processors
- PWM, PPM, SPI, and Serial (SBus, SumH, SumD, Spektrum 1024/2048, XBus, etc) RX connection with failsafe detection
- Multiple telemetry protocols (CRSF, FrSky, HoTT smart-port, MSP, etc)
- RSSI via ADC - Uses ADC to read PWM RSSI signals, tested with FrSky D4R-II, X8R, X4R-SB, & XSR
- OSD support & configuration without needing third-party OSD software/firmware/comm devices
- OLED Displays - Display information on: Battery voltage/current/mAh, profile, rate profile, mode, version, sensors, etc
- In-flight manual PID tuning and rate adjustment
- PID and filter tuning using sliders
- Rate profiles and in-flight selection of them
- Configurable serial ports for Serial RX, Telemetry, ESC telemetry, MSP, GPS, OSD, Sonar, etc - Use most devices on any port, softserial included
- VTX support for Unify Pro and IRC Tramp
- and MUCH, MUCH more.

## Installation & Documentation

See: https://betaflight.com/docs/wiki

## Custom-link local odometry

Custom firmware builds with `USE_CUSTOM_LINK` and `USE_GPS` add a 100 Hz
`0x14` odometry downlink alongside `0x11`, without modifying existing payloads.
Its 64-byte payload carries ARM-relative ENU fused position/velocity, FLU
attitude/angular rates, covariance and per-flight origin/validity metadata,
including yaw captured at the successful ARM edge. See
[the protocol definition](src/main/telemetry/custom_link_protocol.h).
The GPS origin is captured at the successful ARM edge with a fresh 3D fix;
GPS loss pauses the stream and recovery keeps that origin. A new ARM resets it.
No 3D fix at ARM means no odometry for that flight, rather than a late invented
origin. Position-source settings and estimator validity/freshness remain in force.
Old hosts can ignore the new ID. A companion bridge can publish these frames as
ROS 2 `nav_msgs/msg/Odometry` on `/fpv/odom` at the same 100 Hz rate, rotating
the pose into a fixed frame with X along the initial ARM heading, Y left and
Z up. Internal flight-navigation/estimator coordinates stay ENU. GPS recovery
keeps both the original position and heading; re-arming captures new ones.

## Custom-link CLI read/write channel

For hardware bring-up, see the [hardware checklist](src/test/hardware/README.md)
and [conservative CLI baseline](src/test/hardware/custom_link_hardware.cli).
They deliberately exclude simulation PID/GPS/arming overrides and leave UART,
receiver mapping and flight tuning subject to actual hardware verification.

Custom firmware builds with `USE_CUSTOM_LINK` add a request/response channel
for the Betaflight settings table over the companion link, without opening a
serial CLI session: `0x24 HOST_CLI` carries one command (`get`, `set` or
`info`, plus a host-chosen `req_id`), `0x15 FC_CLI` streams the reply back in
up-to-56-byte chunks annotated with `offset`/`total_len`/`more` so the host
reassembles losslessly and detects gaps. `get`/`set` map onto the exact
engine the serial CLI and `MSP2_CLI_SETTING` use - same name matching, same
range validation, same `"name = value"` response text - while `info` returns
the metadata block (`pgn`, `type`, min/max or lookup `values`, `default`)
windowed by offset, so long lookup tables page through any transport.

Writes are RAM-only (the CLI `set` without `save`) and there is no armed
guard, matching MSP: a host can retune in flight, and values revert on
reboot unless persisted through another channel. Responses are paced at one
chunk per 200 Hz task period and never displace telemetry frames; a new
request replaces any response still in flight (last request wins), and a
malformed frame is NAKed with `BAD REQUEST` echoing whatever `req_id` could
be salvaged. `SET FAILED` / `NOT FOUND` keep failures explicit. See
[the protocol definition](src/main/telemetry/custom_link_protocol.h) and
`src/test/sitl/sitl_custom_link_cli_test.py` for the end-to-end contract.

## Custom-link ESC motor RPM telemetry

Custom firmware builds with `USE_CUSTOM_LINK` and `USE_MOTOR` stream a 100 Hz
`0x16` ESC telemetry downlink (22-byte payload) alongside `0x11`: per-motor
**mechanical RPM** from bidirectional DShot (Bluejay-class ESCs, `dshot_bidir
= ON`), already converted on the FC via the `motor_poles` setting, plus a
per-motor valid bitmask. With bidirectional DShot off, or before a motor's
first valid eRPM frame, that motor's valid bit is clear and its rpm reads 0;
the frame itself keeps flowing so hosts see a stable cadence. Old hosts ignore
the new ID. A companion bridge can publish it as ROS 2
`std_msgs/msg/Float32MultiArray` on `/fpv/motor_rpm` (NaN for invalid motors),
and `apm_bridge/test/hw_custom_link_rpm_test.py` uses it for props-off bench
verification of the whole OFFBOARD control chain (command sign -> motor speed
differential). See
[the protocol definition](src/main/telemetry/custom_link_protocol.h).


PID coefficients and resets I-term without writing flash. `args="check"` reports
`PID PROFILE <index>` without applying; `args="<index>"` must match the active
profile. While armed, application requires fresh OFFBOARD authority, zero throttle,
near-zero commanded rates and measured rates below 5 deg/s. Other states are rejected.
GET/SET semantics and existing command numbers are unchanged. See
[the disarmed protocol regression](src/test/sitl/sitl_custom_link_pid_test.py).
For rate PID gains, ordinary SET updates the profile storage only; a successful
readback must not be mistaken for a refresh of the active runtime coefficients.

`APPLY_PID args="angle"` is a read-only capability probe returning `ANGLE OFFBOARD 1`
when the native ANGLE path is compiled. Host control `mode_req=3` uses the same
20-byte payload and authority/watchdog/pilot-takeover rules as rate mode 2, but
roll/pitch fields carry 0.1-degree targets while yaw remains 0.1 deg/s. Authorized
mode 3 enables both ANGLE and OFFBOARD and supplies the targets directly to the
existing `pidLevel` outer loop, without RC-rate scaling or pilot angle feedforward;
targets are bounded by the pid profile's `angle_limit` (default 60 degrees) exactly
like the pilot's ANGLE mode. Mode 2 remains rate-only; live PID apply still requires
zero throttle and zero command fields. See [the disposable SITL mode regression](src/test/sitl/sitl_custom_link_angle_test.py).

`mode_req=1` is the **motor-direct bench mode**: all motors follow the host
collective alone - the mixer drops the PID differential, the rate loop commands
zero and keeps its I-term reset, so bench vibration at high throttle cannot
excite the rate PID into positive feedback and the attitude state is irrelevant
to the thrust measurement. It uses the same payload/authority/watchdog/pilot-
takeover rules as modes 2/3. Because an in-flight mode-1 command would mean four
equal motors and no attitude control, it is fenced behind the CLI setting
`custom_link_motor_direct` (default `OFF`, RAM-only): with the gate off, mode-1
frames degrade to manual and can never grant offboard authority on their own.
`thrust_test_node` enables the gate via `/fpv/cli` for the duration of a thrust
test and reverts it on exit. See the motor-direct phase in
[src/test/sitl/sitl_custom_link_sim_test.py](src/test/sitl/sitl_custom_link_sim_test.py).

### AirSim POS HOLD odometry regression

The `0x10` and `0x14` attitude/ARM yaw both use **CCW-positive mathematical
yaw from North**. Native `attitude.values.yaw` is a clockwise compass heading
and is negated at the telemetry boundary. Do not send native compass yaw
unchanged in `0x14`: it mirrors the local heading frame at nonzero ARM headings
and makes pose yaw inconsistent with body angular velocity.

Virtual GPS DOP is scaled by 100 (1.0 is 100, not 10). Values below 100 are
treated as unknown by the position estimator and previously inflated GPS
measurement noise by 100x, causing velocity/position lag and slow hold settling.
The virtual provider now supplies valid pDOP/hDOP/vDOP reference values.
The altitude estimator also keeps a filtered disarmed barometer reference at
ARM rather than making one noisy pressure sample a permanent flight-height
offset. This changes reference capture, not the high-rate motion estimate.

The synthetic magnetic field has **2 degrees east declination**. With SITL
stopped, apply the simulator-only calibration to its working EEPROM:

```bash
obj/main/betaflight_SITL.elf --config src/test/sitl/airsim_compass.cfg
```

This sets only `mag_declination=20` (0.1 degree units), not PID gains or the
hardware compass calibration. Keep a backup of the simulation EEPROM. Start
SITL, AirSim and the rebuilt ROS custom-link bridge, stop other controllers,
then in a sourced ROS workspace run:

```bash
python3 src/test/sitl/airsim_odom_hold_test.py \
    --output /tmp/airsim_hold_run --turn --verify
```

The test arms via native RC in ACRO (required by firmware arming checks), selects
POS HOLD+ALT HOLD before taking off, then climbs, flies forward,
brakes, hovers, tests yaw, lands and confirms disarming. All FC control is sent
via the custom protocol; AirSim ground truth is only used for observation.
CSV/JSON results distinguish true lateral motion from odometry frame errors.
Regression limits include X/Y position RMS error below 0.12/0.03 m, settled
horizontal hover span below 0.25/0.10 m, and roll/pitch span below 1 degree.
Use a fresh idle SITL instance for each run; the firmware deliberately latches
RC/API source authority after a pilot disarm, so do not bypass that latch with
repeated old RC commands. The test verifies that its mode commands are accepted
before arming.

Real UE/AirSim regression on 2026-10-12, including hold-mode takeoff, forward
flight, braking, 20 s hover, yaw and landing, passed the above limits at multiple
nonzero ARM headings without changing PID gains. Representative observations:

| Metric | Before corrections | Corrected hold-mode takeoff run |
|---|---:|---:|
| Forward X position RMS error | 0.157 m | 0.089 m |
| Forward Y position RMS error | 0.048 m | 0.008 m |
| Post-flight hover Y position RMS error | 0.095 m | 0.016 m |
| Hover true X/Y excursion | 0.608 / 0.131 m | 0.156 / 0.020 m |
| Hover pitch excursion | 1.661 deg | 0.598 deg |

AirSim's default GPS sensor still has 0.2 s `UpdateLatency`, so moving-position
samples are not exact zero-latency ground truth; the test reports the remaining
error rather than masking it. Altitude mode-entry transients are distinguished
from steady hover by separate CSV stages.

### AirSim balloon interception mission

[airsim_intercept_mission.py](src/test/sitl/airsim_intercept_mission.py) runs
SITL, `apm_bridge/sitl.launch.py`, the real YOLO/NanoTrack `airsim_tracker`,
and `drone_interceptor/launch_interceptor.py` on ROS domain 77.
Use the calibrated simulation EEPROM, a rebuilt ROS workspace, and a running
Cosys-AirSim environment with `Copter` and `TargetDrone`. AirSim connects to the
bridge on TCP 5764; the bridge alone connects to SITL on 5763.

Example for the RuralAustralia scene's open road launch point (run from this
repository; other scenes need their own unobstructed launch coordinates):

```bash
source /opt/ros/jazzy/setup.bash
source ~/workspace/fpv_ws/install/setup.bash
/usr/bin/python3 src/test/sitl/airsim_intercept_mission.py \
    --binary obj/main/betaflight_SITL.elf --eeprom eeprom.bin \
    --ros-ws ~/workspace/fpv_ws \
    --launch-x 100 --launch-y -30 \
    --balloon-x 0 --balloon-y 70 --balloon-z -45 \
    --balloon-motion hover
```

The balloon offsets are relative to the actual grounded interceptor origin.
Its motion script converts the common-world standoff to the target vehicle's
spawn-local coordinates and verifies arrival. The mission aligns ground yaw,
uses gimbal AIM, waits with ARM low until all firmware arming checks remain
clear for 0.5 s, arms through the pilot switch (the bridge auto-publishes
tracker `ON` on the arm edge, verified by the runner), and
requires a sustained visual lock. The cloned run configuration sets
`pwr_on_arm_grace=5`; the runner waits out boot grace rather than bypassing it.
Without a launcher, RC throttle performs takeoff and POSHOLD+ALTHOLD settles the
craft above 2 m. With `--handover-phase DEG` the script then holds the hover
until the balloon reaches that orbit angle (0 = the orbit point farthest from the
takeoff site, where it crosses the line of sight at full speed) before the
`MISSION` trigger hands control to the guidance; without a phase the trigger fires
as soon as the hover is ready, so the takeoff's settling (6-12 s) picks the
geometry. Before the handover the runner aims the camera at the balloon's
elevation itself (it restarts the bridge with the measured `gimbal.pitch_aim`:
boresight 90 - pitch_aim degrees above the nose); `--pitch-aim DEG` (airborne
handover only) fixes that line by hand instead. `--face-target` (off by default) additionally yaws the craft on the yaw
stick until the balloon is within 3 deg of the camera axis - the ground alignment
pointed at it before takeoff and it has moved since (handovers begin about 19 deg
off the axis) - but that did not keep the tracker on a 16x20 px balloon, so it is
not the default. A scripted handover is declared a standing
start to the interceptor (`controller.standing_start`): the from-rest lateral laws
of a ground launch, without the boost; the interceptor logs `Standing start
(triggered in the air ...)`. The report keeps `phases.hover_handover` (bearing
and orbit phase at the hover, at the handover and at the `MISSION` acknowledgement).
Ground truth is used for setup, this takeoff handover, and scoring, not as
target-position input to the vision-only guidance; radar is disabled.

Non-interactive runs emulate the same radio channels as a pilot: AUX3 arms,
AUX4 stays above 1900 us for the bridge's >0.5 s one-shot MISSION latch, and AUX1
selects the sixth detent (2000 us) for GPS Rescue. The runner requires the
bridge's trigger acknowledgement and always releases AUX4 afterwards, including
on errors. AUX2 remains low: the bridge, not an OFFBOARD switch or a test
publisher, owns the MISSION/OFFBOARD linkage. Collision emergency stops and
cleanup set ARM low immediately; they do not wait for a dismiss pulse.
The runner creates no ROS publishers for arm, tracker triggers, OFFBOARD, or
control commands; its ROS interface only observes telemetry, vision and bridge events.

Both modes use the same arm-edge acknowledgement, engagement watchdogs, strict
hit distance, launcher release/stow, and Rescue landing checks. The scripted
pilot's **operation timing** is deliberately different: it waits for arming
readiness, sustained visual lock and (without a launcher) a stable RC hover,
then presses AUX4 and selects Rescue after the engagement. In interactive mode
the human makes those decisions, can dismiss/retry, and selects when to return.
These are pilot decisions, not alternate flight-controller/bridge control paths.
Both engagement paths anchor their control-frame baseline at AUX4's rising edge.
Once MISSION is acknowledged, supervision starts immediately even if vision
temporarily loses lock; both modes then use the same loss watchdog. An initial
`mission_state=false` is not treated as completion before the interceptor has
acknowledged that engagement. Arming uses the same 60 s bridge-ON timeout.
The automated report requires the planned hit-and-return scenario; an interactive
report may instead record a deliberate pilot abort or a session with no launch.

For `--aim-only`, a rebuilt `apm_bridge` with AirSim enabled interprets an AUX4
pulse while disarmed as vision `ON` only, even if already locked. It never enters
MISSION or requests OFFBOARD in that preview path. Ordinary arm/disarm edges still
start/stop vision. In interactive mode, unexpected vision `OFF` is reported to the
pilot instead of being masked by a synthetic host `ON`.

The per-run parameter file is the packaged profile with only what describes
the simulator written on top (since 2026-12-14 the runner does not tune the
nodes): the simulator camera, a zero `imu_bias`, `controller.v_des` from
`--guidance-speed`, the simulator balloon's width prior and aim offset, the
simulator plant's thrust-axis drag coefficient (`controller.axis_drag_coeff`,
`SIM_AXIS_DRAG_COEFF`: the node adds it times the craft's speed along its up
axis, squared, to its thrust command, so that the commanded acceleration is
delivered up to the plant's full thrust; the profile's own value is the real
machine's), the diagnostics topic, and - for a scripted airborne handover -
`controller.standing_start`. Everything else - climb/descent ceilings, tilt limits,
the body-rate and turn-radius governors, the gimbal window, the guidance
tuning - is `drone_interceptor/config/interceptor_params.yaml`'s (the
real machine's profile), and the bridge's, including the camera mount and the
gimbal tracking loop, is `apm_bridge/parameters/sitl_parameters.yaml`'s. Change
a value there, or for one run pass `--param section.key=value` (repeatable; it
reaches the interceptor node only - bridge values such as the camera mount, the
tracking loop or the MISSION window are changed in `sitl_parameters.yaml` itself).
`control.rate_control_attenuation` is **false** in the profile for Betaflight's
inner rate loop. Keep `use_simulation=false` so normal collision detection
remains active. These are simulation settings, not certified hardware tuning.

The flight controller's own configuration can be extended for one run with
`--fc-cli "feature -AIRMODE"` (repeatable): `feature`, `set`, `aux`, `map`,
`mmix` and `mixer` lines only, provisioned after the simulator profile so the
last line wins (`fc_cli:` in the YAML config takes a line or a list of them).
The mission still reads the rate PID back over MSP and checks it against what
those lines leave in force, and records them in `config.txt` and
`report.json` (`inputs.fc_cli`). To read the PID terms themselves, add
`--fc-cli "set blackbox_device = VIRTUAL" --fc-cli "set blackbox_sample_rate = 1/2"`:
the SITL then writes `LOG*.BFL` (1 kHz loop, every second iteration) to the
artifact directory.

Success requires a **mission-phase common-world 3D distance <= 1 m**, followed
by sixth-detent GPS Rescue, the craft at rest within 2 m of home when it
disarms (and still there a moment later - a launcher-mounted home is about
2 m above the ground beside it; a fresh upward-facing contact, when the
simulator reports one, is recorded but not required),
speed below 0.3 m/s, and automatic disarming. Sustained tracking loss ends the
engagement and requests the same return path; a miss or failed return exits
nonzero. The runner never kills unrelated processes, modifies the source
EEPROM, or overwrites an existing artifact directory.

The artifact directory contains `report.json`, the full-precision
`trajectory.csv` (both vehicles' world positions, tracker/mission/mode states,
bbox width and LOS age), a camera image, the effective interceptor parameters,
and each process's log. Return-flight proximity cannot relabel a failed
engagement as a hit.

Real UE/Cosys-AirSim run on 2026-10-13, attenuation disabled: balloon horizontal
distance **70.52 m**, height **45.32 m**, mission closest approach **0.882 m**
after **39.02 s**. GPS Rescue returned, landed **0.0097 m** from the launch point,
and auto-disarmed with confirmed ground contact after **123.16 s**.

The AirSim Rescue checks use a simulator-only outer-loop profile to account for the
virtual GPS latency: `ap_position_p=6`, zero velocity drag feedforward, bearing yaw,
25 degree navigation angle limit, and `ap_nav_accel=100`. These settings are applied
by SITL provisioning and do not change firmware defaults or rate PID gains. The
regression records cruise speed error, speed variation, tilt, and reverse motion
separately from the entry climb and final landing brake. A fresh real-AirSim run on
2026-10-20 reduced cruise speed RMS error from 1.78 to 0.34 m/s, peak tilt from 40.0
to 13.6 degrees, and eliminated observed reverse motion; Rescue still landed and
auto-disarmed, 0.52 m from home.

#### Interactive pilot mode

`--interactive` hands the arm/mission/return decisions to a pilot on a physical
radio: the runner still provisions everything (SITL, bridge, tracker,
interceptor, balloon, alignment), then launches
[sitl_joystick.py](src/test/sitl/sitl_joystick.py) itself - or adopts a bridge
already streaming on UDP 9004 - and supervises instead of flying:

```bash
/usr/bin/python3 src/test/sitl/airsim_intercept_mission.py \
    --binary obj/main/betaflight_SITL.elf --eeprom eeprom.bin \
    --ros-ws ~/workspace/fpv_ws \
    --launch-x 100 --launch-y -30 \
    --balloon-x 0 --balloon-y 70 --balloon-z -45 \
    --interactive --joystick-device /dev/input/js0
```

Pilot controls (the ARM button is momentary: pass
`--joystick-args "--arm-mode latch"` to make each press toggle the switch
level, or hold the button for level semantics):

- **ch7 AUX3** - arm / disarm. The runner verifies the bridge's arm-edge
  tracker `ON` and fails on disarm while airborne.
- **ch8 AUX4** - hold >= 0.5 s: a locked, idle tracker state starts a MISSION
  (the bridge's native RC-trigger path publishes it and requests FC OFFBOARD -
  no aux toggle needed); a second pulse dismisses a running mission - the
  interceptor cancels control while the tracker keeps running, so a later
  pulse can re-trigger once still locked.
- **ch5 AUX1 dial detent 6** - one-key GPS-Rescue RTH at any moment, including
  mid-mission (the firmware strips host authority the instant that switch is
  active); the bridge observes the authority change and the runner verifies
  the return/landing without publishing a host override.
- Sticks fly manually whenever no mission is engaged; hover above 2 m before
  the first MISSION (ground-launch guidance can trip the interceptor's
  collision detector - the runner warns below 2 m).

Watchdogs (safety envelope, non-target collision cutoff, disarm-aloft) and the
report/scoring stay those of the automated run; a session passes when every
triggered mission hit (a pilot RTH abort is neutral) and any used RTH returned.

Offline regressions, in the same sourced ROS environment:

```bash
cd src/test/sitl
/usr/bin/python3 -m unittest airsim_intercept_mission_unittest \
    airsim_launcher_unittest airsim_control_test_unittest airsim_rescue_test_unittest \
    airsim_scenario_batch_unittest airsim_balloon_target_unittest sitl_joystick_test
```

Offline regressions cover strict hit/return scoring, measured speed
reporting, home-contact location, duplicate vision timestamps, and launcher
separation/landing alignment. The controller's stopping, scale-invariant closure,
and body-frame gyro integration math also have a standalone host check:

```bash
g++ -std=c++17 -DNDEBUG -I/usr/include/eigen3 -Wall -Wextra -Werror \
    ~/workspace/fpv_ws/src/drone_interceptor/test/guidance_limits_test.cpp \
    -o /tmp/bf_guidance_limits_test
/tmp/bf_guidance_limits_test
```

### Camera8 auto-aiming virtual launcher

The project's editor camera labelled **Camera8** is the actor
`CineCameraActor_0` (saved UE position `(-40608, 178, 185)` cm). The launcher
reads its runtime common-world pose; it does not assume the PIE and standalone
NED origins are the same. Apply the tracker package's `airsim_settings.json`
to the simulator settings and restart the rebuilt UE plugin first. It adds
the `LauncherOverview` camera and three real geometry-query range sensors.
The `LauncherOverview` overhead view is debug-only and **off by default** for
performance (settings check, pose RPCs and a PNG capture per run); pass
`--launcher-overview` to frame and capture it into `launcher_overview.png`.

```bash
source /opt/ros/jazzy/setup.bash
source ~/workspace/fpv_ws/install/setup.bash
/usr/bin/python3 src/test/sitl/airsim_intercept_mission.py \
    --binary obj/main/betaflight_SITL.elf --eeprom eeprom.bin \
    --ros-ws ~/workspace/fpv_ws \
    --launcher --reference-camera CineCameraActor_0 --launcher-forward 8 \
    --balloon-x 70 --balloon-y 0 --balloon-z -45 \
    --guidance-speed 20
```

Run this command with `--aim-only` first to check placement, pose/IMU/gravity
agreement, obstacle clearance and real visual lock **without arming or releasing**.
The runner resets the simulation before each trial. Balloon offsets rotate with
Camera8's heading and the balloon starts beside the launcher rather than at an
unrelated vehicle origin. Arrival requires both position and sustained low speed.

#### Static and moving balloon targets

The default `--balloon-motion hover` retains a stationary target. To intercept
a moving target, add the following arguments to the Camera8 launcher command:

```bash
    --balloon-motion orbit --balloon-orbit-radius 5 --balloon-orbit-speed 1.5
```

`--balloon-x/y/z` specify the orbit **center** relative to the original launch
position, not the circle's first point. Radius is in metres and orbit speed is
the requested tangential speed in m/s. The default radius/speed are 5/1.5;
the runner accepts finite positive radii up to 100 m and speeds up to 50 m/s. These
bounds keep the small-area test and its geometry scan finite; they do not
certify interception at every accepted setting.
The target first settles at the standoff, moves to a checked circle entry point,
then ramps tangential speed over `max(2, orbit_speed)` simulation seconds (at most
1 m/s²) before cruising. Orbit phase integrates that ramp, so the position reference
does not run ahead at full speed while the target is still accelerating. Tangential
and centripetal acceleration feedforward provide a 0.9 s velocity-command lead for
the default SimpleFlight horizontal P controller. This is target-only simulator
control; it is never fed to the interceptor. Readiness still requires full-speed
tracking for 1 s after the ramp, and the 1 m readiness / 2 m abort thresholds,
collision checks and task-error handling remain unchanged. Position
feedback corrects drift; logging never pauses control. The entire sampled
circle and its entry connector are checked for geometry clearance before arming
the target. Collision, excessive tracking error or a failed native flight task
ends the run explicitly. This is bounded target motion, not general obstacle
avoidance or a guarantee for arbitrary radii/speeds.

While the Copter is still constrained on the platform, its turntable and pitch
cradle continuously follow the moving target; the camera stays on the bridge
profile's AIM line (`gimbal.pitch_aim` = 10, i.e. the boresight 80 deg above the
nose). Before MISSION, the runner requires 3 s of visual lock,
camera error below 5 degrees, and independently measured target motion. Static
mode retains the 1 s lock requirement. The platform releases only on the first
interceptor command; it never teleports or steers the airborne interceptor.

#### Held in a hand

The real launches of 2026-12-11 were not made from the launcher's auto-aim: a
person held it, so the craft was not pointed at the balloon, sat rolled, and
swayed while being aimed. `--handheld-launcher` (with `--launcher`) rehearses
that. The balloon is kept off the image centre - `--handheld-target-up`
(default 9 deg, negative below), `--handheld-target-left` (default 3.5, negative
right) - the craft is rolled by `--handheld-roll` (default 19 deg) and the hand
sways at `--handheld-tremor` deg/s rms per axis (default 2; `0` is a steady
hand), reproducible with `--handheld-seed`. The defaults are the first of the
two real launches; the second began 7.3 deg up, 0.6 deg left and unrolled.

The sway is three sinusoids per axis - in 0.08-0.2, 0.7-1.6 and 2.5-6 Hz, with
15, 60 and 25 % of the rate power - rising from nothing over the first 2.5 s of
aiming, and it is fed through the launcher's kinematic lock, so the flight
controller's IMU sees it as it saw the real hand. Those bands are sized on the
two launches themselves (`/fpv/target_los` of their bags, last 5 s before
MISSION): the balloon moved in the image 0.8-1.6 deg rms, 0.2-0.3 deg of it
fast, at 2-2.6 deg/s, and the craft's gyro rms was 1.2-3.6 deg/s per axis.
Replaying this hand through the launcher (`airsim_hand_replay.py`) gives
0.8-1.0 deg rms (0.2-0.3 fast), 1.9-2.5 deg/s and 1.5-2.5 deg/s, inside the two
launches' range on every count. At any one moment the balloon is within 2.1 deg
up or down and 3.5 deg left or right of where it is asked, in 99 of 100 flights
at 2 deg/s. (Until 2026-12-16 60 % of the power was in 0.15-0.4 Hz and the sway
was taken from wherever it stood at the first command: about twice the real
wander, and a slow offset of 2-3.5 deg under the whole hold, so a launch asked
7.3 deg up could be made at 3.)

The scripted pilot fires when the balloon sits where the hand holds it, not at
any phase of its wander: with `--handheld-launcher` it waits, for at most 20 s,
for the tracker to have the balloon within 2 deg plus a quarter of the tremor of
the asked image position for 0.5 s, then triggers MISSION. Both real launches
were fired that way - the balloon within half a degree of its launch position
over the 3 s before MISSION. A hand too rough to settle is launched from anyway
and the record says so; a balloon lost from the tracker meanwhile ends the wait
as a lost lock, not as the hand's fault.

Two of the runner's options change that wait (2026-12-18). `--hand-dwell S` is
the aiming time - the balloon must sit in the hand for that long before the
pilot fires (the 0.5 s above is the default) - to give when the detector keeps
losing the balloon in the first seconds after the launch; the hand keeps its 20 s
to settle on top. `--handheld-phase DEG` pins the balloon's orbit angle at the
trigger (the angles are `--handover-phase`'s; it needs an orbiting balloon and
the scripted hand-held launch): the trigger then waits for the balloon to be at
that angle *and* within the hand's tolerance, letting each pass by while it is
not, and the launch record carries the phase flown (`hand_trigger.phase`). The
orbit phase at the trigger is otherwise whatever the start-up timing gives, and
the hit rate against a turning balloon depends on it - so flights that compare
control variants on one geometry pin it. `--tracker-conf P` lowers the
tracker's YOLO confidence threshold for one flight (the tracker's own is 0.4;
the balloon's score is about 0.55 at 70 m on open sky, and less against trees).
`--no-return` (simulator only) ends a flight after the engagement without the
one-key return, for runs that tune the interceptor's control: MISSION is taken
off the link, the throttle goes low and the craft is left to come down where it
is; once it is still (at least 20 s) it is disarmed through the RC stream and
the disarm confirmed. The return is then recorded as `skipped` and the batch
does not judge it (a scenario of only such flights ends "cannot be judged", exit
code 2); a craft that has not come down within the wait is disarmed anyway and
its return recorded as failed.

The camera is one axis above the nose, so rolling the craft swings it sideways -
19 deg of roll is 24 deg of azimuth at the launch geometry - and the craft is
yawed and pitched to keep the balloon where the hand holds it (the real craft
was yawed with it, and the bridge projects the measured camera pose onto its
joint manifold, so the roll is in the gimbal's own state too). The launch-time
checks are relaxed by exactly the hand's offset: the pre-MISSION camera lock
accepts the balloon within 5 degrees plus where the hand holds it, and the
post-arm yaw check compares the estimator with the craft's own heading rather
than the balloon bearing. The release records what the launch looked like in
`report.json` (`intercept.launch_conditions`: the balloon's angle off the camera
axis, where the tracker saw it in the image, the true attitude and body rate,
the sway's rms, and how the pilot's wait went - `hand_trigger`: seconds waited,
tolerance, whether the balloon settled) and the launcher's hand in
`phases.launcher.handheld`, its sway bands included.

Hover and orbit use the same packaged `interceptor_params.yaml` controller
profile, and its bridge parameters are `apm_bridge/parameters/sitl_parameters.yaml`'s.
The runner does not tune the nodes (since 2026-12-14; see "The per-run parameter
file" earlier in this document) and does not select controller tuning from
`balloon_motion`.
Target position/velocity ground truth remains confined to launcher setup and
independent experiment scoring. Online adaptation uses measured LOS and IMU/UKF
estimates, not the scenario's motion label.

> **Status note (2026-12-28).** The paragraph above, the two paragraphs that follow, and the
> "high-speed profile" list further down, describe the node's former `imm_ukf`
> backend (its relative IMM-UKF estimator). The node now carries the `leso`
> line-of-sight guidance alone: the target axial feed-forward, the per-pixel
> speed gain, the pixel-gated terminal speed floor, the observability dither and
> the terminal lateral decay were deleted with that backend, and no profile
> carries a `perception` key any more. The current laws and their parameters are
> documented in `drone_interceptor/doc/leso.md`; the packaged yaml's comments
> are current.

Both modes use `target_axial_feedforward_limit=3` m/s. The algorithm estimates
target axial speed from IMU own velocity plus UKF relative velocity, rejects
estimates outside +/-3 m/s, and filters compensation over 0.5 s once bbox width
is at least 80 pixels. Outliers contribute zero rather than a false retreat
velocity. The shared image/lateral floors are 2.6 m/s and 0.4.

The turn-radius and image caps still reduce mid-course speed. After **both** caps,
`terminal_speed_floor=12` m/s prevents proximity-only terminal braking when the
current bbox width is at least 40 pixels and the absolute measured LOS azimuth
rate is at most 0.15 rad/s. The floor never exceeds `v_des`; zero disables it.
Without sufficient visual evidence or with a faster-changing LOS, the ordinary
caps apply. The floor deliberately relaxes the range-based speed cap on a stable
approach; it is a commanded closing-speed floor, not a guarantee of actual speed
or maneuverability. Acceleration jerk, attitude, FOV and body/reference rate
limits remain active. These pixel thresholds were tested at 1536x960 and 72° HFOV.

`vertical_brake_accel=0` disables the optional vertical stopping envelope for
fly-through interception; its 0.5 s delay setting is inactive. Height feedback,
axial/vertical closure coordination, climb/descent limits and vertical acceleration
limits remain active. Independent common-world scoring still requires <=1 m;
no hit or loss threshold was relaxed.

Reports include `prelaunch_tracking`, the configured motion, measured target
speed/displacement/path length, and platform yaw/pitch changes. The CSV records
target velocity and platform angles alongside the existing target positions and
camera error. A successful moving-target test must show actual motion, not just
`motion=orbit` in its configuration.

The mission accepts an optional flat YAML parameter file. Keys use argparse
destination names with underscores; precedence is **CLI > YAML > built-in defaults**.
Omitting `--config` preserves the original CLI-only behavior. YAML values use native
numbers and `true`/`false` booleans; unknown keys, invalid types and invalid choices
fail before simulation starts. Boolean options support `--flag`/`--no-flag`.
For example, the packaged fast moving-target profile is
[src/test/sitl/airsim_intercept_mission.yaml](src/test/sitl/airsim_intercept_mission.yaml):

```bash
/usr/bin/python3 src/test/sitl/airsim_intercept_mission.py \
    --config src/test/sitl/airsim_intercept_mission.yaml \
    --guidance-speed 30 --no-interactive
```

`binary` remains required, either in YAML or on the command line. Run the example
from the repository root: relative paths (including paths inside YAML) are relative
to the current working directory, not the YAML directory; `~` is expanded for paths.
`balloon_script: null` (or an empty string) selects an external balloon;
`pitch_aim: null` keeps automatic/default aiming, and `workdir: null` keeps the
generated artifact directory. The sample profile enables interactive mode;
add `--no-interactive --aim-only` for a non-arming preflight check.

To isolate a test from unrelated ROS nodes, use a free domain for the **whole**
runner, for example:

```bash
ROS_DOMAIN_ID=78 /usr/bin/python3 src/test/sitl/airsim_intercept_mission.py \
    --binary obj/main/betaflight_SITL.elf --eeprom eeprom.bin \
    --ros-ws ~/workspace/fpv_ws --launcher \
    --balloon-x 70 --balloon-y 0 --balloon-z -45 \
    --balloon-motion orbit --balloon-orbit-radius 5 --balloon-orbit-speed 1.5 \
    --guidance-speed 20
```

The runner passes that domain to its bridge/tracker/controller children; without
an environment override it uses 78. This does not permit simultaneous missions
to control the same AirSim vehicles or SITL ports.

The historical 2026-10-15 dual-mode acceptance used PN gain 3.5,
terminal tilt 65 degrees and body/reference rate limits of 2 rad/s as per-run
overrides. These values are now in the shared packaged profile; the historical
results below precede the observed terminal speed floor.
With guidance/climb ceilings 20/20, horizontal standoff 70 m and height 45 m,
the final same-UE static and orbit runs both intercepted within 1 m and returned
to fresh home contact with automatic disarming. Earlier dynamic tuning misses
remain failures; this is not a success guarantee for arbitrary target speeds.

| Acceptance case | Closest distance (m) | Intercept time (s) | Target path during engagement (m) | Home XY error (m) |
| --- | --- | --- | --- | --- |
| Hover | 0.814489 | 6.779 | 0.00 | 0.01184 |
| Orbit, requested 5 m / 1.5 m/s | 0.966386 | 14.866 | 24.65 | 0.02932 |

The moving target's measured speed at closest approach was 1.66 m/s; physical
tracking is approximate, so the configured orbit speed/radius are references,
not exact measured values. During prelaunch visual lock the target moved 6.0 m,
the platform changed yaw/pitch by 4.79/1.02 degrees, and camera error stayed
below 0.11 degrees. The final orbit hit occurred during a short terminal tracking
dropout under the existing coast/2 s loss policy; neither that policy nor the
1 m hit criterion was relaxed. Two earlier moving-target confirmations also hit
at 0.944/0.964 m and returned.

A subsequent repeat intercepted at 0.934 m but GPS Rescue aborted during the
return. That report remains a **failed full-loop run**, not a successful return;
this target-motion feature does not certify return-controller reliability.

#### Shared-profile terminal speed acceptance

On 2026-10-16, three consecutive final-profile missions used the same UE process
without restarting it. All intercepted within 1 m, returned to fresh home ground
contact, automatically disarmed and released target API control. Hover and orbit
at 20/20 had identical generated algorithm parameters. The 40/20 run changed only
the requested cruise ceiling; no target-mode-specific tuning was applied.

| Target | Guidance/climb ceilings (m/s) | Closest distance (m) | True speed near 10 m / 3 m (m/s) | Intercept time (s) | Home XY error (m) |
| --- | --- | --- | --- | --- | --- |
| Hover | 20/20 | 0.615 | 14.17 / 13.91 | 6.1 | 0.0334 |
| Orbit, 5 m / 1.5 m/s reference | 20/20 | 0.853 | 13.14 / 12.79 | 6.9 | 0.0367 |
| Orbit, 5 m / 1.5 m/s reference | 40/20 | 0.635 | 13.34 / 13.29 | 6.7 | 0.0133 |

Speeds are AirSim ground-truth velocity magnitudes from the mission CSV samples
nearest 10 m and 3 m target distance, before RTH. They are not the configured
speed ceilings or IMU speed estimates. In the preliminary 3 m/s-floor orbit run,
these speeds were 7.56 / 3.60 m/s; that tuning was rejected for terminal slowdown.
The final runs show substantially preserved terminal speed in this geometry,
not validation for every moving target or proof that 40 m/s flight was attained.
They retain the direct-attitude simulation limitation described below; no
firmware source, firmware binary or source EEPROM was changed for this tuning.

#### Dynamic repeatability with direct SITL attitude

The 2026-10-16 dynamic validation uses the existing `SITL_ATTITUDE_DIRECT`
build option. In the failing normal build, the FC attitude diverged from
AirSim attitude during a terminal miss and GPS Rescue subsequently aborted.
The underlying Mahony estimator divergence remains unresolved. Direct attitude
is a simulation workaround for testing guidance and return with a consistent
ownship attitude, not validation of the normal onboard attitude estimator.

Build explicitly before reproducing these results (clean when changing build
flags, because an existing object may otherwise retain its previous mode):

```bash
make TARGET=SITL clean
make TARGET=SITL EXTRA_FLAGS=-DSITL_ATTITUDE_DIRECT -j4
```

This evidence needs the node to consume the FC attitude: pass
`--param estimation.gyro_attitude_during_mission=false` (the packaged profile
enables gyro propagation, and since 2026-12-14 the runner no longer overrides
it). The runner accepts any supplied binary and does not detect its build
mode. A later clean build without this flag restores the normal estimator and
is outside the following acceptance evidence.

Three consecutive trials in the same UE process used the Camera8 launcher,
70 m / 45 m standoff, requested orbit radius 5 m and speed 1.5 m/s, guidance/climb
ceilings 40/20 m/s, turn-cap factor 0.8 and rate attenuation disabled:

```bash
/usr/bin/python3 src/test/sitl/airsim_intercept_mission.py \
    --binary obj/main/betaflight_SITL.elf --eeprom eeprom.bin \
    --ros-ws ~/workspace/fpv_ws --launcher \
    --reference-camera CineCameraActor_0 --launcher-forward 8 \
    --balloon-x 70 --balloon-y 0 --balloon-z -45 \
    --guidance-speed 40 --param estimation.gyro_attitude_during_mission=false \
    --balloon-motion orbit --balloon-orbit-radius 5 --balloon-orbit-speed 1.5
```

| Trial | Mission closest distance (m) | Intercept time (s) | Home XY error (m) | Return |
| --- | --- | --- | --- | --- |
| 1 | 0.953428 | 8.995 | 0.03323 | Fresh ground contact, auto-disarmed |
| 2 | 0.935805 | 8.989 | 0.02989 | Fresh ground contact, auto-disarmed |
| 3 | 0.899324 | 10.928 | 0.03569 | Fresh ground contact, auto-disarmed |

Measured peak horizontal/climb speeds were 13.88/12.26 m/s across these runs;
40/20 are configured ceilings, not attained flight speeds. The target reached
1.66 m/s and moved 14.86–18.08 m during engagement. UE was left running, the
target was parked with API control released, and the source EEPROM hash was
unchanged. The 1 m success threshold and return requirements were unchanged.

Focused validation passed: 48 mission runner tests, 14 launcher tests and the
standalone guidance/IMU helper regression. Broader Python discovery had one
pre-existing Rescue profile expectation failure (expected ground speed 250,
configured 300); the full Python suite is not reported as passing.

#### Repeating trials in one UE process

Keep UE in game/Play mode; rerun the same mission command with a new artifact
directory (or let the PID-based default choose one). The runner does not close,
restart, or rebuild UE. `--rpc-wait 30` bounds startup readiness checks and names
the host/port in a failure; a closed game or RPC server must still be started.
Stale ROS discovery entries are not sufficient readiness evidence: the runner
also requires the new interceptor's successful initialization log.

Each trial cancels the target's previous native task before reset. Balloon setup
parks/disarms the target, zeros its complete kinematics, applies the requested
scale even when it is 1, and checks a sampled 27-ray corridor around candidate
staging points. It climbs vertically before translating at altitude. If the
preferred launch column is blocked, nearby columns/heights are checked; if none
is clear, the target is not armed. Collision/stagnation and failed RPC commands
are explicit errors, not six repeated blind pushes against an obstacle.

Short velocity tasks use RPC `Future.get()`, not `join()` (the latter waits but
does not raise a failed/timed-out result in this SDK). Arrival still requires
less than 1 m error and sustained speed below 0.25 m/s. Every exit cancels the
UE-side task, parks the disarmed balloon with `airsim.LauncherLock.TargetDrone 1`,
and releases API control; cleanup never flies toward a hardcoded old spawn.
The next reset clears the parking constraint. These are simulation preparation
and cleanup operations, not target-position inputs to interception guidance.

The launcher's spawn-frame offset is remeasured **after** the reset fall has
settled. Measuring the physics and rendered pose during the fall produced a
spurious approximately 0.2 m offset in some repeated runs.

Firmware/EEPROM changes can also invalidate previously tested tuning. The
mission now provisions profile 0 explicitly in its **cloned** EEPROM:

| Axis | P | I | D | F |
| --- | --- | --- | --- | --- |
| Roll | 37 | 62 | 22 | 95 |
| Pitch | 32 | 57 | 22 | 84 |
| Yaw | 10 | 0 | 0 | 8 |

`simplified_pids_mode=OFF` prevents re-synthesis of these calibrated values.
The runner reads P/I/D back with MSP before starting the flight stack and aborts
on a mismatch. Reports record the measured gains plus firmware/source-EEPROM
hashes. This is **SITL-only tuning**, never a hardware recommendation, and the
source EEPROM is not overwritten.

The rendered-camera overlay uses capture-time bbox/LOS
(`publish_prediction:=False`), timestamp-matched camera orientation in the interceptor node,
and a bounded 0.25 s relative-state prediction to the control epoch. The general
tracker still defaults to prediction mode. The simulation gimbal flies the
tracking loop of `apm_bridge/parameters/sitl_parameters.yaml` - the vehicle's
since 2026-12-14: gain 2, maximum rate 600 deg/s, acceleration 900 deg/s²,
filter 0.12 s, rate feed-forward 1; body-motion stabilization remains active.
The runner overlays no gimbal value in the profile file (an airborne handover's
AIM line goes to the bridge as a launch argument). A sustained
large mid-course boresight error terminates the test and requests Rescue rather
than allowing continued blind flight; this scoring/safety check does not steer
the controller using ground truth. Near-pass camera error can grow as the target
fills/leaves the frame and is reported separately from the mid-course maximum.

After changing the ROS sources, rebuild the affected packages in the sourced
workspace; no UE restart is needed:

```bash
cd ~/workspace/fpv_ws
colcon build --packages-select apm_bridge --cmake-target custom_link_bridge_node
colcon build --packages-select drone_interceptor --cmake-target interceptor_node
colcon build --packages-select airsim_tracker --symlink-install
```

On 2026-10-15 the final repeated-run profile completed three consecutive
20/20 m/s ceiling trials in the **same UE process**, without restarting the game:

| Run | Closest 3D distance (m) | Intercept time (s) | Landing XY error (m) | Return |
| --- | --- | --- | --- | --- |
| 1 | 0.846894 | 6.443 | 0.01346 | Grounded, auto-disarmed |
| 2 | 0.955311 | 6.411 | 0.01013 | Grounded, auto-disarmed |
| 3 | 0.828669 | 6.611 | 0.00422 | Grounded, auto-disarmed |

All three retained target tracking through the intercept, passed the unchanged
1 m criterion, and left the target parked with API control disabled. The third
run's recorded maximum mid-course camera error (range greater than 12 m) was
5.74 degrees. Earlier debug misses are preserved as failures, not included in
this final matrix. A separate injected obstacle at the preferred balloon staging
point was rejected and an alternate column succeeded; a blocked endpoint failed
before arming and cleanup still completed. An absent RPC endpoint produced the
bounded endpoint-specific diagnostic rather than an immediate opaque retry error.

#### Six-scenario automated batch

`airsim_scenario_batch.py` flies the six standard geometries on an already
running simulator and writes the results and a summary:

| Scenario (`--scenarios` key) | Balloon orbit | Desired closing speed | Launch |
| --- | --- | --- | --- |
| `acceptance` | 8 m at 2.5 m/s | 30 m/s | unlatched tray |
| `handheld` | 8 m at 2.5 m/s | 30 m/s | hand-held launcher: balloon 9 deg up, 3.5 deg left, rolled 19 deg (alternating flight by flight with 7.3 / 0.6 / 0), sway 2 deg/s; the scripted pilot fires once the balloon sits where it is held |
| `latch` | 10 m at 3 m/s | 60 m/s | tray held 0.5 s after the first command |
| `fast` | 10 m at 3 m/s | 60 m/s | unlatched tray |
| `user` | 20 m at 5 m/s | 40 m/s | unlatched tray |
| `hover` | 20 m at 5 m/s | 40 m/s | RC takeoff, hover, handover at orbit phase 0 (`--no-launcher --handover-phase 0`) |

```bash
source /opt/ros/jazzy/setup.bash && source ~/workspace/fpv_ws/install/setup.bash
python3 src/test/sitl/airsim_scenario_batch.py --repeats 3            # all six, interleaved
python3 src/test/sitl/airsim_scenario_batch.py --scenarios handheld --repeats 4
python3 src/test/sitl/airsim_scenario_batch.py --analyze /tmp/bf_scenarios/<batch>   # summarise again
```

Each repetition flies every selected scenario once, so no scenario owns a
time window. The balloon offsets and everything else come from the profile
(`--config`); the scenario arguments are added on top and `--extra ARG`
(repeatable) is added last. The batch never starts or stops UE and refuses to
start another mission while one is running. Per flight, under
`<out>/<scenario>_r<i>/`, it keeps the mission's own artifacts (`mission/`),
the console log, the simulator's ground truth of both vehicles at 40 Hz
(`truth.csv`, column-compatible with the full-rate recorder), the MISSION
on/off transitions (`events.csv`) and `batch.json`.

Afterwards every flight is scored from those artifacts: outcome, closest
approach, the pre-strike miss (the collision response is dropped and the last
pre-strike relative state is carried to its closest approach, as
`tools/airsim_diag/summarize.py` does), the launch-phase verdict (`Ground
launch detected` and how the boost ended, read from `interceptor.log`; for the
handover: no boost and the interceptor's `Standing start` line), the orbit phase
and bearing at the `MISSION` acknowledgement of a handover,
the return-to-home outcome and whether the flight counts as complete (timeout,
balloon script exit, diverged simulator physics, an airborne handover that did
not start at the configured point, a hand-held launch that did not leave the
balloon off the camera axis by the hand's offset, sat rolled or swayed as
asked). Each scenario is then judged: hit rate at
least `--min-hit-rate` (default 100%), pre-strike miss median at most
`--max-median-miss` (0.5 m) and maximum at most `--max-miss` (1.0 m), every
launcher flight launched from the ground and ended its boost at the latch
release, every handover flew the from-rest laws (`Standing start`), every return
came to rest within 2 m of home. `summary.md` (Chinese) and
`results.json` go to the batch directory and the summary is printed. Exit
code: 0 every scenario passed, 1 at least one failed, 2 the batch did not
complete or could not be judged.

A pass is judged by its closest approach against 1.0 m. The mission loop
samples that range at about 15 Hz, 1.5-1.8 m of travel per sample at 25 m/s,
so on a direct strike the samples can straddle the closest approach and read
over 1.0 m ("missed pass ... from 1.02 m" on a pass that came within 0.26 m
and burst the balloon, 2026-12-25). Both scripts therefore also use the
interpolated closest approach, a cubic fit through the same samples: the
mission script judges by it and reports it as `interpolated`, and the batch
counts a strike from its own 40 Hz truth when the mission's verdict still says
miss (the flight is then labelled `命中(任务脚本记为…)` and `hit_evidence` in
`results.json` says what set it right). The simulator's contact record alone
is not a hit: the distance threshold stands.

Once the interceptor has struck the balloon the balloon script no longer
enforces its 2 m motion envelope (the hit is the event under test); in the
`Impulse` and `Push` contact modes the balloon flies back onto its reference
and the script logs the largest offset, in `Burst` it is parked where it
burst (below). If the balloon script dies for another reason after the
engagement, the mission still flies its return and reports the exit as the
run's error.

The strike itself is a finite-mass exchange (cosys_airsim
`FastPhysicsEngine::applySoftTargetContacts`, 2026-12-07; strengthened
2026-12-08 after the first version, 0.1 kg, read as a pass straight through
the balloon), evaluated from the two vehicles' kinematic states at 800 Hz,
not from UE contacts; the pawns ignore each other in their sweeps. Since
2026-12-08 it has three contact modes, chosen by
`FastPhysicsEngine.SoftTarget.ContactMode` in the simulator's settings file:

- `Impulse`: one exchange per encounter. The balloon answers as a free body
  of 1 kg, so the interceptor loses a third of its closing speed on a head-on
  hit (20 -> 13.3 m/s), 16-24 % of its speed on the oblique hits (the user
  scenario's balloon crosses at 5 m/s), and takes a turn capped at 8 rad/s
  (458 deg/s); the balloon is thrown off at 0.8 of the momentum-consistent
  speed, and the interceptor, still faster, stays inside the envelope and
  leaves it 0.1-0.6 s later.
- `Push`: the same first exchange, then another on every physics step on
  which the interceptor is still closing on the balloon. The balloon takes
  the consistent share (13.3 m/s after a centred 20 m/s strike) and the
  interceptor shoves it along for as long as it keeps closing: 0.03-0.4 s in
  flight, then the pair slides apart (a strike off the axis tilts the contact
  normal) or the interceptor drops below the balloon. Balloon 5-21 m off,
  back within 3.5-8 s. The interceptor does not pass through the balloon, so
  its closest approach is the contact distance, 0.7-1.0 m: the mission
  script's 1.0 m hit distance leaves little margin, and a Push strike that
  meets the balloon off centre can be logged as a miss.
- `Burst`: one exchange through `BurstMass` (0.2 kg, so the interceptor keeps
  about 90 % of its speed), then the balloon is gone. The engine parks it
  (motionless, kinematics locked), the simulator hides it, throws 14 pieces
  of its own material and keeps the burst in the balloon's collision record
  for any reader; the balloon script logs `balloon burst: struck at t=...`
  and only stays alive until the mission stops it. The balloon does not come
  back onto its orbit: the next reset brings it back (every mission starts
  with one; a balloon released by hand without a reset is put back by the
  simulator itself). The batch notes such a flight as `气球被撞破`.

The shipped settings file (`airsim_tracker/airsim_settings.json`, applied by
copying it to `~/Documents/AirSim/settings.json` and restarting the
simulator) selects `Burst`. Five-flight batches, one flight per scenario,
on the final build (2026-12-09 14:40-15:08; 15/15 returned): `Burst`
(`20261209-144023`, 5/5 hits, every scenario passed) truth speed
17.3-22.2 -> 15.8-20.2 m/s, pre-strike miss 0.05-0.30 m (median 0.19 m),
closest approach 0.15-0.43 m; `Impulse` (`20261209-145920`, 5/5 hits,
every scenario passed) 16.4-21.6 -> 12.4-14.9 m/s, pre-strike miss
0.06-0.44 m (median 0.24 m), closest approach 0.26-0.90 m, balloon
4.0-11.0 m off and back within 3.1-4.7 s; `Push` (`20261209-145052`, 4
strikes plus 1 pre-engagement `hover` tracker dismissal at 110 m, all 5
returned) 17.7-22.1 -> 12.8-14.6 m/s, pre-strike miss on struck flights
0.12-0.32 m, balloon 7.8-19.3 m off and back within 4.2-6.4 s, closest
approach 0.79-1.03 m (`latch` and `user` hit; `acceptance` 1.00 m scored
`opening_range`, `fast` 1.03 m missed the 1.0 m hit gate and tripped the
attitude envelope). A wall would take 110 % of the speed and spin the
craft at thousands of deg/s (7-15 m/s lost and 8-46 m of altitude before
the 2026-12-07 change).

A hit is still scored from the mission script's sampled closest approach
(<= 1.0 m; the balloon script's 3 m proximity check only lifts its 2 m
motion envelope and records the strike note), while the pre-strike miss is
extrapolated from the truth sample immediately before the strike. The
strike itself is identified as the first truth sample after the simulator
answered it: from the first sample within 5 m up to one past the closest
approach (skipping consecutive sample pairs spaced more than
`max(0.06, 2.4 * median_dt)` s apart so a recorder gap is not mistaken for
a strike), the balloon's velocity having changed by more than 2 m/s since
the sample before (it is thrown, shoved or parked; nothing else moves it
that fast), or else the interceptor's speed having fallen by more than
3 m/s. The balloon comes first because the interceptor's speed loss depends
on the geometry: until 2026-12-09 the speed rule alone missed oblique hits
(`strike=False` where the speed drop was under 3 m/s, as well as Burst
strikes) and fell back to the post-exchange closest/last-closing sample
(the user scenario at 0.74-0.84 m where the pass had come within
0.29-0.44 m). `--analyze` overwrites `results.json` and on batches flown
before that date no longer reproduces their stored miss figures (any
`results_before_strike_rule.json` copies in `/tmp/bf_scenarios` were
saved manually before re-analysing). The per-flight `有碰撞` note comes
from the same rule or from the balloon script's burst line, and
`tools/airsim_diag/summarize.py` finds the strike the same way.

The strike leaves the interceptor turning. With the 1 kg modes the truth
rate peaks at 140-485 deg/s (the 8 rad/s cap, plus the controller's own
commands) and the heading is typically 50-125 deg off within 0.7 s; with
`Burst` 73-446 deg/s and 4-119 deg. The node is guiding only until the
tracker loses the balloon 0.6-0.8 s after the strike as the interceptor
passes it, and the node's terminal-dropout COAST (1.5 s) then repeats its
last command. When the strike had already turned the heading, that command
is a roll rate of 70-100 deg/s: in 10 of 67 strikes over 2026-12-08/09
`|roll|` crossed 89 deg 1.2-2.7 s after the strike (up to 2.8 s past
90 deg); 8 recovered by themselves and returned, while the 2 that missed
the 1.0 m hit gate (closest approach 1.02 m and 1.03 m, both in `Push`,
where supervision stayed active past 1.2 s) tripped the mission script's
attitude envelope (`|roll|` or `|pitch|` past 89 deg) and recovered via
RTH. `MaxTurnRate` only shrinks the heading error that produces that
command; the direct levers are in the node (the frozen roll rate, the
length of COAST).

The simulator's log (`Unreal/Environments/Blocks/Saved/Logs/Blocks.log`;
each start moves the previous one to `Blocks-backup-<time>.log`) says what
is in force and what each strike did: `AirSim soft target registered:
TargetDrone, <Mode> mode, ...` at start; `AirSim soft target contact #N:
Copter struck|burst the balloon; the striker went from A m/s before the
encounter's first exchange to B m/s after exchange k of it, ...` at a
strike (#N counts the exchanges of the simulator session, k is 1 unless the
frame's first look fell on a later one); `AirSim soft target push ended: N
exchanges over T s, ...` when an encounter had more than one exchange; `AirSim
soft target burst: pawn hidden at ..., 14 pieces, skin yes`.

The strength is tunable without a rebuild under `FastPhysicsEngine` /
`SoftTarget` in the same file: `ContactMode` (`Impulse`, `Push` or `Burst`,
in any case with blanks around; anything else is logged and read as
`Impulse`), `EffectiveMass` (kg, `Impulse` and `Push`; on a centred hit the
interceptor loses `mass / (2 + mass)` of its closing speed; <= 0 switches
those modes off), `BurstMass` (kg, `Burst` only, where `EffectiveMass` plays
no part; 0 is a burst without an impulse, negative switches `Burst` off),
`Radius` (<= 0 switches everything off), `MaxTurnRate` (rad/s cap on the
turn, per encounter; <= 0: none), `BalloonShare` (`Impulse` only: thrown
speed as a fraction of the momentum-consistent one), `ArmScale` (the lever
below the cap), `Restitution`. A value of the wrong type is logged by
key name and only that key keeps its default. A diverged simulator is
flagged only from the flight's own start
(the recorder starts before the mission script resets the simulator), and
the mission script ends a return at once when the craft's speed passes
100 m/s.

#### Fast Rescue descent and touchdown detection

`gps_rescue_descend_rate=200` and `gps_rescue_landing_rate=50` request 2 m/s
descent above the Rescue return-altitude boundary and 0.5 m/s below it.
With `gps_rescue_return_alt=8`, braking at that boundary can briefly stop the
vehicle around 6.7 m. That is not touchdown. Once descent had been established,
the old detector allowed quiet-time accumulation at any altitude and could
auto-disarm during this transient.

The shared mission/geofence/Rescue landing detector now requires the vehicle to
remain below `ap_landing_altitude` (default 4 m) before accumulating touchdown
quiet time. Leaving that near-ground envelope resets the timer. The descent-
established check and sustained stopped-descent/vertical-velocity conditions
still apply. The 8 m speed-transition boundary is **not** a landing-completion
height; do not raise the landing envelope to match it. The simulation runner
continues to require fresh physical home contact and a settled, grounded disarm.

Two same-UE full-loop trials on 2026-10-15 retained the 200/200/50 cm/s
ascend/descent/landing profile and 300 cm/s return speed. Both stayed armed
through the stationary 6.7-6.8 m braking transient and landed with confirmed
contact before auto-disarming. Mean descent was 1.95-1.97 m/s above 10 m and
0.55-0.57 m/s during the final 1.5-4 m interval. Return durations were
71.09/71.93 s; landing XY errors were 0.0099/0.0033 m. The fix is in the
firmware: rebuild with `make TARGET=SITL` after changing it; no UE restart is
needed.

The generated base, pedestal, turntable, saddle and pitch cradle use existing UE
cube meshes with measured unit-size normalization. AIM is the bridge
profile's `gimbal.pitch_aim` (`apm_bridge/parameters/sitl_parameters.yaml`; 10 =
the camera requests 80 degrees above the body nose), and the launcher turns and
tilts the body to align that boresight with the target. The
virtual joint's 85-degree limit and simulated 65-degree arming allowance are
**SITL only**, not changes to the hardware model's default mechanical limits.

`airsim.LauncherLock.Copter 1` constrains only the mounted Copter while its real
sensor/controller updates continue with supporting gravity reaction. The
first interceptor body-rate command releases it with `airsim.LauncherLock.Copter 0`;
normal flight physics and collision response then apply. The cradle levels only after at least 5 m separation; its landing saddle is then
centered under the original mounted launch/home position, not the displaced pivot.
This platform path starts `MISSION` on the mount
instead of using the legacy 4 m hover handover.

The simulator bridge profile (`apm_bridge/parameters/sitl_parameters.yaml`, with
`gimbal.mission_on_ground: true`) allows MISSION gimbal stabilization before
airborne confirmation; since 2026-12-14 it is the only bridge profile the runner
launches, launcher or not. The AirSim gimbal retains a world-referenced boresight
through body motion. The tracker discards repeated/out-of-order prediction
timestamps instead of resetting a valid LOS, and the image-capture cache isolates
different cameras and image request types. The interception profile uses
short-horizon IMU axial-speed aiding and disables noisy augmented-PN acceleration
feed-forward; no target ground truth is fed into guidance.

The high-speed profile adds coordinated stopping rather than simply increasing
the two speed ceilings (historical: the 2026-10-14 profile; the packaged yaml
has moved on since, its own comments are current):

- `controller.vertical_brake_accel=6` and `vertical_brake_delay=0.5` bound the
  vertical reference by `v*delay + v*v/(2*accel) <= abs(dz)`.
- `controller.visual_speed_gain=600` caps axial speed by `600/bbox_size_px`,
  independent of monocular range-scale errors. With this option enabled, the
  vertical reference is also bounded by `axial_reference*abs(dz)/horizontal_range`.
  Thus image-based horizontal braking cannot leave the climb running at full
  speed and carry the vehicle above the target. The pixel gain is specific to
  the 1536x960, 72-degree camera; recalibrate it for different optics.
- Axial/vertical velocity gains are 1.5/4, lateral PN gain is 2.5, terminal
  lateral decay is 0.1, and observability dither is reduced to 0.1 m/s^2.
  Axial deadband is 0.05 m/s so low-speed terminal closure does not stall.
  (That profile carried perception position/size standard-deviation entries
  of 12/3 pixels; no profile does since 2026-12-28.)
- Estimated capture range is 0.5 m, not the old 2 m early-hold trigger.
  This does **not** change the independent common-world 1 m hit criterion.

The packaged `interceptor_params.yaml` descends from these validated 20/20
Camera8 controller settings; of the entries above, the capture range, the
deadband, `K_az` (4.0) and `vertical_brake_delay` (the brake itself is off)
are the ones it still carries (see the status note of 2026-12-28).
The `topics` block controls all five input subscriptions and
both output publishers, including the camera-orientation input `topics.gimbal`.
Names are applied at startup and follow normal ROS namespace/remapping rules.
The packaged Bool mission input is `/fpv/mission_start`; without a parameter
file its compatibility default remains `/fpv/mission_launch`. The Header
MISSION/OFF trigger uses `topics.mission_launch` (`/fpv/tracker_trigger`).
Topic-binding regressions can be run in a sourced ROS workspace without AirSim
or a mission trigger:

```bash
ROS_DOMAIN_ID=178 /usr/bin/python3 \
    ~/workspace/fpv_ws/src/drone_interceptor/test/interceptor_topics_test.py -v
```

The node's code-level defaults for optional limits remain disabled when no
parameter file is loaded. The runner still writes `interceptor_parameters.yaml`
to record the effective configuration and apply requested speed overrides.
The algorithm YAML alone does not configure the tracker, bridge/gimbal, flight
controller PID tuning, launcher preparation, or test safety supervision.

The packaged profile enables `estimation.gyro_attitude_during_mission`: body-to-world
attitude is seeded from the settled prelaunch FC orientation, then propagated
with the measured body gyro during the short engagement. This avoids feeding
acceleration-induced FC tilt corrections into the companion's gravity subtraction
and velocity integration. Outside MISSION, the companion again uses FC orientation.
Betaflight keeps its normal `imu_dcm_kp=2500` for GPS Rescue and landing; the
temporary 500-gain experiment was not retained because return-flight drift occurred.
Neither simulator attitude nor target ground truth is injected into guidance.
`trajectory.csv` records the FC's ENU quaternion as well as simulator attitude,
and controller logs include IMU axial/vertical speed for comparison.

A three-ray, +/-1 m launch corridor check rejects near obstacles. Any new
non-target collision during the engagement causes an emergency stop, not a
continued blind return attempt. Tracking loss without collision requests Rescue;
the test supervisor also ends a missed pass if common-world range reopens by
more than 8 m from its closest approach. This ground-truth check only aborts the
test and requests Rescue; it is not a guidance input. An aborted Rescue is
reported immediately. These checks are not general-purpose
obstacle avoidance.

The earlier 12/10 m/s Camera8 trial on 2026-10-14 achieved a **0.870 m** closest approach in
**7.75 s**, with **13.32 m/s** peak speed, and landed **0.026 m** from the
launch point. A subsequent settled-hover-target trial also passed the strict
1 m intercept criterion and returned.

The 2026-10-14 high-speed profile was then validated in four consecutive full-loop
trials with a settled hovering balloon approximately 70 m horizontally away and
45 m above launch:

| Guidance/climb ceilings (m/s) | Run | Closest (m) | Intercept (s) | Peak 3D speed (m/s) | Peak climb (m/s) | Landing XY error (m) |
| --- | --- | --- | --- | --- | --- | --- |
| 20 / 20 | 1 | 0.841938 | 6.799 | 18.039 | 10.529 | 0.0201 |
| 25 / 25 | 1 | 0.974968 | 7.245 | 18.856 | 10.924 | 0.0491 |
| 20 / 20 | 2 | 0.858568 | 6.837 | 17.724 | 10.626 | 0.0409 |
| 25 / 25 | 2 | 0.922721 | 6.522 | 18.930 | 11.626 | 0.0252 |

All four final trials met the unchanged 1 m common-world criterion, returned,
made fresh upward-facing contact on the home saddle, and auto-disarmed. No
non-target engagement collision was recorded in this final matrix. Earlier
failed debug trials remain failures and are not included as passes.
Repeat the command above with both speed arguments set to 25 for the second
validated ceiling pair; the rest of the profile is identical. (Historical
command of 2026-10-14: the runner's only speed argument today is
`--guidance-speed`; the climb and sink ceilings are `physics.v_climb` / `physics.v_descent` in the
packaged yaml.)

These numbers distinguish **configured speed ceilings** from **measured speed**.
The short 45 m climb includes acceleration and terminal braking; these tests
do not demonstrate an actual 20 m/s climb or certify other geometries, moving
targets, or hardware. Matching algorithm parameters does not replace the complete
mission workflow and its other component settings.

Artifacts additionally include `aim_camera.png`, `launcher_overview.png`,
`bridge_parameters.yaml`, mounted pose/IMU agreement, clearance distances,
release timing and peak speed.

## Support and Developers Channel

There's a dedicated [Discord server](https://discord.gg/n4E6ak4u3c) for help, support and general community.

## Betaflight Application

To configure Betaflight you should use the [Betaflight App](https://app.betaflight.com). It is a progressive web app, so should always be the latest version.

## Contributing

Contributions are welcome and encouraged. You can contribute in many ways:

- implement a new feature in the firmware or in the app (see [below](#developers));
- documentation updates and corrections;
- How-To guides - received help? Help others!
- bug reporting & fixes;
- new feature ideas & suggestions;
- provide a new translation for the app, or help us maintain the existing ones (see [below](#translators)).

The best place to start is the Betaflight Discord (registration [here](https://discord.gg/n4E6ak4u3c)). Next place is the github issue tracker:

https://github.com/betaflight/betaflight/issues
https://github.com/betaflight/betaflight-configurator/issues

Before creating new issues please check to see if there is an existing one, search first otherwise you waste people's time when they could be coding instead!

If you want to contribute to our efforts financially, please consider making a donation to us through [PayPal](https://paypal.me/betaflight).

If you want to contribute financially on an ongoing basis, you should consider becoming a patron for us on [Patreon](https://www.patreon.com/betaflight).

## Developers

Contribution of bugfixes and new features is encouraged. Please be aware that we have a thorough review process for pull requests, and be prepared to explain what you want to achieve with your pull request.
Before starting to write code, please read our [development guidelines](https://www.betaflight.com/docs/development) and [coding style definition](https://www.betaflight.com/docs/development/CodingStyle).

GitHub actions are used to run automatic builds.

### Building with Docker/Devcontainers

A preconfigured [devcontainer](.devcontainer/README.md) is included for a consistent build environment across all platforms. This is the recommended approach for Windows developers:

```bash
# With VS Code: Install "Dev Containers" extension, open folder, and select "Reopen in Container"

# Or command-line only:
docker build -t betaflight-dev -f .devcontainer/containerfile .devcontainer/
docker run --rm -v "${PWD}:/workspace" -w /workspace betaflight-dev make TARGET=SPEEDYBEEF405WING
```

See the [devcontainer documentation](.devcontainer/README.md) for detailed setup instructions including hardware flashing.

## Translators

We want to make Betaflight accessible for pilots who are not fluent in English, and for this reason we are currently maintaining translations into 21 languages for Betaflight Configurator: Català, Dansk, Deutsch, Español, Euskera, Français, Galego, Hrvatski, Bahasa Indonesia, Italiano, 日本語, 한국어, Latviešu, Português, Português Brasileiro, polski, Русский язык, Svenska, 简体中文, 繁體中文.
We have got a team of volunteer translators who do this work, but additional translators are always welcome to share the workload, and we are keen to add additional languages. If you would like to help us with translations, you have got the following options:

- if you help by suggesting some updates or improvements to translations in a language you are familiar with, head to [crowdin](https://crowdin.com/project/betaflight-configurator) and add your suggested translations there;
- if you would like to start working on the translation for a new language, or take on responsibility for proof-reading the translation for a language you are very familiar with, please head to the Betaflight Discord chat (registration [here](https://discord.gg/n4E6ak4u3c)), and join the ['translation'](https://discord.com/channels/868013470023548938/1057773726915100702) channel - the people in there can help you to get a new language added, or set you up as a proof reader.

## Hardware Issues

Betaflight does not manufacture or distribute their own hardware. While we are collaborating with and supported by a number of manufacturers, we do not do any kind of hardware support.

If you encounter any hardware issues with your flight controller or another component, please contact the manufacturer or supplier of your hardware, or check [Discord](https://discord.gg/n4E6ak4u3c) to see if others with the same problem have found a solution.

## Betaflight Releases

You can find our release [here](https://github.com/betaflight/betaflight/releases) on Github and we also have more detailed [release notes](https://www.betaflight.com/docs/category/release-notes) at [betaflight.com](https://www.betaflight.com).

## Open Source / Contributors

Betaflight is software that is **open source** and is available free of charge without warranty to all users.

For a complete list of contributors (past and present) see [Github](https://github.com/betaflight/betaflight/graphs/contributors).
