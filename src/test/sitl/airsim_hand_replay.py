#!/usr/bin/python3
"""Replay the hand-held launcher's hand through the launcher's real aiming code, without a simulator.

AirsimLauncher.aim_at is driven with a Mock client, the clock ticking 25 ms, against the batch
geometry (balloon centre 60 m out and 50 m up, orbit r = 8 m at 2.5 m/s), for both real launches'
conditions and many seeds. Per tremor it prints:
  - over 5 s of each hold: where the balloon sat in the image (its sd, slow and fast parts, and
    rate rms) and the craft's gyro rms - the quantities the two real hand-held launches of
    2026-12-11 were measured with, so HandHeldLaunch.BANDS and TREMOR_DPS can be checked against
    them (bag 1: image sd 1.24 up / 1.62 left, bag 2: 0.80 / 0.61; fast 0.2-0.3; 2-2.6 deg/s;
    gyro 1.2-3.6 deg/s per axis);
  - at one instant: how far the balloon and the roll sit from where they are asked - the 99th
    percentile of which, and a little more, is what the batch allows a launch that was held
    exactly as asked when it has no record of the pilot's wait (HANDHELD_WANDER in
    airsim_scenario_batch.py);
  - how long the scripted pilot's wait for a settled hand would last from then on (the mission's
    wait_for_the_hand: inside its tolerance for 0.5 s, at most its cap).

    source /opt/ros/jazzy/setup.bash && source ~/workspace/fpv_ws/install/setup.bash
    /usr/bin/python3 src/test/sitl/airsim_hand_replay.py [seeds]

Run it whenever HandHeldLaunch.BANDS, the default tremor or the trigger tolerance change, and
resize what it says the batch's constants are sized on.
"""

import itertools
import math
import statistics
import sys
from pathlib import Path
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parent))
import cosysairsim as airsim                                     # noqa: E402
import airsim_intercept_mission as mission                       # noqa: E402
from airsim_launcher import AirsimLauncher, HandHeldLaunch, image_position, quaternion_rpy  # noqa: E402

PIVOT = (-398.08, 1.78, -3.044)              # the launcher's pivot in the batch's geometry
CRAFT = (-397.61, 1.80, -3.42)               # the craft mounted on it
BALLOON = (PIVOT[0] + 60.0, 1.78, -53.64)    # balloon_x = 60, 50 m up
CONDITIONS = {"9.0/3.5, rolled 19": (9.0, 3.5, 19.0), "7.3/0.6, unrolled": (7.3, 0.6, 0.0)}
TREMORS = (1.2, 2.0, 3.0, 4.2, 6.0, 10.0, 15.0)
DT = .025
SETTLE = 25.0                                # the launcher has arrived long before this
WINDOW = 5.0                                 # the statistics window, as for the bags


def split(series):
    """(slow, fast) sd: the slow part is the series' 1 s boxcar average."""
    width = int(round(1.0 / DT)) | 1
    pad = width // 2
    padded = [series[0]] * pad + series + [series[-1]] * pad
    slow = [statistics.mean(padded[i:i + width]) for i in range(len(series))]
    return statistics.pstdev(slow), statistics.pstdev([a - b for a, b in zip(series, slow)])


def rms(values):
    return math.sqrt(statistics.pvariance(values))


def hold(condition, tremor, seed, phase):
    """One held launch, as the launcher would fly it: the balloon's image position over the
    statistics window and after it, the craft's body rates in the window, and the commanded roll
    at the end of the window."""
    client = Mock()
    client.simListSceneObjects.return_value = []
    client.simListAssets.return_value = ["EditorCube"]
    client.simGetObjectPose.return_value = airsim.Pose(airsim.Vector3r(0, 0, 0), quaternion_rpy(0, 0, 0))
    client.simGetVehiclePose.return_value = airsim.Pose(airsim.Vector3r())
    client.simSpawnObject.side_effect = lambda name, *args: name
    client.simRunConsoleCommand.return_value = True
    hand = HandHeldLaunch(*condition, tremor, seed=seed)
    launcher = AirsimLauncher(client, "127.0.0.1", 41451, aim_pitch_deg=10.0, handheld=hand)
    launcher.build(0)
    image, rates, roll = [], [], None
    ticks = int((SETTLE + WINDOW + mission.HAND_TRIGGER_WAIT_S + 1.0) / DT)
    with patch("airsim_launcher.time.monotonic", side_effect=itertools.count(1, DT)):
        for i in range(ticks):
            t = i * DT
            angle = phase + 2.5 / 8.0 * t
            rel = (BALLOON[0] - CRAFT[0] + 8 * math.cos(angle),
                   BALLOON[1] - CRAFT[1] + 8 * math.sin(angle), BALLOON[2] - CRAFT[2])
            launcher.aim_at(tuple(p + r for p, r in zip(launcher.position, rel)))
            if t >= SETTLE:
                unit = [v / math.hypot(*rel) for v in rel]
                roll_now, pitch, yaw = launcher.commanded     # (roll, pitch, yaw)
                up, left = image_position(yaw, pitch, roll_now, unit, 10.0)
                image.append((math.degrees(up), math.degrees(left)))
                if t < SETTLE + WINDOW:
                    w = client.simSetKinematics.call_args.args[0].angular_velocity
                    rates.append((math.degrees(w.x_val), math.degrees(w.y_val), math.degrees(w.z_val)))
                elif roll is None:
                    roll = math.degrees(roll_now)
    return image, rates, roll


def pilot_wait(image, condition, tremor):
    """Seconds the scripted pilot waits from the end of the window for the balloon to sit within
    the mission's tolerance of the ask for its dwell (None: it never does within the cap)."""
    tolerance = mission.HAND_TRIGGER_TOLERANCE_DEG + mission.HAND_TRIGGER_TREMOR_SHARE * tremor
    inside = int(round(mission.HAND_TRIGGER_DWELL_S / DT))
    first = int(WINDOW / DT)
    for k in range(len(image) - first - inside):
        block = image[first + k:first + k + inside]
        if all(max(abs(up - condition[0]), abs(left - condition[1])) <= tolerance for up, left in block):
            return k * DT
    return None


def percentile(values, fraction):
    ordered = sorted(values)
    return ordered[min(len(ordered) - 1, int(fraction * len(ordered)))]


def main():
    seeds = int(sys.argv[1]) if len(sys.argv) > 1 else 48
    print(f"hand: bands {HandHeldLaunch.BANDS}, default tremor {HandHeldLaunch.TREMOR_DPS} deg/s; "
          f"{seeds} seeds round the orbit\n")
    print(f"{'deg/s':>5} {'condition':20} | {'sd up/left':>13} {'slow up/left':>12} {'fast up/left':>12} "
          f"{'rate up/left':>12} {'gyro x/y/z':>13} | {'one instant, p99: up':>21} {'left':>6} {'roll':>6} "
          f"{'cam p1':>7} | pilot's wait: median   p95  never")
    for tremor in TREMORS:
        for name, condition in CONDITIONS.items():
            runs = [hold(condition, tremor, 900 + k, k * 2 * math.pi / seeds) for k in range(seeds)]
            n = int(WINDOW / DT)
            window = [image[:n] for image, _, _ in runs]
            per_window = lambda axis, part: statistics.mean(
                split([v[axis] for v in w])[part] for w in window)
            up_sd = statistics.mean(statistics.pstdev([u for u, _ in w]) for w in window)
            left_sd = statistics.mean(statistics.pstdev([l for _, l in w]) for w in window)
            rate = tuple(statistics.mean(rms([(b[axis] - a[axis]) / DT for a, b in zip(w, w[1:])])
                                         for w in window) for axis in (0, 1))
            gyro = [statistics.mean(rms([r[axis] for r in rates]) for _, rates, _ in runs) for axis in range(3)]
            last = [image[n] for image, _, _ in runs]
            off = lambda values, ask: percentile([abs(v - ask) for v in values], .99)
            camera = sorted(math.hypot(u, l) for u, l in last)
            waits = [pilot_wait(image, condition, tremor) for image, _, _ in runs]
            done = [w for w in waits if w is not None]
            print(f"{tremor:5.1f} {name:20} | {up_sd:6.2f}/{left_sd:<6.2f} {per_window(0, 0):5.2f}/{per_window(1, 0):<6.2f} "
                  f"{per_window(0, 1):5.2f}/{per_window(1, 1):<6.2f} {rate[0]:5.1f}/{rate[1]:<6.1f} "
                  f"{gyro[0]:4.1f}/{gyro[1]:<4.1f}{gyro[2]:<4.1f} | {off([u for u, _ in last], condition[0]):21.2f} "
                  f"{off([l for _, l in last], condition[1]):6.2f} {off([r for _, _, r in runs], condition[2]):6.2f} "
                  f"{camera[max(0, int(.01 * len(camera)) - 1)]:7.2f} | "
                  f"{(percentile(done, .5) if done else float('nan')):11.1f} s "
                  f"{(percentile(done, .95) if done else float('nan')):5.1f} s {sum(w is None for w in waits):3d}/{seeds}")
    print("\nthe real hands, last 5 s before MISSION: bag1 image sd 1.24/1.62, slow 1.17/1.54, fast 0.19/0.25, "
          "rate 2.1/2.5 deg/s, gyro 1.5-2.3;\n   bag2 sd 0.80/0.61, slow 0.69/0.48, fast 0.26/0.23, rate 2.6/2.2, "
          "gyro 1.2-3.6 deg/s.")


if __name__ == "__main__":
    main()
