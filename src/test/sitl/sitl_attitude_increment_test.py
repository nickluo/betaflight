#!/usr/bin/env python3
"""Disposable SITL only: the attitude-continuity link of simulator sessions - the 0x10 att_us
trailer, and the dated attitude increment of a 0x21 trailer (clPayloadHostImuInc_t) that the
controller inserts into its attitude solution and announces in 0x17.

  python3 src/test/sitl/sitl_attitude_increment_test.py [--binary obj/main/betaflight_SITL.elf]
"""
import argparse
import math
from pathlib import Path
import socket
import struct
import subprocess
import tempfile
import threading
import time

import numpy as np

from airsim_control_test import require_free_ports, stop_process
from sitl_custom_link_sim_test import Feed, Telemetry, wait_for

MSG_FC_FAST = 0x10
MSG_FC_ATTITUDE_INC = 0x17
MSG_HOST_IMU = 0x21
MAGIC = 0xA17C


class Recorder(Telemetry):
    """Telemetry that also keeps the raw 0x10 trailers and every 0x17 frame."""

    def __init__(self, sock):
        self.fast = []   # (recv, ts_us, att_us or None, (w, x, y, z) wire ints)
        self.inc = []    # (recv, at_us, (x, y, z) cdeg)
        self.fast_lengths = {}       # payload length -> frames, whole session
        self.fast_lengths_list = []  # (receive time, payload length), one entry per 0x10 frame
        super().__init__(sock)

    def recent_lengths(self, seconds):
        """payload length -> number of 0x10 frames received in the last `seconds`."""
        since = time.monotonic() - seconds
        lengths = {}
        for stamp, length in self.fast_lengths_list:
            if stamp >= since:
                lengths[length] = lengths.get(length, 0) + 1
        return lengths

    def _decode(self, msg_id, p, stamp):
        if msg_id == MSG_FC_FAST:
            self.fast_lengths[len(p)] = self.fast_lengths.get(len(p), 0) + 1
            self.fast_lengths_list.append((stamp, len(p)))
            if len(p) >= 28:
                self.fast.append((stamp, struct.unpack_from("<I", p, 0)[0], struct.unpack_from("<I", p, 24)[0],
                                 struct.unpack_from("<4h", p, 16)))
        elif msg_id == MSG_FC_ATTITUDE_INC and len(p) == 12:
            at, x, y, z = struct.unpack("<I3h", p[:10])
            self.inc.append((stamp, at, (x, y, z)))
        super()._decode(msg_id, p, stamp)


def quat(wire):
    q = np.array(wire, dtype=float) / 16384.0
    return q / np.linalg.norm(q)


def multiply(a, b):
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return np.array([w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
                     w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
                     w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
                     w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2])


def conjugate(a):
    return np.array([a[0], -a[1], -a[2], -a[3]])


def axis_angle(axis, degrees):
    half = math.radians(degrees) / 2.0
    return np.array([math.cos(half), *(math.sin(half) * a for a in axis)])


def angle_between(a, b):
    return math.degrees(2.0 * math.acos(min(1.0, abs(float(np.dot(a, b))))))


def imu_payload(ts_us):
    return struct.pack("<I3h3h4h", ts_us, 0, 0, 0, 0, 0, 1000, 16384, 0, 0, 0)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--binary", default=str(Path(__file__).resolve().parents[3] / "obj/main/betaflight_SITL.elf"))
    args = ap.parse_args()
    require_free_ports()
    failures = []

    def check(name, ok, detail=""):
        print(f"  {'PASS' if ok else 'FAIL'}  {name}{('  ' + detail) if detail else ''}")
        if not ok:
            failures.append(name)

    with tempfile.TemporaryDirectory(prefix="bf_att_inc_sitl_") as directory:
        config = Path(directory) / "config.cli"
        config.write_text("set small_angle = 180\nset runaway_takeoff_prevention = OFF\nset auto_disarm_delay = 0\n")
        provision = subprocess.run([args.binary, "--config", str(config)], cwd=directory,
                                  capture_output=True, text=True, timeout=30)
        assert provision.returncode == 0, provision.stdout + provision.stderr
        with (Path(directory) / "sitl.log").open("w") as log:
            process = subprocess.Popen([args.binary], cwd=directory, stdout=log, stderr=log)
            connection = feed = telemetry = None
            try:
                deadline = time.monotonic() + 10
                while connection is None:
                    assert process.poll() is None and time.monotonic() < deadline
                    try:
                        connection = socket.create_connection(("127.0.0.1", 5763), timeout=.2)
                    except ConnectionRefusedError:
                        time.sleep(.1)
                connection.settimeout(None)
                telemetry = Recorder(connection)
                feed = Feed(connection, threading.Lock())
                assert wait_for("fresh disarmed telemetry", lambda: telemetry.gyro() is not None)
                time.sleep(3.0)   # the estimate settles on the level, north-facing truth

                def send_increment(att_us, inc_cdeg, magic=MAGIC):
                    feed._send(MSG_HOST_IMU, imu_payload(int(time.monotonic() * 1e6) & 0xFFFFFFFF) +
                               struct.pack("<I3hH", att_us, *inc_cdeg, magic))

                def settled():
                    """(ts, att_us, quat) of the newest 0x10 frame."""
                    return telemetry.fast[-1][1:]

                # --- the 0x10 trailer: once the first 0x21 arrived, every frame carries the time of
                # the attitude solution's last update, which never runs ahead of the frame itself
                recent = [f for f in telemetry.fast if f[0] > time.monotonic() - 0.5]
                short_recent = sum(n for _, n in telemetry.recent_lengths(0.5).items() if _ != 28)
                check("every 0x10 frame of a simulator session carries the 4-byte att_us trailer",
                      short_recent == 0 and len(recent) > 80,
                      f"{short_recent} shorter frames in the last 0.5 s; before the first 0x21 "
                      f"the frames are {sorted(k for k in telemetry.fast_lengths if k != 28)} bytes")
                check("att_us never runs ahead of the frame's ts_us",
                      all(f[2] <= f[1] + 2000 for f in recent))
                dates = {f[2] for f in recent}
                check("att_us advances at about the attitude task's rate", 30 <= len(dates) <= 90,
                      f"{len(dates)} distinct att_us in the last 0.5 s (200 Hz frames, 100 Hz task)")

                # --- a 20 deg pitch increment dated now: announced, and in the attitude. The 0x10
                # quaternion is FLU body -> ENU world (the feeder's level, north-facing truth shows as a
                # 90 deg yaw), so the body rotation shows in it turned into that world frame.
                ts0, att0, wire0 = settled()
                q0 = quat(wire0)
                n_inc = len(telemetry.inc)
                n_fast = len(telemetry.fast)
                send_increment(att0, (0, 2000, 0))
                assert wait_for("0x17 after the increment", lambda: len(telemetry.inc) > n_inc and len(telemetry.fast) > n_fast)
                at, (ix, iy, iz) = telemetry.inc[n_inc][1:]
                check("0x17 carries the attitude time and the rotation it was dated with",
                      at == att0 and (ix, iy, iz) == (0, 2000, 0), f"at_us {at} vs {att0}, inc {(ix, iy, iz)}")
                # the frame in flight when the increment arrived was built before it: 10 ms on. The
                # feeder reports a level attitude, so the accelerometer fusion then pulls the 20 deg
                # back out: 10 x faster while disarmed.
                q1 = quat([f for f in telemetry.fast[n_fast:] if f[0] > telemetry.inc[n_inc][0] + 0.005][0][3])
                turned = multiply(q1, conjugate(q0))
                increment = axis_angle((0, 1, 0), 20.0)
                target = multiply(multiply(q0, increment), conjugate(q0))
                off_now = angle_between(turned, target)
                check("the increment is in the controller's attitude from the next frame on",
                      off_now < 1.5, f"{off_now:.2f} deg from a 20 deg body rotation about FLU y")

                # --- a trailer that is not an increment is ignored; the only attitude change
                # meanwhile is the accelerometer fusion working the 20 deg off
                n_inc = len(telemetry.inc)
                q_before = quat(telemetry.fast[-1][3])
                off_before = angle_between(q_before, q0)
                send_increment(settled()[1], (0, 0, 2000), magic=0x1234)
                time.sleep(0.3)
                old_format = imu_payload(int(time.monotonic() * 1e6) & 0xFFFFFFFF) + struct.pack("<3hH", 0, 0, 2000, MAGIC)
                feed._send(MSG_HOST_IMU, old_format)   # 32 bytes: the retired 8-byte trailer
                time.sleep(0.3)
                check("trailers with a wrong magic or of another size are not taken for an increment",
                      len(telemetry.inc) == n_inc)
                q_now = quat(telemetry.fast[-1][3])
                check("and they leave the attitude alone (it only drifts back towards level)",
                      angle_between(q_now, q0) < 0.8 * off_before and angle_between(q_now, q0) > 0.2 * off_before,
                      f"{off_before:.1f} deg off level before, {angle_between(q_now, q0):.1f} deg 0.6 s later")
                time.sleep(2.0)   # let the fusion finish before the dated test

                # --- dated: an increment for an attitude time in the past goes in between the
                # attitude task's updates around it, not onto the end. The controller remembers its
                # last 8 updates (80 ms), so: capture the date just after an attitude update, yaw the
                # body 15 deg, stop, let the task settle, and date the increment at the captured
                # time about 55 ms later.
                att_new = settled()[1]
                assert wait_for("a fresh attitude date", lambda: settled()[1] != att_new)
                t0 = time.monotonic()
                ts_d, att_d, wire_d = settled()
                q_d = quat(wire_d)
                feed.gyro_dps = (0.0, 0.0, 500.0)
                time.sleep(0.030)
                feed.gyro_dps = (0.0, 0.0, 0.0)
                att_stop = settled()[1]
                assert wait_for("attitude task ran on after the yaw", lambda: settled()[1] - att_stop > 20000)
                time.sleep(max(0.0, 0.055 - (time.monotonic() - t0)))
                ts_l, att_l, wire_l = settled()
                q_l = quat(wire_l)
                yawed = angle_between(q_l, q_d)
                age = (ts_l - att_d) / 1000.0
                check("the controller yawed in between, not long before the increment", yawed > 8.0 and age < 120.0,
                      f"{yawed:.1f} deg; the date is {age:.0f} ms older than the newest frame")

                n_inc, n_fast = len(telemetry.inc), len(telemetry.fast)
                send_increment(att_d, (0, 2000, 0))
                assert wait_for("0x17 after the dated increment", lambda: len(telemetry.inc) > n_inc and len(telemetry.fast) > n_fast)
                check("0x17 carries the old attitude time it was dated with", telemetry.inc[n_inc][1] == att_d,
                      f"{telemetry.inc[n_inc][1]} vs {att_d}")
                q2 = quat([f for f in telemetry.fast[n_fast:] if f[0] > telemetry.inc[n_inc][0] + 0.005][0][3])
                g = multiply(conjugate(q_d), q_l)
                dated = multiply(multiply(multiply(q_l, conjugate(g)), increment), g)
                undated = multiply(q_l, increment)
                off_dated = angle_between(q2, dated)
                off_undated = angle_between(q2, undated)
                check("an increment dated in the past is inserted between the updates around that time",
                      off_dated < 1.5 and off_undated > 3.5,
                      f"{off_dated:.2f} deg from the dated result, {off_undated:.2f} deg from appending it to the current attitude")
            finally:
                if feed is not None:
                    feed.stop()
                if connection is not None:
                    connection.close()
                if telemetry is not None:
                    telemetry.stop()
                stop_process(process)
    print("RESULT: " + ("PASS" if not failures else "FAIL"))
    return 0 if not failures else 1


if __name__ == "__main__":
    raise SystemExit(main())
