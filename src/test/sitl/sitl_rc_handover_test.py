#!/usr/bin/env python3
"""RC source arbitration check: UDP bridge -> custom-link HOST_RC handover timing.

Boots SITL on the harness physics (disarmed), streams RC on UDP :9004 with the joystick
bridge's own sender and a 0x23 HOST_RC stream with distinctive channels on tcp :5763, and
asserts the contract of `UDP_BRIDGE_RC_FRESH_MS` (src/main/rx/rx.c):

  * while the UDP bridge streams it owns rcData (the 0x23 stream is ignored)
  * after it stops, 0x23 takes over inside the FC's hold-last-valid-channels window
    (RXLOSS_TRIGGER_INTERVAL 150 ms + MAX_INVALID_PULSE_TIME_MS 300 ms) - later than the
    old 100 ms window, so a sender stall shorter than the window never injects the
    "all switches low" fallback frame (which the FC reads as the pilot dropping the ARM
    switch and costs an OFFBOARD mission its host authority)

Run:
    python3 src/test/sitl/sitl_rc_handover_test.py \
        [--binary obj/main/betaflight_SITL.elf] [--workdir /tmp/bf_rc_handover]

Uses ports 5761 / 5763 / 9004: not alongside an AirSim mission or another SITL.
"""

import argparse
import os
import socket
import subprocess
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import sitl_joystick as sj  # noqa: E402
import sitl_joystick_e2e_test as e2e  # noqa: E402  (config, stream, probe helpers)
from sitl_harness import FdmFeed, MotorFeed, RC_PORT, Sitl, wait_for  # noqa: E402

HOLD_WINDOW_MS = 150 + 300   # RXLOSS_TRIGGER_INTERVAL + MAX_INVALID_PULSE_TIME_MS (rx.c)
HOST_RC_ROLL = 1234          # distinctive: the UDP bridge never sends it (sticks are 1500)


def main():
    ap = argparse.ArgumentParser()
    default_binary = os.path.join(
        os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(
            os.path.abspath(__file__))))), "obj", "main", "betaflight_SITL.elf")
    ap.add_argument("--binary", default=default_binary)
    ap.add_argument("--workdir", default="/tmp/bf_rc_handover")
    args = ap.parse_args()
    binary = os.path.abspath(args.binary)

    # stale SITL/feeder processes poison the run (ports + eeprom)
    subprocess.run(["pkill", "-f", "^{}".format(binary)], check=False)
    time.sleep(1.0)
    os.makedirs(args.workdir, exist_ok=True)
    e2e.assert_no_stale_rc_feeder()

    sitl = Sitl(binary, args.workdir)
    cl_sock = cl_stream = sender = None
    try:
        sitl.provision(e2e.CONFIG_LINES)
        sitl.start()
        probe = e2e.Probe(sitl)

        # the UDP RC bridge under test: synthetic joystick state, real UDP stream
        state = sj.JoystickState(dict(e2e.TX16S_MAPPING))
        e2e.feed_init(state)
        sender = sj.RcSender(state.channels, ("127.0.0.1", RC_PORT))
        motors = MotorFeed()
        fdm = FdmFeed(motors)
        motors.start()
        fdm.start()
        sender.start()
        wait_for("GPS fix + RX recovery (arming flags clear)",
                 lambda: probe.arming_flags() == 0, timeout=40)

        cl_sock = socket.create_connection(("127.0.0.1", e2e.TCP_CUSTOM_LINK), 0.5)
        host_rc = [HOST_RC_ROLL, 1235, 1236, 1237] + [1250] * 12
        cl_stream = e2e.CustomLinkHostStream(
            cl_sock, host_rc, {"throttle": 1000, "rates": (0, 0, 0), "arm": 0})
        cl_stream.start()
        time.sleep(1.0)
        rc = probe.rc()
        assert rc[0] == 1500, "UDP bridge lost the channels while streaming: {}".format(rc[:8])
        e2e.log("UDP bridge owns rcData against the 0x23 stream")

        sender.stop()
        t_stop = time.monotonic()
        handover_ms = None
        while time.monotonic() - t_stop < 3.0:
            if probe.rc()[0] == HOST_RC_ROLL:
                handover_ms = (time.monotonic() - t_stop) * 1000.0
                break
            time.sleep(0.002)
        assert handover_ms is not None, "0x23 never took over after the bridge stopped"
        e2e.log("0x23 took over {:.0f} ms after the bridge stopped (hold window {} ms)".format(
            handover_ms, HOLD_WINDOW_MS))
        assert handover_ms < HOLD_WINDOW_MS, \
            "handover at {:.0f} ms is outside the FC's hold window ({} ms)".format(
                handover_ms, HOLD_WINDOW_MS)
        e2e.log("PASS")
        return 0
    finally:
        if cl_stream is not None:
            cl_stream.stop()
        if cl_sock is not None:
            cl_sock.close()
        if sender is not None:
            sender.stop()
        sitl.stop()


if __name__ == "__main__":
    sys.exit(main())
