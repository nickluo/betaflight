#!/usr/bin/env python3
"""Camera8-referenced virtual yaw/pitch launcher for AirSim SITL.

The launcher constrains the Copter only while mounted. After release, AirSim
physics and Betaflight alone drive the vehicle; the pad levels for return.

With a HandHeldLaunch it is held by a person instead of its auto-aim: the
balloon is kept off the image centre, the craft is rolled and the hand sways.
"""

import collections
import math
import random
import threading
import time

import cosysairsim as airsim


def quaternion_rpy(roll, pitch, yaw):
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return airsim.Quaternionr(sr * cp * cy - cr * sp * sy,
                             cr * sp * cy + sr * cp * sy,
                             cr * cp * sy - sr * sp * cy,
                             cr * cp * cy + sr * sp * sy)


def rotate(q, v):
    x, y, z, w = q.x_val, q.y_val, q.z_val, q.w_val
    return (
        (1 - 2 * (y*y + z*z)) * v[0] + 2 * (x*y - w*z) * v[1] + 2 * (x*z + w*y) * v[2],
        2 * (x*y + w*z) * v[0] + (1 - 2 * (x*x + z*z)) * v[1] + 2 * (y*z - w*x) * v[2],
        2 * (x*z - w*y) * v[0] + 2 * (y*z + w*x) * v[1] + (1 - 2 * (x*x + y*y)) * v[2])


def launcher_angles(position, target, aim_pitch_deg):
    delta = tuple(t - p for p, t in zip(position, target))
    bearing = math.atan2(delta[1], delta[0])
    elevation = math.atan2(-delta[2], math.hypot(delta[0], delta[1]))
    # Camera AIM boresight is 90 - pitch_aim above body forward (body-relative, the
    # same on any mount: the pitch JOINT is that elevation minus the mount's zero
    # elevation, e.g. -pitch_aim on the upright mount; the bridge parameter is ROS
    # FLU body-relative pitch -90 + pitch_aim, up = -90 deg). Not world pitch.
    body_pitch = elevation - math.radians(90.0 - aim_pitch_deg)
    if abs(body_pitch) > math.radians(65):
        raise RuntimeError("target requires launcher tilt beyond 65 degrees")
    return bearing, body_pitch, elevation


class HandHeldLaunch:
    """A person holding the launcher instead of its auto-aim.

    The balloon is kept off the image centre (target_up_deg above it, target_left_deg to its
    left), the craft is rolled by roll_deg and the hand sways: tremor_dps is the rms angular
    rate of that sway per axis. The two hand-held launches of 2026-12-11 began 9.0 deg up and
    3.5 deg left with the craft rolled 19 deg, and 7.3 up and 0.6 left unrolled; over the 5 s
    before each MISSION the craft's gyro rms was 1.5-2.3 and 1.2-3.6 deg/s per axis. The hand
    also wanders: at any one moment the balloon is within 2.1 deg up or down and 3.5 deg left or
    right of where it is asked in 99 of 100 flights at 2 deg/s. A scripted launch waits for it to
    settle (the mission's wait_for_the_hand); each real one was fired with it within half a
    degree of its launch position over the 3 s before MISSION.
    """

    # Sway bands: (lowest, highest) frequency in Hz and the share of the rate power in it, sized
    # on those two launches (/fpv/target_los of their bags, last 5 s before MISSION): the balloon
    # moved in the image 0.8-1.6 deg rms, 0.2-0.3 deg of it fast, at 2-2.6 deg/s - a fine tremor
    # near 1-2 Hz carrying most of the motion, on a slow wander of a degree or two. With these
    # bands and 2 deg/s the launcher's own replay gives 0.8-1.0 deg rms (0.2-0.3 fast), 1.9-2.5
    # deg/s and a gyro rms of 1.5-2.5 deg/s, inside the two launches' range on every count.
    # (Until 2026-12-16 60% of the power was in 0.15-0.4 Hz: twice the real wander, and a slow
    # offset that stayed over the whole hold, so a launch asked 7.3 deg up could be made at 3.)
    BANDS = ((.08, .2, .15), (.7, 1.6, .6), (2.5, 6., .25))
    TARGET_UP_DEG = 9.0
    TARGET_LEFT_DEG = 3.5
    ROLL_DEG = 19.0
    TREMOR_DPS = 2.0

    def __init__(self, target_up_deg=None, target_left_deg=None, roll_deg=None, tremor_dps=None,
                 seed=None):
        # None is "not given": the mission's options default to None so it can tell an option
        # set without --handheld-launcher from one left alone.
        self.target_up_deg = float(self.TARGET_UP_DEG if target_up_deg is None else target_up_deg)
        self.target_left_deg = float(self.TARGET_LEFT_DEG if target_left_deg is None else target_left_deg)
        self.roll_deg = float(self.ROLL_DEG if roll_deg is None else roll_deg)
        self.tremor_dps = float(self.TREMOR_DPS if tremor_dps is None else tremor_dps)
        if not all(math.isfinite(v) for v in (self.target_up_deg, self.target_left_deg,
                                              self.roll_deg, self.tremor_dps)) or self.tremor_dps < 0:
            raise ValueError("hand-held launcher angles must be finite and the tremor not negative")
        # None: every flight sways differently; the seed that was drawn is kept for a replay.
        self.seed = random.SystemRandom().randrange(1 << 30) if seed is None else int(seed)
        rng = random.Random(self.seed)
        rms = math.radians(self.tremor_dps)
        self.terms = []
        for _ in range(3):                       # roll, pitch, yaw
            axis = []
            for low, high, share in self.BANDS:
                frequency = rng.uniform(low, high)
                # A sine of rate amplitude A*w has rms A*w/sqrt(2): give the band its share.
                axis.append((2 * math.pi * frequency, math.sqrt(2 * share) * rms / (2 * math.pi * frequency),
                             rng.uniform(0, 2 * math.pi)))
            self.terms.append(tuple(axis))
        self.terms = tuple(self.terms)

    def sway(self, t):
        """(roll, pitch, yaw) the hand adds `t` seconds after aiming began (rad)."""
        return tuple(sum(a * math.sin(w * t + p) for w, a, p in axis) for axis in self.terms)

    def target_offset_deg(self):
        """Angle between the camera axis and the balloon while held."""
        return math.hypot(self.target_up_deg, self.target_left_deg)

    def description(self):
        return {"target_up_deg": self.target_up_deg, "target_left_deg": self.target_left_deg,
                "roll_deg": self.roll_deg, "tremor_dps": self.tremor_dps, "seed": self.seed,
                # which hand this is: the analysis sizes what it allows a launch by these
                "sway_bands": [tuple(band) for band in self.BANDS]}


def image_position(yaw, pitch, roll, direction, aim_pitch_deg):
    """(up, left) angles in rad at which the unit NED `direction` appears in the image of the
    AIM-line camera carried by a craft at (yaw, pitch, roll). The camera is the craft turned
    90 - aim_pitch_deg nose-up: its boresight is that far above the nose, its right is the
    craft's right and its down points aim_pitch_deg below the nose (its top, aim_pitch_deg
    behind the nose: the camera right side up, looking up)."""
    q = quaternion_rpy(roll, pitch, yaw)
    x, y, z = rotate(airsim.Quaternionr(-q.x_val, -q.y_val, -q.z_val, q.w_val), direction)
    a = math.radians(aim_pitch_deg)
    across, down = x * math.sin(a) - z * math.cos(a), x * math.cos(a) + z * math.sin(a)
    return (math.atan2(-down, math.hypot(across, y)), math.atan2(-y, across))


def held_attitude(direction, aim_pitch_deg, up, left, roll):
    """(yaw, pitch, roll) of a craft whose AIM-line camera shows `direction` (unit NED, craft to
    balloon) `up` above and `left` left of the image centre while the craft is rolled `roll`
    (angles in rad). The camera has one axis: its boresight is fixed in the craft's symmetry
    plane, 90 - aim_pitch_deg above the nose, and turns with the craft's roll and yaw, so a
    roll swings it sideways (19 deg of roll: 24 deg of azimuth at the acceptance geometry) and
    the craft has to be yawed and pitched to keep the balloon where the hand holds it."""
    a = math.radians(aim_pitch_deg)
    # The balloon as the camera has to show it (x boresight, y right, z down), in the craft's axes.
    x = math.cos(up) * math.cos(left) * math.sin(a) - math.sin(up) * math.cos(a)
    y = -math.cos(up) * math.sin(left)
    z = -math.cos(up) * math.cos(left) * math.cos(a) - math.sin(up) * math.sin(a)
    # craft = Rz(yaw) * Ry(pitch) * Rx(roll), so undo the roll first, then pitch, then yaw.
    v = (x, y * math.cos(roll) - z * math.sin(roll), y * math.sin(roll) + z * math.cos(roll))
    # Yaw does not change a vertical component, so pitch alone must give `v` the balloon
    # direction's: two pitches do (the other one flies away from the balloon), then the yaw.
    reach = math.hypot(v[0], v[2])
    if reach < 1e-9 or abs(direction[2]) > reach * (1 + 1e-9):
        raise RuntimeError(f"a craft rolled {math.degrees(roll):.0f} deg cannot show a balloon "
                           f"{math.degrees(math.atan2(-direction[2], math.hypot(*direction[:2]))):.0f} deg "
                           "up where asked")
    turn = math.atan2(v[0], v[2])
    around = math.acos(max(-1.0, min(1.0, direction[2] / reach)))
    level = (math.atan2(-direction[2], math.hypot(*direction[:2]))
             - math.radians(90.0 - aim_pitch_deg))
    pitch = min((-turn + sign * around for sign in (1, -1)),
                key=lambda p: abs(math.remainder(p - level, 2 * math.pi)))
    # One turn has two pitch representations; the guard and the ramp need the one near the
    # level attitude (Ry(theta + 2*pi) is the same rotation, but +302 deg is not a pitch).
    pitch = level + math.remainder(pitch - level, 2 * math.pi)
    ahead = v[0] * math.cos(pitch) + v[2] * math.sin(pitch)
    yaw = math.remainder(math.atan2(direction[1], direction[0]) - math.atan2(v[1], ahead), 2 * math.pi)
    shown = image_position(yaw, pitch, roll, direction, aim_pitch_deg)
    if max(abs(s - w) for s, w in zip(shown, (up, left))) > 1e-6:
        raise RuntimeError("hand-held attitude does not show the balloon where it was asked")
    return yaw, pitch, roll


def held_angles(position, target, aim_pitch_deg, hand):
    """launcher_angles() for a hand-held launcher: (yaw, pitch, roll).

    The limit is the launcher's tilt - what the craft's arming checks see (small_angle) - not
    its pitch alone: roll adds to it, acos(cos(pitch)*cos(roll))."""
    delta = tuple(t - p for p, t in zip(position, target))
    direction = tuple(v / math.hypot(*delta) for v in delta)
    yaw, pitch, roll = held_attitude(direction, aim_pitch_deg, math.radians(hand.target_up_deg),
                                     math.radians(hand.target_left_deg), math.radians(hand.roll_deg))
    tilt = math.acos(max(-1.0, min(1.0, math.cos(pitch) * math.cos(roll))))
    if tilt > math.radians(65):
        raise RuntimeError(f"target requires a launcher tilt of {math.degrees(tilt):.1f} degrees, "
                           "beyond 65")
    return yaw, pitch, roll


def move_actor(client, name, pose):
    if client.simSetObjectPose(name, pose, True):
        return
    # UE reports False for an unchanged transform; verify the requested goal.
    actual = client.simGetObjectPose(name)
    a, p = actual.position, pose.position
    qa, qp = actual.orientation, pose.orientation
    dot = sum(a*b for a, b in zip((qa.x_val, qa.y_val, qa.z_val, qa.w_val),
                                  (qp.x_val, qp.y_val, qp.z_val, qp.w_val)))
    norm = math.sqrt((qa.x_val**2+qa.y_val**2+qa.z_val**2+qa.w_val**2) *
                     (qp.x_val**2+qp.y_val**2+qp.z_val**2+qp.w_val**2))
    distance = math.dist((a.x_val, a.y_val, a.z_val), (p.x_val, p.y_val, p.z_val))
    if (not math.isfinite(distance) or norm < 1e-6 or not math.isfinite(norm)
            or distance > .001 or abs(dot/norm) < math.cos(.001/2)):
        raise RuntimeError(f"launcher actuator {name} did not reach requested pose")


class AirsimLauncher:
    VEHICLE = "Copter"
    TARGET = "TargetDrone"
    MOUNT_OFFSET = .60
    # Saddle rests flush on the tray top (-0.06 m along tray normal) with its top at -0.61 m,
    # ~5 mm below M4T's collision hull bottom (~-0.615 m at MOUNT_OFFSET = 0.60) so the unlatched
    # craft settles onto the friction pad immediately on release without a 15 cm drop.
    SADDLE_OFFSET = .335
    SADDLE_HEIGHT = .55
    # A hand-held launcher's sway rises from nothing over this many seconds of aiming.
    SWAY_FADE_IN_S = 2.5

    def __init__(self, client, host, port, reference_camera="CineCameraActor_0", forward=8.0,
                 aim_pitch_deg=10.0, handheld=None):
        self.client = client
        self.host, self.port = host, port
        self.reference_camera = reference_camera
        self.aim_pitch_deg = aim_pitch_deg
        self.handheld = handheld
        # A swaying hand has to be followed faster than its 0.15-5 Hz for the simulator to see it.
        self.period = .025 if handheld is not None and handheld.tremor_dps > 0 else .05
        self.rate_window = collections.deque(maxlen=max(2, round(5.0 / self.period)))
        self.sway_window = collections.deque(maxlen=max(2, round(5.0 / self.period)))
        self.anchor = client.simGetObjectPose(reference_camera)
        p, q = self.anchor.position, self.anchor.orientation
        if not all(math.isfinite(v) for v in
                   (p.x_val, p.y_val, p.z_val, q.x_val, q.y_val, q.z_val, q.w_val)):
            raise RuntimeError(f"reference camera {reference_camera!r} is unavailable")
        self.heading = math.atan2(2 * (q.w_val*q.z_val + q.x_val*q.y_val),
                                  1 - 2 * (q.y_val*q.y_val + q.z_val*q.z_val))
        self.ground_xy = (p.x_val + forward * math.cos(self.heading),
                          p.y_val + forward * math.sin(self.heading))
        self.refresh_spawn_offset()
        for name in ("BFLauncher_Base", "BFLauncher_Pedestal", "BFLauncher_Turntable",
                     "BFLauncher_Tray", "BFLauncher_Saddle"):
            if name in client.simListSceneObjects("^" + name + "$") and not client.simDestroyObject(name):
                raise RuntimeError(f"cannot remove previous launcher object {name}")
        self.pivot = None
        self.position = None
        self.yaw = self.heading
        self.pitch = 0.0
        self.roll = 0.0
        self.commanded = (0.0, 0.0, self.heading)     # (roll, pitch, yaw) last given to the simulator
        self.sway_clock = None
        self.previous_sway = None
        self.thread = None
        self.stop_event = threading.Event()
        self.error = None
        self.released = False
        self.stowed = False
        self.last_aim_time = None
        self.pinned = False
        assets = set(client.simListAssets())
        if "Cube" in assets:
            self.mesh_asset, self.mesh_edge_m = "Cube", 1.0
        elif "EditorCube" in assets:
            self.mesh_asset, self.mesh_edge_m = "EditorCube", 2.56
        else:
            raise RuntimeError("no supported UE cube mesh for the virtual launcher")

    def refresh_spawn_offset(self):
        local = self.client.simGetVehiclePose(vehicle_name=self.VEHICLE).position
        world = self.client.simGetObjectPose(self.VEHICLE).position
        offset = (world.x_val-local.x_val, world.y_val-local.y_val, world.z_val-local.z_val)
        if not all(math.isfinite(value) for value in offset):
            raise RuntimeError("invalid launcher vehicle spawn frame")
        self.spawn_offset = offset

    def set_vehicle_pose(self, world_position, orientation):
        local = tuple(v-o for v, o in zip(world_position, self.spawn_offset))
        state = airsim.KinematicsState()
        state.position = airsim.Vector3r(*local)
        state.orientation = orientation
        state.linear_velocity = airsim.Vector3r()
        state.angular_velocity = airsim.Vector3r()
        state.linear_acceleration = airsim.Vector3r()
        state.angular_acceleration = airsim.Vector3r()
        self.client.simSetKinematics(state, True, vehicle_name=self.VEHICLE)

    def _object(self, name, position, scale, orientation=None):
        scale = tuple(v/self.mesh_edge_m for v in scale)
        pose = airsim.Pose(airsim.Vector3r(*position), orientation or airsim.Quaternionr(0, 0, 0, 1))
        if name in self.client.simListSceneObjects("^" + name + "$"):
            move_actor(self.client, name, pose)
            if not self.client.simSetObjectScale(name, airsim.Vector3r(*scale)):
                raise RuntimeError(f"cannot scale launcher object {name}")
        else:
            result = self.client.simSpawnObject(name, self.mesh_asset, pose, airsim.Vector3r(*scale), False, False)
            if result != name:
                raise RuntimeError(f"launcher object name mismatch: {result!r}, wanted {name!r}")

    def build(self, ground_z):
        x, y = self.ground_xy
        self._object("BFLauncher_Base", (x, y, ground_z - .09), (2.2, 2.2, .18))
        self._object("BFLauncher_Pedestal", (x, y, ground_z - .85), (.45, .45, 1.35))
        self._object("BFLauncher_Turntable", (x, y, ground_z - 1.55), (.85, .85, .15))
        self.pivot = (x, y, ground_z - 1.75)
        self._object("BFLauncher_Tray", self.pivot, (1.2, 1.4, .12))
        self._object("BFLauncher_Saddle", (x, y, self.pivot[2]-self.SADDLE_OFFSET), (.5, .6, self.SADDLE_HEIGHT))
        self.position = (x, y, self.pivot[2] - self.MOUNT_OFFSET)
        if not self.client.simRunConsoleCommand("airsim.LauncherLock." + self.VEHICLE + " 1"):
            raise RuntimeError("AirSim plugin has no virtual launcher constraint; rebuild it first")
        self.pinned = True
        self.set_vehicle_pose(self.position, quaternion_rpy(0, 0, self.heading))

    def aim_at(self, target, client=None):
        if self.released:
            raise RuntimeError("cannot aim the launcher after release")
        client = client or self.client
        now = time.monotonic()
        dt = .05 if self.last_aim_time is None else max(.001, min(.1, now-self.last_aim_time))
        self.last_aim_time = now
        if self.sway_clock is None:
            self.sway_clock = now
        if self.handheld is None:
            sway = (0, 0, 0)
        else:
            # The hand's sway about where it holds the launcher, from a standstill: it fades in
            # over SWAY_FADE_IN_S, so the first command is neither a step nor a jump in rate. It
            # is the sway itself, centred on where the hand holds - not its displacement from
            # wherever the slow band happened to be at the first command, which sat as a random
            # offset of up to its amplitude (2.2 deg at 2 deg/s) under the whole hold.
            elapsed = now - self.sway_clock
            fade = min(1.0, elapsed / self.SWAY_FADE_IN_S)
            sway = tuple(fade * s for s in self.handheld.sway(elapsed))
        desired_roll = 0.0
        if self.handheld is None:
            desired_yaw, desired_pitch, _ = launcher_angles(self.position, target, self.aim_pitch_deg)
        else:
            desired_yaw, desired_pitch, desired_roll = held_angles(
                self.position, target, self.aim_pitch_deg, self.handheld)
        limit = math.radians(20) * dt
        yaw_error = math.atan2(math.sin(desired_yaw-self.yaw), math.cos(desired_yaw-self.yaw))
        self.yaw += max(-limit, min(limit, yaw_error))
        self.pitch += max(-limit, min(limit, math.remainder(desired_pitch-self.pitch, 2 * math.pi)))
        self.roll += max(-limit, min(limit, math.remainder(desired_roll-self.roll, 2 * math.pi)))
        # The sway is the hand's, on top of where the hand holds the launcher; the tray and the
        # saddle, and so the craft, swing with it about the pivot. The launcher's own tilt limit
        # holds for the swayed attitude too: the craft could not be armed past it.
        shown = self._within_tilt((self.roll+sway[0], self.pitch+sway[1], self.yaw+sway[2]))
        q = quaternion_rpy(*shown)
        offset = rotate(q, (0, 0, -self.MOUNT_OFFSET))
        old_position = self.position
        self.position = tuple(p+d for p, d in zip(self.pivot, offset))
        move_actor(client, "BFLauncher_Turntable", airsim.Pose(
            airsim.Vector3r(self.pivot[0], self.pivot[1], self.pivot[2]+.2),
            quaternion_rpy(0, 0, self.yaw)))
        move_actor(client, "BFLauncher_Tray", airsim.Pose(airsim.Vector3r(*self.pivot), q))
        saddle = tuple(p+d for p, d in zip(self.pivot, rotate(q, (0, 0, -self.SADDLE_OFFSET))))
        move_actor(client, "BFLauncher_Saddle", airsim.Pose(airsim.Vector3r(*saddle), q))
        local = tuple(v-o for v, o in zip(self.position, self.spawn_offset))
        state = airsim.KinematicsState()
        state.position = airsim.Vector3r(*local)
        state.orientation = q
        state.linear_velocity = airsim.Vector3r(*( (p-o)/dt for p, o in zip(self.position, old_position)))
        roll_rate, pitch_rate, yaw_rate = ((s-o)/dt for s, o in zip(shown, self.commanded))
        self.commanded = shown
        # ZYX Euler rates to body rates; with no roll it is the yaw/pitch platform's own.
        roll, pitch = shown[:2]
        state.angular_velocity = airsim.Vector3r(
            roll_rate - yaw_rate * math.sin(pitch),
            pitch_rate * math.cos(roll) + yaw_rate * math.sin(roll) * math.cos(pitch),
            -pitch_rate * math.sin(roll) + yaw_rate * math.cos(roll) * math.cos(pitch))
        state.linear_acceleration = airsim.Vector3r()
        state.angular_acceleration = airsim.Vector3r()
        client.simSetKinematics(state, True, vehicle_name=self.VEHICLE)
        self.rate_window.append((state.angular_velocity.x_val, state.angular_velocity.y_val,
                                 state.angular_velocity.z_val))
        # The hand's own share of that rate (without the platform following the balloon), for
        # checking that the hand actually swayed.
        previous, self.previous_sway = self.previous_sway, sway
        if previous is not None:
            euler = tuple((s - p) / dt for s, p in zip(sway, previous))
            roll, pitch = shown[:2]
            self.sway_window.append((euler[0] - euler[2] * math.sin(pitch),
                                     euler[1] * math.cos(roll) + euler[2] * math.sin(roll) * math.cos(pitch),
                                     -euler[1] * math.sin(roll) + euler[2] * math.cos(roll) * math.cos(pitch)))

    def _within_tilt(self, shown):
        """`shown` (roll, pitch, yaw) with the hand's sway clipped where it would take the
        launcher past its tilt limit: the craft's arming check (small_angle) sees the swayed
        attitude, and a single instant past the limit can refuse the arming. Inside the limit
        the sway is the hand's, untouched."""
        limit = math.radians(65)

        def tilt(angles):
            return math.acos(max(-1.0, min(1.0, math.cos(angles[1]) * math.cos(angles[0]))))

        if tilt(shown) <= limit:
            return shown
        base = (self.roll, self.pitch, self.yaw)
        delta = tuple(s - b for s, b in zip(shown, base))
        low, high = 0.0, 1.0
        for _ in range(24):
            k = (low + high) / 2
            if tilt(tuple(b + k * d for b, d in zip(base, delta))) <= limit:
                low = k
            else:
                high = k
        return tuple(b + low * d for b, d in zip(base, delta))

    def target_offset_deg(self):
        """Angle between the camera axis and the balloon while mounted (0: the auto-aim's)."""
        return self.handheld.target_offset_deg() if self.handheld is not None else 0.0

    def attitude_deg(self):
        """(roll, pitch, yaw) last given to the craft, deg: the hand's sway included, which is
        what the craft itself then has (self.pitch and self.yaw are where the launcher is held)."""
        return tuple(math.degrees(v) for v in self.commanded)

    def held_rate_rms_dps(self):
        """rms body angular velocity per axis (deg/s) over the last five seconds of aiming: the
        sway of a hand-held launcher, or the auto-aim following its balloon. None before it moved."""
        return self._rms_dps(self.rate_window)

    def sway_rate_rms_dps(self):
        """The hand's own rms body rate per axis (deg/s) over the last five seconds, without the
        platform following the balloon: what --handheld-tremor asks for. None when held still."""
        return self._rms_dps(self.sway_window)

    @staticmethod
    def _rms_dps(window):
        # A copy: the aiming thread appends to the deque while the launcher's caller reads it.
        samples = tuple(window)
        if len(samples) < 2:
            return None
        return tuple(math.degrees(math.sqrt(sum(r[i]*r[i] for r in samples) / len(samples)))
                     for i in range(3))

    def start_aiming(self):
        def hold():
            client = airsim.MultirotorClient(ip=self.host, port=self.port, timeout_value=3)
            try:
                while not self.stop_event.is_set():
                    p = client.simGetObjectPose(self.TARGET).position
                    self.aim_at((p.x_val, p.y_val, p.z_val), client)
                    self.stop_event.wait(self.period)
            except Exception as exc:
                self.error = exc
            finally:
                client.client.close()
        self.thread = threading.Thread(target=hold, name="launcher-aim", daemon=True)
        self.thread.start()

    def release(self):
        self.stop_event.set()
        if self.thread is not None:
            self.thread.join(timeout=5)
            if self.thread.is_alive():
                raise RuntimeError("launcher actuator did not release")
        if self.pinned:
            if not self.client.simRunConsoleCommand("airsim.LauncherLock." + self.VEHICLE + " 0"):
                raise RuntimeError("AirSim launcher constraint failed to release")
            self.pinned = False
        self.released = True
        if self.error is not None:
            raise RuntimeError(f"launcher actuator failed: {self.error}")

    def stow(self):
        move_actor(self.client, "BFLauncher_Tray", airsim.Pose(
            airsim.Vector3r(*self.pivot), quaternion_rpy(0, 0, self.heading)))
        move_actor(self.client, "BFLauncher_Saddle", airsim.Pose(
            airsim.Vector3r(self.position[0], self.position[1], self.pivot[2]-self.SADDLE_OFFSET),
            quaternion_rpy(0, 0, self.heading)))
        self.stowed = True

    def description(self):
        p = self.anchor.position
        return {"reference_actor": self.reference_camera,
                "reference_world_ned_m": (p.x_val, p.y_val, p.z_val),
                "pivot_world_ned_m": self.pivot, "mounted_world_ned_m": self.position,
                "vehicle_spawn_offset_ned_m": self.spawn_offset,
                "yaw_deg": math.degrees(self.yaw), "pitch_deg": math.degrees(self.pitch),
                "roll_deg": math.degrees(self.roll), "pitch_aim_deg": self.aim_pitch_deg,
                "handheld": self.handheld.description() if self.handheld is not None else None}
