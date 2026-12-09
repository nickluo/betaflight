#!/usr/bin/env python3
"""AirSim interception target: flies the TargetDrone balloon to a standoff point.

Deploys through a checked climb/transit corridor, verifies settled arrival,
and cancels native flight tasks on every exit. The motion envelope holds only
until the interceptor strikes the balloon; after that the balloon keeps flying
its reference instead of the script exiting (in the simulator's Burst contact
mode it is parked where it burst, and the script only stays alive). Ground truth controls only this
simulation target, never the interceptor's visual guidance.

Run alongside the interception mission (airsim_intercept_mission.py); the two
scripts use independent AirSim RPC clients.
"""

import argparse
import itertools
import json
import math
import signal
import sys
import threading
import time

import cosysairsim as airsim

INTERCEPTOR_NAME = "Copter"
TARGET_NAME = "TargetDrone"
# Inverse horizontal acceleration gain of the default SimpleFlight velocity P loop.
ORBIT_VELOCITY_LEAD_S = .9
# Vertical tracking integral: SimpleFlight's velocity loop holds the commanded climb
# accurately only near level attitude; the centripetal bank of a fast orbit
# (atan(w^2*r/g) ~ 16 deg at 4.5 m/s on r = 7 m) bleeds vertical thrust faster than the
# pure-P outer loop can cancel, leaving ~1 m of steady droop — exactly the 1 m readiness
# threshold ("orbit motion did not become ready", 2026-11-09). Integrate the altitude
# error into the climb command until the droop cancels (m/s per m*s, and the clamp in m*s).
ORBIT_ALTITUDE_INTEGRAL_KI = .15
ORBIT_ALTITUDE_INTEGRAL_MAX = 8.0
# Until the interceptor has struck it, the balloon must stay within this distance of its
# motion reference and touch nothing.
MOTION_ENVELOPE_M = 2.0
# Struck: the interceptor's hit is on either vehicle's collision record, or the interceptor came
# this close to the balloon's origin. The hit is the event under test: it knocks the balloon off
# its reference, which then flies back on (or, in the simulator's Burst contact mode, bursts it). So
# from the strike on, the envelope and the collision
# check no longer apply (2026-12-04: hits that pushed the balloon 2.3 m off its orbit raised
# "balloon left motion envelope", the script exited and the mission could not fly its return).
STRIKE_RADIUS_M = 3.0
# How the simulator's engine answers the strike: FastPhysicsEngine.SoftTarget.ContactMode in its
# settings. "Burst": the envelope bursts at the first contact and the engine parks the balloon (twist
# zero, kinematics locked), the plugin hides it and publishes the burst as the balloon's own collision
# with the interceptor. This script then only keeps the process alive until the mission stops it; the
# next flight's reset brings the balloon back. "Impulse" and "Push": the balloon survives, is thrown
# or shoved, and flies back onto its reference as before.
# A strike is counted from proximity (STRIKE_RADIUS_M) or from a collision record, a moment before
# the contact: in Burst mode the balloon keeps flying its reference until the engine's record confirms
# the burst, for at most this long after the strike was counted.
BURST_RECORD_WAIT_S = 1.0


def burst_mode_from_settings(settings):
    """Whether the simulator's engine answers the strike by bursting the envelope (contact mode
    "Burst", see above). Read from the settings the simulator reports, so it is the mode in force."""
    try:
        contact_mode = settings.get("FastPhysicsEngine", {}).get("SoftTarget", {}).get("ContactMode", "Impulse")
    except AttributeError:        # not the structure the simulator documents: no mode to rely on
        return False
    # The engine skips blanks around the name - these four and no others (not Python's strip(), which
    # also takes non-breaking and other Unicode spaces): the two must read the same mode.
    return str(contact_mode).strip(" \t\r\n").lower() == "burst"


def validate_motion(motion, radius, speed):
    if motion not in ("hover", "orbit"):
        raise ValueError("balloon motion must be hover or orbit")
    if not all(math.isfinite(v) and v > 0 for v in (radius, speed)):
        raise ValueError("orbit radius and speed must be finite and positive")
    if radius > 100 or speed > 50:
        raise ValueError("orbit radius must be <= 100 m and speed <= 50 m/s")


def orbit_reference(center, radius, speed, elapsed):
    validate_motion("orbit", radius, speed)
    if not math.isfinite(elapsed) or elapsed < 0:
        raise ValueError("orbit elapsed time must be finite and nonnegative")
    angle = speed * elapsed / radius
    position = (center[0] + radius * math.cos(angle),
                center[1] + radius * math.sin(angle), center[2])
    velocity = (-speed * math.sin(angle), speed * math.cos(angle), 0.0)
    return position, velocity


def orbit_start_reference(center, radius, speed, elapsed):
    """Ramp tangential speed from rest and integrate it into the orbit phase."""
    validate_motion("orbit", radius, speed)
    if not math.isfinite(elapsed) or elapsed < 0:
        raise ValueError("orbit elapsed time must be finite and nonnegative")
    ramp_time = max(2.0, speed)  # At most 1 m/s^2 tangential acceleration.
    ramp_elapsed = min(elapsed, ramp_time)
    distance = speed * (elapsed - ramp_elapsed + .5 * ramp_elapsed ** 2 / ramp_time)
    position, tangent = orbit_reference(center, radius, speed, distance / speed)
    return position, tuple(v * ramp_elapsed / ramp_time for v in tangent)


def orbit_start_acceleration(radius, speed, elapsed):
    """Tangential startup and centripetal acceleration of the same reference."""
    offset, velocity = orbit_start_reference((0.0, 0.0, 0.0), radius, speed, elapsed)
    ramp_time = max(2.0, speed)
    tangential = speed / ramp_time if elapsed < ramp_time else 0.0
    omega_squared = sum(v * v for v in velocity) / (radius * radius)
    return (-omega_squared * offset[0] - tangential * offset[1] / radius,
            -omega_squared * offset[1] + tangential * offset[0] / radius, 0.0)


def world_to_geopoint(position, origin):
    """Invert the WGS84 local tangent frame used by AirSim's visibility API."""
    lat, lon = math.radians(origin.latitude), math.radians(origin.longitude)
    a, e2 = 6378137.0, 6.69437999014e-3
    slat, clat, slon, clon = math.sin(lat), math.cos(lat), math.sin(lon), math.cos(lon)
    n = a / math.sqrt(1 - e2 * slat * slat)
    north, east, down = position
    x = (n + origin.altitude) * clat * clon - slat * clon * north - slon * east - clat * clon * down
    y = (n + origin.altitude) * clat * slon - slat * slon * north + clon * east - clat * slon * down
    z = (n * (1 - e2) + origin.altitude) * slat + clat * north - slat * down
    horizontal = math.hypot(x, y)
    latitude = math.atan2(z, horizontal * (1 - e2))
    for _ in range(8):
        n = a / math.sqrt(1 - e2 * math.sin(latitude) ** 2)
        latitude = math.atan2(z + e2 * n * math.sin(latitude), horizontal)
    altitude = horizontal / math.cos(latitude) - n
    point = airsim.GeoPoint()
    point.latitude, point.longitude, point.altitude = (
        math.degrees(latitude), math.degrees(math.atan2(y, x)), altitude)
    return point


def park_target(client):
    """Cancel UE-side tasks and freeze a disarmed target without a return flight."""
    client.cancelLastTask(vehicle_name=TARGET_NAME)
    if not client.simRunConsoleCommand(f"airsim.LauncherLock.{TARGET_NAME} 1"):
        raise RuntimeError("AirSim target parking constraint unavailable; rebuild the launcher plugin")
    state = client.simGetGroundTruthKinematics(vehicle_name=TARGET_NAME)
    state.linear_velocity = airsim.Vector3r()
    state.angular_velocity = airsim.Vector3r()
    state.linear_acceleration = airsim.Vector3r()
    state.angular_acceleration = airsim.Vector3r()
    client.simSetKinematics(state, True, vehicle_name=TARGET_NAME)
    client.enableApiControl(True, vehicle_name=TARGET_NAME)
    if not client.isApiControlEnabled(vehicle_name=TARGET_NAME):
        raise RuntimeError("balloon API control required for disarming was refused")
    # SimpleFlight returns False for an already inactive/disarmed vehicle.
    if not client.armDisarm(False, vehicle_name=TARGET_NAME):
        print("[balloon] target was already inactive/disarmed", flush=True)
    client.enableApiControl(False, vehicle_name=TARGET_NAME)
    if client.isApiControlEnabled(vehicle_name=TARGET_NAME):
        raise RuntimeError("balloon API control was not released")
    print("[balloon] native task cancelled; target parked and API released", flush=True)


class BalloonTarget:
    def __init__(self, args):
        self.args = args
        self.stop = threading.Event()
        self.client = airsim.MultirotorClient(ip=args.host, port=args.rpc_port, timeout_value=5)
        self.client.confirmConnection()
        park_target(self.client)
        self._parked = True
        time.sleep(.1)
        self.standoff = (args.x, args.y, args.z)
        local = self.client.simGetVehiclePose(vehicle_name=TARGET_NAME).position
        world = self.client.simGetObjectPose(TARGET_NAME).position
        self.spawn_offset = (world.x_val - local.x_val, world.y_val - local.y_val,
                             world.z_val - local.z_val)
        self.local_standoff = tuple(p - o for p, o in zip(self.standoff, self.spawn_offset))
        try:
            settings = json.loads(self.client.getSettingsString())
            if not isinstance(settings, dict):
                raise ValueError(f"expected a JSON object, got {type(settings).__name__}")
        except Exception:  # noqa: BLE001 - the settings only say how the strike is answered
            print(f"[balloon] could not read the simulator's settings ({sys.exc_info()[1]}); assuming the "
                  f"balloon survives the strike", flush=True)
            settings = {}
        self.burst_mode = burst_mode_from_settings(settings)
        origin = settings.get("OriginGeopoint", {})
        self.geo_origin = airsim.GeoPoint()
        self.geo_origin.latitude = origin.get("Latitude", 47.641468)
        self.geo_origin.longitude = origin.get("Longitude", -122.140165)
        self.geo_origin.altitude = origin.get("Altitude", 122.0)
        self.route = []
        self.flight_timestamp = None

    def vehicle_position(self, name):
        p = self.client.simGetObjectPose(name).position
        return (p.x_val, p.y_val, p.z_val)

    def reset_to_spawn(self):
        """Place a stationary target at a checked staging point before arming."""
        if not getattr(self, "_parked", False):
            park_target(self.client)
            self._parked = True
        if not self.client.simSetObjectScale(
                TARGET_NAME, airsim.Vector3r(*(self.args.scale,) * 3)):
            raise RuntimeError("balloon scale was not applied")
        spawn_x = getattr(self.args, "spawn_x", None)
        if spawn_x is not None:
            world = (spawn_x, self.args.spawn_y, self.args.spawn_z)
            self.route = self.plan_route(world)
        else:
            # Stage directly at the target hover/orbit-entry point aloft instead of climbing
            # from ground level; LauncherLock holds kinematics until fly_to_standoff() arms.
            deploy_point = (orbit_reference(self.standoff, self.args.orbit_radius,
                                            self.args.orbit_speed, 0)[0]
                            if self.args.motion == "orbit" else self.standoff)
            if self.corridor_clear([deploy_point]):
                self.route = [deploy_point]
            else:
                raise RuntimeError("no obstacle-clear balloon staging/climb/transit corridor; target not armed")
        self.check_motion_clearance()
        state = airsim.KinematicsState()
        state.position = airsim.Vector3r(*(p-o for p, o in zip(self.route[0], self.spawn_offset)))
        state.orientation = airsim.Quaternionr(0, 0, 0, 1)
        self.client.simSetKinematics(state, True, vehicle_name=TARGET_NAME)
        time.sleep(.1)
        if math.dist(self.vehicle_position(TARGET_NAME), self.route[0]) > .1:
            raise RuntimeError("balloon staging pose was not applied")
        print(f"[balloon] checked staging/climb/transit route: {self.route}", flush=True)

    def corridor_clear(self, route):
        clearance = max(2.0, self.args.scale * 1.5)
        if len(route) == 1:
            p = route[0]
            for dx, dy, dz in (
                    (clearance, clearance, clearance),
                    (clearance, -clearance, clearance),
                    (-clearance, clearance, clearance),
                    (-clearance, -clearance, clearance),
                    (clearance, 0, 0),
                    (0, clearance, 0),
                    (0, 0, clearance)):
                start = world_to_geopoint((p[0] - dx, p[1] - dy, p[2] - dz), self.geo_origin)
                end = world_to_geopoint((p[0] + dx, p[1] + dy, p[2] + dz), self.geo_origin)
                if not self.client.simTestLineOfSightBetweenPoints(start, end):
                    return False
            return True
        offsets = ((0, 0, 0),
                   *itertools.product((-clearance, clearance), repeat=3),
                   (-clearance, 0, 0), (clearance, 0, 0),
                   (0, -clearance, 0), (0, clearance, 0),
                   (0, 0, -clearance), (0, 0, clearance))
        for offset in offsets:
            points = [world_to_geopoint(tuple(p+d for p, d in zip(point, offset)),
                                       self.geo_origin) for point in route]
            for start, end in zip(points, points[1:]):
                if not self.client.simTestLineOfSightBetweenPoints(start, end):
                    return False
        return True

    def plan_route(self, preferred):
        for lift in (0, 5, 10, 20):
            for dx, dy in ((0, 0), (0, -8), (0, 8), (8, 0), (-8, 0)):
                spawn = (preferred[0] + dx, preferred[1] + dy, preferred[2] - lift)
                climb = (spawn[0], spawn[1], min(spawn[2] - 3, self.standoff[2]))
                raw = [spawn, climb, (self.standoff[0], self.standoff[1], climb[2]), self.standoff]
                route = []
                for pt in raw:
                    if not route or pt != route[-1]:
                        route.append(pt)
                if self.corridor_clear(route):
                    return route
                print(f"[balloon] rejected obstructed staging route from {spawn}", flush=True)
        raise RuntimeError("no obstacle-clear balloon staging/climb/transit corridor; target not armed")

    def check_motion_clearance(self):
        if self.args.motion == "hover":
            return
        count = 32
        period = 2 * math.pi * self.args.orbit_radius / self.args.orbit_speed
        points = [self.standoff] + [
            orbit_reference(self.standoff, self.args.orbit_radius, self.args.orbit_speed,
                            period * i / count)[0] for i in range(count + 1)]
        if not self.corridor_clear(points):
            raise RuntimeError("balloon orbit corridor is obstructed; target not armed")
        print(f"[balloon] checked orbit: center={self.standoff}, "
              f"radius={self.args.orbit_radius:.2f} m, speed={self.args.orbit_speed:.2f} m/s", flush=True)

    def burst_confirmed(self, struck_at, elapsed=None):
        """The simulator's engine burst the balloon (its record names the interceptor): say so, and from
        here on only keep this process alive until the mission stops it (a balloon script that exits is
        the mission's error)."""
        p = self.vehicle_position(TARGET_NAME)
        print(f"[balloon] balloon burst: struck at t={struck_at:5.1f}s, the simulator parked it at {p}; "
              f"no return to the reference, the next flight's reset brings it back", flush=True)
        # --duration (a hand run's time limit) still applies against the full elapsed time of hold_orbit
        now_elapsed = struck_at if elapsed is None else elapsed
        end = time.monotonic() + max(self.args.duration - now_elapsed, 0.0) if self.args.duration > 0 else None
        while not self.stop.is_set() and (end is None or time.monotonic() < end): # stay alive for the mission
            time.sleep(.1)
        return True

    def command_velocity(self, velocity, duration=.2, required=True):
        """Fly the balloon at `velocity` for `duration` seconds (the call returns when the goal expires).
        `required` False is for the moment a burst may be arriving: the engine parks the balloon before
        the simulator publishes the record, and a goal refused by a parked balloon is that, not an error -
        the next pass of the loop reads the record."""
        if not self.client.moveByVelocityAsync(
                *velocity, duration=duration, vehicle_name=TARGET_NAME).get() and required:
            raise RuntimeError("balloon velocity command failed/cancelled")

    def fly_leg(self, goal):
        initial_distance = math.dist(self.vehicle_position(TARGET_NAME), goal)
        initial_velocity = self.client.simGetGroundTruthKinematics(vehicle_name=TARGET_NAME).linear_velocity
        error = initial_distance
        velocity = (initial_velocity.x_val, initial_velocity.y_val, initial_velocity.z_val)
        deadline = time.monotonic() + max(20, initial_distance / self.args.cruise * 3 + 10)
        progress_time, progress_distance = time.monotonic(), initial_distance
        since = None
        while time.monotonic() < deadline:
            if self.stop.is_set():
                raise InterruptedError("balloon deployment cancelled")
            position = self.vehicle_position(TARGET_NAME)
            k = self.client.simGetGroundTruthKinematics(vehicle_name=TARGET_NAME)
            velocity = (k.linear_velocity.x_val, k.linear_velocity.y_val, k.linear_velocity.z_val)
            error = math.dist(position, goal)
            collision = self.client.simGetCollisionInfo(vehicle_name=TARGET_NAME)
            if collision.has_collided and collision.time_stamp > self.flight_timestamp:
                raise RuntimeError(f"balloon collision with {collision.object_name} at {position}; "
                                   f"goal={goal}, error={error:.2f} m")
            if error < .75 and math.hypot(*velocity) < .25:
                since = since or time.monotonic()
                if time.monotonic() - since >= .4:
                    print(f"[balloon] leg settled at {position}, error {error:.2f} m", flush=True)
                    return error
            else:
                since = None
            if progress_distance - error > .25:
                progress_time, progress_distance = time.monotonic(), error
            elif error >= .75 and time.monotonic() - progress_time > 8:
                raise RuntimeError(f"balloon stalled en route: goal={goal}, position={position}, "
                                   f"error={error:.2f} m")
            if error <= 1e-6:
                command = (0.0, 0.0, 0.0)
            else:
                speed_cmd = min(self.args.cruise, 0.7 * error, math.sqrt(4.0 * error))
                command = tuple(speed_cmd * (g - p) / error for g, p in zip(goal, position))
            self.command_velocity(command)
        raise RuntimeError(f"balloon did not settle at waypoint {goal}: error={error:.2f} m, "
                           f"speed={math.hypot(*velocity):.2f} m/s")

    def fly_to_standoff(self):
        self.client.enableApiControl(True, TARGET_NAME)
        if not self.client.armDisarm(True, TARGET_NAME):
            raise RuntimeError("balloon arming was refused")
        self.flight_timestamp = self.client.getMultirotorState(vehicle_name=TARGET_NAME).timestamp
        self._parked = False
        if not self.client.simRunConsoleCommand(f"airsim.LauncherLock.{TARGET_NAME} 0"):
            raise RuntimeError("balloon staging constraint failed to release")
        error = 0.0
        for goal in self.route[1:]:
            error = self.fly_leg(goal)
        pos = self.vehicle_position(TARGET_NAME)
        print(f"[balloon] standoff reached: ({pos[0]:.1f}, {pos[1]:.1f}, {pos[2]:.1f}) "
              f"error {error:.2f} m", flush=True)
        return error

    def struck_by_interceptor(self, collision, pos):
        """The interceptor hit the balloon since it started flying, or it came within
        STRIKE_RADIUS_M of the balloon's origin.

        The hit is read from both vehicles: AirSim keeps only each vehicle's latest collision,
        so a balloon that is knocked into something else within one loop period still counts
        through the interceptor's own record (which lasts until the interceptor touches
        something else). In the simulator's Burst contact mode the balloon's record is the
        engine's own publication of the burst (struck_on_record())."""
        if self.struck_on_record(collision):
            return True
        own = self.client.simGetCollisionInfo(vehicle_name=INTERCEPTOR_NAME)
        if (own.has_collided and own.time_stamp > self.flight_timestamp
                and own.object_name == TARGET_NAME):
            return True
        return math.dist(pos, self.vehicle_position(INTERCEPTOR_NAME)) <= STRIKE_RADIUS_M

    def struck_on_record(self, collision):
        """The balloon's own collision record names the interceptor since this flight began. The
        simulator's engine publishes the burst of the Burst contact mode as exactly this record, so
        it is the proof of a burst; a record from before this flight is not a hit."""
        return bool(collision.has_collided and collision.time_stamp > self.flight_timestamp
                    and collision.object_name == INTERCEPTOR_NAME)

    def hold_orbit(self):
        """Track a stationary point or a time-based circular position/velocity reference.

        The motion envelope holds until the interceptor strikes the balloon (see
        STRIKE_RADIUS_M); afterwards the balloon keeps tracking the same reference - except in the
        simulator's Burst contact mode, where the burst parks it and the loop only waits for the mission."""
        if self.args.motion == "orbit":
            entry, _ = orbit_reference(self.standoff, self.args.orbit_radius,
                                        self.args.orbit_speed, 0)
            self.fly_leg(entry)
        start = self.client.getMultirotorState(vehicle_name=TARGET_NAME).timestamp * 1e-9
        wall_start = time.monotonic()
        previous_wall = wall_start
        altitude_integral = 0.0
        ready_since, ready = None, False
        struck, struck_at, struck_peak = False, None, 0.0
        burst_wait_until = None         # Burst mode: a strike was counted; its record may still come until then
        first_position = self.vehicle_position(TARGET_NAME)
        next_log = 0.0
        while not self.stop.is_set():
            state = self.client.getMultirotorState(vehicle_name=TARGET_NAME)
            elapsed = state.timestamp * 1e-9 - start
            if elapsed < 0:
                raise RuntimeError("AirSim clock reset during target motion")
            pos = self.vehicle_position(TARGET_NAME)
            v = state.kinematics_estimated.linear_velocity
            speed = math.hypot(v.x_val, v.y_val, v.z_val)
            if self.args.motion == "orbit":
                goal, feedforward = orbit_start_reference(
                    self.standoff, self.args.orbit_radius, self.args.orbit_speed, elapsed)
                stable = (elapsed >= max(2.0, self.args.orbit_speed)
                          and math.dist(pos, goal) < 1
                          and abs(speed - self.args.orbit_speed) < max(.3, .3 * self.args.orbit_speed)
                          and math.dist(pos, first_position) > .25)
            else:
                goal, feedforward = self.standoff, (0.0, 0.0, 0.0)
                stable = math.dist(pos, goal) < 1 and speed < .25
            collision = self.client.simGetCollisionInfo(vehicle_name=TARGET_NAME)
            offset = math.dist(pos, goal)
            # The balloon's own record naming the interceptor is the simulator's publication of a burst.
            # AirSim hands a record out only once, so the loop goes by this snapshot, not by a second read.
            on_record = self.struck_on_record(collision)
            if not struck and self.struck_by_interceptor(collision, pos):
                struck, struck_at, struck_peak = True, elapsed, offset
                print(f"[balloon] struck by the interceptor at t={elapsed:5.1f}s position={pos}; "
                      f"the {MOTION_ENVELOPE_M:.0f} m motion envelope no longer applies", flush=True)
                if self.burst_mode:
                    # The strike is usually counted from proximity a moment before the contact, and a
                    # balloon standing still proves nothing (a hovering balloon the interceptor merely
                    # passed is counted as struck too): the engine's record is the proof of the burst.
                    burst_wait_until = time.monotonic() + BURST_RECORD_WAIT_S
            if self.burst_mode and on_record:
                # The record: the strike itself, or one that came after a wait that ran out on an
                # earlier pass (struck_at can be None if the balloon returned within 1 s, so fall back to elapsed).
                self.burst_confirmed(struck_at if (burst_wait_until is not None and struck_at is not None) else elapsed,
                                     elapsed=elapsed)
                return
            if burst_wait_until is not None and time.monotonic() >= burst_wait_until:
                # The strike was counted from proximity and nothing burst the balloon (a pass within
                # STRIKE_RADIUS_M that touched nothing, or an engine without the contact modes): from
                # here on it is a strike as in the other modes. The balloon kept flying meanwhile.
                burst_wait_until = None
                print("[balloon] the settings say Burst but the simulator reported no burst; flying it as after any strike",
                      flush=True)
            if struck:
                struck_peak = max(struck_peak, offset)
                if struck_at is not None and struck_peak > MOTION_ENVELOPE_M and offset <= 1:
                    print(f"[balloon] back on the {self.args.motion} reference "
                          f"{elapsed - struck_at:.1f} s after the strike "
                          f"(largest offset {struck_peak:.1f} m)", flush=True)
                    struck_at = None
            elif offset > MOTION_ENVELOPE_M:
                raise RuntimeError(f"balloon left motion envelope: position={pos}, reference={goal}")
            elif collision.has_collided and collision.time_stamp > self.flight_timestamp:
                raise RuntimeError(f"balloon motion collision with {collision.object_name} at {pos}")
            if not ready:
                ready_since = (ready_since if ready_since is not None else elapsed) if stable else None
                if ready_since is not None and elapsed - ready_since >= 1:
                    print(f"[balloon] target ready: motion={self.args.motion}, "
                          f"speed={speed:.2f} m/s, position={pos}", flush=True)
                    ready = True
                elif time.monotonic() - wall_start > max(20.0, 6.0 + 4.0 * max(2.0, self.args.orbit_speed)):
                    # 20 s covers hover and slow orbits; faster orbits spend most of it in
                    # the speed ramp alone (ramp_time = max(2, speed) s at <= 1 m/s^2), so
                    # scale the settle budget with the ramp.
                    raise RuntimeError(f"balloon {self.args.motion} motion did not become ready")
            acceleration = (orbit_start_acceleration(
                self.args.orbit_radius, self.args.orbit_speed, elapsed)
                if self.args.motion == "orbit" else (0.0, 0.0, 0.0))
            # SimpleFlight's horizontal velocity P loop needs an acceleration lead
            # to generate the centripetal lean before radial tracking error grows.
            command = tuple(ff + ORBIT_VELOCITY_LEAD_S * a + .8 * (g-p)
                            for g, p, ff, a in zip(goal, pos, feedforward, acceleration))
            # Vertical droop integral (see ORBIT_ALTITUDE_INTEGRAL_KI): trapezoid-free
            # rectangle update on the loop wall dt, clamped so a long chase or a lost
            # reference cannot wind up; the bank-induced deficit is < 1.5 m/s at the
            # validated envelope (radius <= 10 m, speed <= 5 m/s).
            wall_now = time.monotonic()
            loop_dt = min(max(wall_now - previous_wall, 0.0), .5)
            previous_wall = wall_now
            altitude_integral = min(max(
                altitude_integral + (goal[2] - pos[2]) * loop_dt,
                -ORBIT_ALTITUDE_INTEGRAL_MAX), ORBIT_ALTITUDE_INTEGRAL_MAX)
            command = (command[0], command[1],
                       command[2] + ORBIT_ALTITUDE_INTEGRAL_KI * altitude_integral)
            limit = max(self.args.cruise, self.args.orbit_speed * 1.5)
            magnitude = math.hypot(*command)
            if magnitude > limit:
                command = tuple(v * limit / magnitude for v in command)
            self.command_velocity(command, duration=.1, required=burst_wait_until is None)
            if elapsed >= next_log:
                drone = self.vehicle_position(INTERCEPTOR_NAME)
                rel = (pos[0] - drone[0], pos[1] - drone[1], pos[2] - drone[2])
                horiz = math.hypot(rel[0], rel[1])
                print(f"[balloon] t={elapsed:5.1f}s pos=({pos[0]:6.1f},{pos[1]:6.1f},{pos[2]:6.1f}) "
                      f"speed {speed:.2f} m/s, rel horiz {horiz:5.1f} m alt {-rel[2]:5.1f} m", flush=True)
                next_log = elapsed + 5
            if self.args.duration > 0 and elapsed >= self.args.duration:
                break

    def run(self):
        try:
            if self.args.reset:
                self.reset_to_spawn()
            else:
                position = self.vehicle_position(TARGET_NAME)
                self.route = self.plan_route(position)
                if self.route[0] != position:
                    raise RuntimeError("current balloon position has no clear route; use --reset for staging")
                self.check_motion_clearance()
            self.fly_to_standoff()
            self.hold_orbit()
        finally:
            try:
                park_target(self.client)
            finally:
                self.client.client.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--rpc-port", type=int, default=41451)
    parser.add_argument("--x", type=float, default=60.0, help="standoff X (NED, m)")
    parser.add_argument("--y", type=float, default=36.0, help="standoff Y (NED, m)")
    parser.add_argument("--z", type=float, default=-45.0, help="standoff Z (NED, m; negative = aloft)")
    parser.add_argument("--motion", choices=("hover", "orbit"), default="hover")
    parser.add_argument("--orbit-radius", type=float, default=5.0)
    parser.add_argument("--orbit-speed", type=float, default=1.5)
    parser.add_argument("--cruise", type=float, default=15.0, help="transit speed (m/s)")
    parser.add_argument("--scale", type=float, default=1.5, help="visual scale factor")
    parser.add_argument("--duration", type=float, default=0.0, help="0 = until stopped")
    parser.add_argument("--reset", action=argparse.BooleanOptionalAction, default=True,
                        help="reset to a checked staging point before arming (default enabled)")
    parser.add_argument("--spawn-x", type=float, default=None, help="optional spawn X in common-world NED")
    parser.add_argument("--spawn-y", type=float, default=None, help="optional spawn Y in common-world NED")
    parser.add_argument("--spawn-z", type=float, default=None, help="optional spawn Z in common-world NED")
    parser.add_argument("--no-land", dest="land", action="store_false",
                        help="compatibility flag: cleanup now always cancels, parks and releases the target")
    args = parser.parse_args()
    try:
        validate_motion(args.motion, args.orbit_radius, args.orbit_speed)
    except ValueError as exc:
        parser.error(str(exc))
    if not math.isfinite(args.duration) or args.duration < 0:
        parser.error("--duration must be finite and nonnegative")
    if any(v is not None for v in (args.spawn_x, args.spawn_y, args.spawn_z)) and \
            any(v is None for v in (args.spawn_x, args.spawn_y, args.spawn_z)):
        parser.error("--spawn-x, --spawn-y and --spawn-z must be provided together")
    if not all(math.isfinite(v) for v in (args.x, args.y, args.z, args.cruise, args.scale)) \
            or args.cruise <= 0 or args.scale <= 0:
        parser.error("target coordinates must be finite; cruise and scale must be positive")
    if args.spawn_x is not None and not all(math.isfinite(v) for v in
                                           (args.spawn_x, args.spawn_y, args.spawn_z)):
        parser.error("spawn coordinates must be finite")

    target = BalloonTarget(args)

    def request_stop(signum, frame):  # noqa: ARG001
        target.stop.set()

    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    target.run()
    return 0


if __name__ == "__main__":
    sys.exit(main())
