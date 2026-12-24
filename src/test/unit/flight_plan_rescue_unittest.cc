/*
 * This file is part of Betaflight.
 *
 * Betaflight is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * Betaflight is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with Betaflight. If not, see <http://www.gnu.org/licenses/>.
 */

// Flag-on companion to flight_plan_nav_unittest.cc: ENABLE_RESCUE_PLAN=1,
// exercising the failsafe rescue mission synthesised by
// flightPlanNavStageRescuePlan(false). flight_plan_nav_unittest.cc stays the
// flag-off regression guard and is not touched by this binary.

#include <stdint.h>
#include <stdbool.h>
#include <string.h>

extern "C" {
    #include "platform.h"
    #include "build/debug.h"

    #include "common/maths.h"
    #include "common/vector.h"

    #include "fc/core.h"
    #include "fc/runtime_config.h"

    #include "flight/flight_plan_nav.h"
    #include "flight/gps_rescue.h"
    #include "flight/imu.h"
    #include "flight/position_estimator.h"
    #include "flight/position_nav.h"

    #include "io/gps.h"

    #include "pg/autopilot.h"
    #include "pg/flight_plan.h"
    #include "pg/gps_rescue.h"
    #include "pg/pg.h"

    int16_t debug[DEBUG16_VALUE_COUNT];
    uint8_t debugMode;

    uint8_t stateFlags;
    uint16_t GPS_distanceToHome;
    gpsSolutionData_t gpsSol;
    gpsLocation_t GPS_home_llh;
    attitudeEulerAngles_t attitude;
}

#include "unittest_macros.h"
#include "gtest/gtest.h"

// --- Stubs and test hooks ---
// Scaffolding mirrors flight_plan_nav_unittest.cc; extended with the
// rescue-controller/IMU seams ENABLE_RESCUE_PLAN adds (the rescue
// CONTROLLER flight/gps_rescue_multirotor.c is not linked here, only its
// config pg/gps_rescue_multirotor.c, so gpsRescueGetMaxAltitudeCm() is
// stubbed rather than driven by real rescue state).

namespace {

struct CapturedTarget {
    vector3_t targetEfM;
    float cruiseSpeedMps;
    float acceptanceRadiusM;
    float completionSpeedMps;
    bool includeAltitude;
    positionNavReachedCallbackFn callback;
    void *userData;
    bool valid;
};

CapturedTarget g_lastTarget;
int g_setTargetCalls;
int g_clearTargetCalls;

gpsLocation_t g_stubGpsOrigin;
bool g_stubGpsOriginSet;

timeUs_t g_stubMicros;

positionEstimate3d_t g_stubEstimate;
bool g_stubValidXY;
bool g_stubBelowLandingAltitude;

int g_disarmCalls;
flightLogDisarmReason_e g_lastDisarmReason;

bool g_altitudeArrivalRequired;
float g_yawRateLimitDps;

float g_stubAltitudeCm;      // estimator altitude (cm, zero at arming)
float g_stubMaxAltitudeCm;
bool g_stubHeadingValid;
int g_pitchForwardCalls;
bool g_lastPitchForward;

} // namespace

extern "C" {

void positionNavSetTargetEf(
    const vector3_t *targetPosEfM,
    float cruiseSpeedMps,
    float acceptanceRadiusM,
    float completionSpeedMps,
    bool includeAltitude,
    positionNavReachedCallbackFn callback,
    void *userData)
{
    g_lastTarget.targetEfM = *targetPosEfM;
    g_lastTarget.cruiseSpeedMps = cruiseSpeedMps;
    g_lastTarget.acceptanceRadiusM = acceptanceRadiusM;
    g_lastTarget.completionSpeedMps = completionSpeedMps;
    g_lastTarget.includeAltitude = includeAltitude;
    g_lastTarget.callback = callback;
    g_lastTarget.userData = userData;
    g_lastTarget.valid = true;
    g_setTargetCalls++;
}

void positionNavMoveTargetEf(const vector3_t *targetPosEfM)
{
    if (!g_lastTarget.valid) {
        return;
    }
    g_lastTarget.targetEfM = *targetPosEfM;
}

void positionNavClearTarget(void)
{
    g_clearTargetCalls++;
    g_lastTarget.valid = false;
}

void positionNavSetAutoClearOnReach(bool autoClear)
{
    (void)autoClear;
}

void positionNavSetAccelLimits(float maxAccelMps2, float maxDecelMps2)
{
    (void)maxAccelMps2;
    (void)maxDecelMps2;
}

void positionNavSetAltitudeArrivalRequired(bool required)
{
    g_altitudeArrivalRequired = required;
}

void positionNavSetAltitudeVelocityOnly(bool enabled)
{
    (void)enabled;
}

bool positionEstimatorGetGpsOrigin(gpsLocation_t *out)
{
    if (!g_stubGpsOriginSet || out == NULL) {
        return false;
    }
    *out = g_stubGpsOrigin;
    return true;
}

float positionEstimatorGetAltitudeCm(void)
{
    return g_stubAltitudeCm;
}

const positionEstimate3d_t *positionEstimatorGetEstimate(void)
{
    return &g_stubEstimate;
}

bool positionEstimatorIsValidXY(void)
{
    return g_stubValidXY;
}

bool positionNavHasActiveTarget(void)
{
    return g_lastTarget.valid;
}

const positionNavCommand_t *positionNavGetActiveCommand(void)
{
    static positionNavCommand_t cmd;
    memset(&cmd, 0, sizeof(cmd));
    cmd.active = g_lastTarget.valid;
    cmd.targetPosEfM = g_lastTarget.targetEfM;
    cmd.includeAltitude = g_lastTarget.includeAltitude;
    cmd.cruiseSpeedMps = g_lastTarget.cruiseSpeedMps;
    return &cmd;
}

void disarm(flightLogDisarmReason_e reason)
{
    g_disarmCalls++;
    g_lastDisarmReason = reason;
}

bool isBelowLandingAltitude(void)
{
    return g_stubBelowLandingAltitude;
}

void autopilotSetYawRateLimit(float rateLimitDps)
{
    g_yawRateLimitDps = rateLimitDps;
}

void GPS_distance2d(const gpsLocation_t *from, const gpsLocation_t *to, vector2_t *distance)
{
    // Simplified flat-earth approximation sufficient for unit-test deltas.
    // Matches the axis convention of the real implementation:
    //   x = east (lon delta), y = north (lat delta), both in cm.
    // 1 deg ~= 111319.49 m at the equator; 1e7 lat units per degree.
    const float metresPerLatUnit = 111319.49f / 1.0e7f;
    distance->x = (to->lon - from->lon) * metresPerLatUnit * 100.0f;
    distance->y = (to->lat - from->lat) * metresPerLatUnit * 100.0f;
}

timeUs_t micros(void)
{
    return g_stubMicros;
}

uint32_t millis(void)
{
    return g_stubMicros / 1000;
}

// --- ENABLE_RESCUE_PLAN-specific seams ---
// The rescue controller (flight/gps_rescue_multirotor.c) is not linked; only
// its config (pg/gps_rescue_multirotor.c) is. gpsRescueGetMaxAltitudeCm()
// normally reads the controller's running max-altitude-since-arming state.
float gpsRescueGetMaxAltitudeCm(void)
{
    return g_stubMaxAltitudeCm;
}

bool imuIsHeadingValid(void)
{
    return g_stubHeadingValid;
}

void pitchForwardOverride(bool request)
{
    g_pitchForwardCalls++;
    g_lastPitchForward = request;
}

void autopilotForceLevelPark(bool) {}
void autopilotSetNavHeadingOverride(bool, float) {}

} // extern "C"

class FlightPlanRescueTest : public ::testing::Test {
protected:
    void SetUp() override {
        memset(&g_lastTarget, 0, sizeof(g_lastTarget));
        g_setTargetCalls = 0;
        g_clearTargetCalls = 0;
        g_stubMicros = 0;

        memset(&g_stubEstimate, 0, sizeof(g_stubEstimate));
        g_stubValidXY = true;
        g_stubBelowLandingAltitude = true;
        g_stubAltitudeCm = 0.0f;
        g_altitudeArrivalRequired = false;
        g_disarmCalls = 0;
        g_yawRateLimitDps = -1.0f;

        g_stubMaxAltitudeCm = 0.0f;
        g_stubHeadingValid = true; // heading trusted unless a test says otherwise
        g_pitchForwardCalls = 0;
        g_lastPitchForward = false;

        // Home and GPS origin at the equator/prime meridian, 100 m AMSL;
        // current position 30 m east of home so the rescue climb waypoint
        // (current position) and the return leg (home) are distinguishable.
        stateFlags = GPS_FIX_HOME | GPS_FIX;
        GPS_distanceToHome = 100; // clear of the close-range branch (minStartDistM = 15)

        g_stubGpsOrigin.lat = 0;
        g_stubGpsOrigin.lon = 0;
        g_stubGpsOrigin.altCm = 10000;
        g_stubGpsOriginSet = true;

        memset(&GPS_home_llh, 0, sizeof(GPS_home_llh));
        GPS_home_llh.altCm = 10000;

        memset(&gpsSol, 0, sizeof(gpsSol));
        gpsSol.llh.lon = metresToLonUnits(30.0f);
        gpsSol.llh.altCm = 10000;

        gpsRescueConfig_t *rescueCfg = gpsRescueConfigMutable();
        memset(rescueCfg, 0, sizeof(*rescueCfg));
        rescueCfg->returnAltitudeM = 30;
        rescueCfg->groundSpeedCmS = 750;
        rescueCfg->initialClimbM = 10;
        rescueCfg->minStartDistM = 15;
        rescueCfg->altitudeMode = GPS_RESCUE_ALT_MODE_MAX;
        rescueCfg->ascendRate = 200;
        rescueCfg->descendRate = 200;
        rescueCfg->landingRate = 50;

        flightPlanConfig_t *plan = flightPlanConfigMutable();
        memset(plan, 0, sizeof(*plan));

        autopilotConfig_t *cfg = autopilotConfigMutable();
        memset(cfg, 0, sizeof(*cfg));
        cfg->waypointArrivalRadius = 500;  // 5 m
        cfg->waypointHoldRadius = 200;     // 2 m
        cfg->maxVelocity = 1000;           // 10 m/s
        cfg->landingDescentRate = 50;      // 0.5 m/s
        cfg->landingDetectionTime = 10;    // 1 s
        cfg->landingVelocityThreshold = 50; // 0.5 m/s
        cfg->navCornerSpeed = 220;
        cfg->navCornerDeltaV = 440;
        cfg->navDecel = 250;
        cfg->navAccel = 250;
        cfg->navCarrotLeadTime = 12;
        cfg->navCarrotLeadMax = 2500;
        cfg->navPreturnDist = 1500;

        flightPlanNavInit();
    }

    void TearDown() override {
        flightPlanNavSetReachedListener(nullptr);
    }

    static int32_t metresToLonUnits(float metres)
    {
        return (int32_t)((metres / 111319.49f) * 1.0e7f);
    }

    static int32_t metresToLatUnits(float metres)
    {
        return (int32_t)((metres / 111319.49f) * 1.0e7f);
    }

    void addWaypoint(int32_t lat, int32_t lon, int32_t altCm,
                     uint8_t type, uint16_t speed = 0, uint16_t duration = 0)
    {
        flightPlanConfig_t *plan = flightPlanConfigMutable();
        waypoint_t *wp = &plan->waypoints[plan->waypointCount++];
        wp->latitude = lat;
        wp->longitude = lon;
        wp->altitude = altCm;
        wp->type = type;
        wp->speed = speed;
        wp->duration = duration;
        wp->pattern = WAYPOINT_PATTERN_NONE;
    }

    void triggerReached() {
        ASSERT_NE(g_lastTarget.callback, nullptr);
        g_lastTarget.callback(g_lastTarget.userData);
    }

    // Default-config expected rescue return altitude (MAX mode, 0 cm stubbed
    // max, 10 m climb, home == current == 100 m AMSL): home + 10 m climb.
    static constexpr float kDefaultReturnAltM = 10.0f;
};

// --- Staging and dispatch ---

TEST_F(FlightPlanRescueTest, StageThenEngageDispatchesRescuePlan)
{
    // A PG waypoint at a wildly different place/altitude: must never be flown.
    addWaypoint(500000, 500000, 99999, WAYPOINT_TYPE_FLYOVER);

    ASSERT_TRUE(flightPlanNavStageRescuePlan(false));
    flightPlanNavEngage();

    EXPECT_TRUE(flightPlanNavIsInjectedPlanActive());
    EXPECT_TRUE(flightPlanNavIsRescuePlanActive());
    EXPECT_EQ(flightPlanNavGetCurrentIndex(), 0);
    EXPECT_EQ(flightPlanNavGetState(), FP_NAV_TARGETING);

    ASSERT_TRUE(g_lastTarget.valid);
    // Rescue wp0: the climb-hold at the estimator's position (the GPS sample
    // sits 30 m east of it here; the hold does not follow one sample).
    EXPECT_NEAR(g_lastTarget.targetEfM.x, 0.0f, 0.1f);
    EXPECT_NEAR(g_lastTarget.targetEfM.y, 0.0f, 0.1f);
    EXPECT_NEAR(g_lastTarget.targetEfM.z, kDefaultReturnAltM, 0.1f);
}

TEST_F(FlightPlanRescueTest, StageFailsWithoutHomeFix)
{
    stateFlags &= ~GPS_FIX_HOME;
    EXPECT_FALSE(flightPlanNavStageRescuePlan(false));
}

TEST_F(FlightPlanRescueTest, StageFailsWithoutGpsFix)
{
    stateFlags &= ~GPS_FIX;
    EXPECT_FALSE(flightPlanNavStageRescuePlan(false));
}

// --- Return-altitude computation ---

TEST_F(FlightPlanRescueTest, ReturnAltPerMode)
{
    // FIXED: home (100 m) + returnAltitudeM (30 m) = 130 m.
    gpsRescueConfigMutable()->altitudeMode = GPS_RESCUE_ALT_MODE_FIXED;
    ASSERT_TRUE(flightPlanNavStageRescuePlan(false));
    flightPlanNavEngage();
    EXPECT_NEAR(g_lastTarget.targetEfM.z, 30.0f, 0.01f);
    flightPlanNavDisengage();

    // CURRENT: current + initialClimbM. In the estimator's frame the target
    // is 10 m above the current reading (0 here; what GPS says is beside the point).
    gpsRescueConfigMutable()->altitudeMode = GPS_RESCUE_ALT_MODE_CURRENT;
    gpsSol.llh.altCm = 11000;
    ASSERT_TRUE(flightPlanNavStageRescuePlan(false));
    flightPlanNavEngage();
    EXPECT_NEAR(g_lastTarget.targetEfM.z, 10.0f, 0.01f);
    flightPlanNavDisengage();

    // MAX: home (100 m) + stubbed max (45 m) + initialClimbM (10 m) = 155 m.
    gpsRescueConfigMutable()->altitudeMode = GPS_RESCUE_ALT_MODE_MAX;
    gpsSol.llh.altCm = 10000;
    g_stubMaxAltitudeCm = 4500;
    ASSERT_TRUE(flightPlanNavStageRescuePlan(false));
    flightPlanNavEngage();
    EXPECT_NEAR(g_lastTarget.targetEfM.z, 55.0f, 0.01f);
    flightPlanNavDisengage();

    // Floored at current altitude: FIXED computes 130 m but the aircraft is
    // at 140 m (the estimator's reading - the return altitude lives in that
    // frame), so the plan returns at the current altitude.
    gpsRescueConfigMutable()->altitudeMode = GPS_RESCUE_ALT_MODE_FIXED;
    gpsRescueConfigMutable()->returnAltitudeM = 130;
    g_stubAltitudeCm = 14000.0f;
    ASSERT_TRUE(flightPlanNavStageRescuePlan(false));
    flightPlanNavEngage();
    EXPECT_NEAR(g_lastTarget.targetEfM.z, 140.0f, 0.01f);
}

TEST_F(FlightPlanRescueTest, CloseRangeReturnAltitudeUsesModestHeadroom)
{
    // Close range (< minStartDistM): MAX(home + 7.5 m, current + climb).
    // A 2 m climb keeps home+750 (7.5 m) the larger term: 107.5 m -> +7.5 m.
    GPS_distanceToHome = 10;
    gpsRescueConfigMutable()->initialClimbM = 2;

    ASSERT_TRUE(flightPlanNavStageRescuePlan(false));
    flightPlanNavEngage();

    EXPECT_NEAR(g_lastTarget.targetEfM.z, 7.5f, 0.01f);
}

// --- Staging while active / already engaged ---

TEST_F(FlightPlanRescueTest, StageWhileActiveInjectsImmediately)
{
    addWaypoint(200000, 0, 15000, WAYPOINT_TYPE_FLYOVER); // ~2.2 km PG mission
    flightPlanNavEngage();
    ASSERT_EQ(flightPlanNavGetState(), FP_NAV_TARGETING);
    ASSERT_FALSE(flightPlanNavIsInjectedPlanActive());
    const int callsBefore = g_setTargetCalls;

    ASSERT_TRUE(flightPlanNavStageRescuePlan(false));

    EXPECT_TRUE(flightPlanNavIsInjectedPlanActive());
    EXPECT_TRUE(flightPlanNavIsRescuePlanActive());
    EXPECT_EQ(flightPlanNavGetCurrentIndex(), 0);
    EXPECT_EQ(flightPlanNavGetState(), FP_NAV_TARGETING);
    EXPECT_EQ(g_setTargetCalls, callsBefore + 1);
    ASSERT_TRUE(g_lastTarget.valid);
    EXPECT_NEAR(g_lastTarget.targetEfM.x, 0.0f, 0.1f); // rescue wp0 (estimator position), not the PG leg
}

// --- Climb-leg altitude gate ---

TEST_F(FlightPlanRescueTest, ClimbLegAltitudeGated)
{
    ASSERT_TRUE(flightPlanNavStageRescuePlan(false));
    flightPlanNavEngage();

    ASSERT_EQ(flightPlanNavGetState(), FP_NAV_TARGETING);
    EXPECT_TRUE(g_altitudeArrivalRequired);
    ASSERT_TRUE(g_lastTarget.valid);
    // The climb leg targets the current position, not home.
    EXPECT_NEAR(g_lastTarget.targetEfM.x, 0.0f, 0.1f);
    EXPECT_NEAR(g_lastTarget.targetEfM.y, 0.0f, 0.1f);
}

// --- Heading gate ---

TEST_F(FlightPlanRescueTest, HeadingGateHoldsAndRecovers)
{
    ASSERT_TRUE(flightPlanNavStageRescuePlan(false));
    flightPlanNavEngage();
    ASSERT_EQ(flightPlanNavGetCurrentIndex(), 0);
    const int callsAtWp0 = g_setTargetCalls;

    g_stubHeadingValid = false;
    triggerReached(); // wp0 (climb) reached with heading untrusted

    EXPECT_EQ(g_pitchForwardCalls, 1);
    EXPECT_TRUE(g_lastPitchForward);
    EXPECT_EQ(flightPlanNavGetCurrentIndex(), 0); // no advance
    EXPECT_EQ(g_setTargetCalls, callsAtWp0);      // target unchanged

    g_stubHeadingValid = true;
    flightPlanNavUpdate(g_stubMicros);

    EXPECT_EQ(g_lastPitchForward, false);
    EXPECT_EQ(flightPlanNavGetCurrentIndex(), 1);
    EXPECT_EQ(flightPlanNavGetState(), FP_NAV_TARGETING);
    ASSERT_TRUE(g_lastTarget.valid);
    // wp1: FLYOVER home.
    EXPECT_NEAR(g_lastTarget.targetEfM.x, 0.0f, 0.1f);
    EXPECT_NEAR(g_lastTarget.targetEfM.y, 0.0f, 0.1f);
}

TEST_F(FlightPlanRescueTest, HeadingGateTimesOutToAbort)
{
    g_stubMicros = 1'000'000;
    ASSERT_TRUE(flightPlanNavStageRescuePlan(false));
    flightPlanNavEngage();

    g_stubHeadingValid = false;
    triggerReached();
    ASSERT_EQ(flightPlanNavGetCurrentIndex(), 0);

    g_stubMicros += 15'000'000; // FP_RESCUE_HEADING_TIMEOUT_US
    flightPlanNavUpdate(g_stubMicros);

    EXPECT_EQ(g_lastPitchForward, false);
    EXPECT_EQ(flightPlanNavGetState(), FP_NAV_ABORTED);
    EXPECT_EQ(flightPlanNavGetAbortReason(), FP_ABORT_HEADING);
}

// --- One-key rescue hover gate: hover first, then return ---

TEST_F(FlightPlanRescueTest, HoverGateHoldsUntilBrakeSettles)
{
    ASSERT_TRUE(flightPlanNavStageRescuePlan(false));
    flightPlanNavEngage();
    ASSERT_EQ(flightPlanNavGetCurrentIndex(), 0);
    const int callsAtWp0 = g_setTargetCalls;

    // Climb-hold reached while still carrying engage-time speed (17 m/s):
    // no handover to the return leg - hold and let the brake settle.
    g_stubEstimate.velocity.x = 1700.0f; // cm/s
    triggerReached();

    EXPECT_EQ(flightPlanNavGetState(), FP_NAV_HOLDING);
    EXPECT_EQ(flightPlanNavGetCurrentIndex(), 0);
    EXPECT_EQ(g_setTargetCalls, callsAtWp0); // nav target unchanged

    // Still fast: the hold continues.
    g_stubMicros += 250'000;
    g_stubEstimate.velocity.x = 900.0f;
    flightPlanNavUpdate(g_stubMicros);
    EXPECT_EQ(flightPlanNavGetState(), FP_NAV_HOLDING);
    EXPECT_EQ(flightPlanNavGetCurrentIndex(), 0);

    // Settled below the gate: the return leg starts.
    g_stubMicros += 250'000;
    g_stubEstimate.velocity.x = 100.0f; // 1 m/s < 1.5 m/s gate
    flightPlanNavUpdate(g_stubMicros);

    EXPECT_EQ(flightPlanNavGetState(), FP_NAV_TARGETING);
    EXPECT_EQ(flightPlanNavGetCurrentIndex(), 1);
    ASSERT_TRUE(g_lastTarget.valid);
    EXPECT_NEAR(g_lastTarget.targetEfM.x, 0.0f, 0.1f); // wp1: FLYOVER home
    EXPECT_NEAR(g_lastTarget.targetEfM.y, 0.0f, 0.1f);
}

TEST_F(FlightPlanRescueTest, HoverGateTimesOutAndReturnsAnyway)
{
    g_stubMicros = 1'000'000;
    ASSERT_TRUE(flightPlanNavStageRescuePlan(false));
    flightPlanNavEngage();

    g_stubEstimate.velocity.x = 1700.0f;
    triggerReached();
    ASSERT_EQ(flightPlanNavGetState(), FP_NAV_HOLDING);

    // Wind holds ground speed above the gate: after the timeout the return
    // leg starts anyway rather than hovering forever.
    g_stubMicros += 15'000'000; // FP_RESCUE_HOVER_TIMEOUT_US
    flightPlanNavUpdate(g_stubMicros);

    EXPECT_EQ(flightPlanNavGetCurrentIndex(), 1);
    EXPECT_EQ(flightPlanNavGetState(), FP_NAV_TARGETING);
}

TEST_F(FlightPlanRescueTest, HoverGateSkippedWhenAlreadySettled)
{
    ASSERT_TRUE(flightPlanNavStageRescuePlan(false));
    flightPlanNavEngage();

    // Rescued from a hover (the common low-speed case): arrival advances
    // straight to the return leg, no artificial hold.
    g_stubEstimate.velocity.x = 50.0f; // 0.5 m/s
    triggerReached();

    EXPECT_EQ(flightPlanNavGetCurrentIndex(), 1);
    EXPECT_EQ(flightPlanNavGetState(), FP_NAV_TARGETING);
}

TEST_F(FlightPlanRescueTest, DisengageDuringHeadingHoldReleasesPitch)
{
    addWaypoint(200000, 0, 15000, WAYPOINT_TYPE_FLYOVER); // PG mission for the re-engage check

    ASSERT_TRUE(flightPlanNavStageRescuePlan(false));
    flightPlanNavEngage();

    g_stubHeadingValid = false;
    triggerReached();
    ASSERT_TRUE(g_lastPitchForward);

    flightPlanNavDisengage();
    EXPECT_EQ(g_lastPitchForward, false);
    EXPECT_FALSE(flightPlanNavIsActive());

    // No staged rescue survives disengage: re-engage flies the PG mission.
    flightPlanNavEngage();
    EXPECT_FALSE(flightPlanNavIsRescuePlanActive());
    EXPECT_FALSE(flightPlanNavIsInjectedPlanActive());
    EXPECT_EQ(flightPlanNavGetCurrentIndex(), 0);
}

// --- Full mission run ---

TEST_F(FlightPlanRescueTest, FullRescueRunToLanding)
{
    ASSERT_TRUE(flightPlanNavStageRescuePlan(false));
    flightPlanNavEngage();
    ASSERT_EQ(flightPlanNavGetCurrentIndex(), 0);

    // Heading trusted throughout: wp0 (climb) -> wp1 (home) -> wp2 (land).
    triggerReached();
    ASSERT_EQ(flightPlanNavGetCurrentIndex(), 1);
    ASSERT_EQ(flightPlanNavGetState(), FP_NAV_TARGETING);

    // wp1 (fly home) is an en-route pass-through leg: it advances through the
    // executor's carrot gate on a position update, not the positionNav callback.
    // The estimator places the craft at home (ENU origin), already inside the gate.
    g_stubMicros += 100'000;
    flightPlanNavUpdate(g_stubMicros);
    ASSERT_EQ(flightPlanNavGetCurrentIndex(), 2);
    ASSERT_EQ(flightPlanNavGetState(), FP_NAV_TARGETING);

    triggerReached(); // LAND waypoint: starts the descent
    ASSERT_EQ(flightPlanNavGetState(), FP_NAV_LANDING);

    // Descent establishes.
    g_stubEstimate.velocity.v[ENU_U] = -40.0f; // cm/s
    g_stubMicros += 1'000'000;
    flightPlanNavUpdate(g_stubMicros);
    EXPECT_EQ(g_disarmCalls, 0);

    // Touchdown: quiet timer starts, then expires.
    g_stubEstimate.velocity.v[ENU_U] = 0.0f;
    g_stubMicros += 1'000'000;
    flightPlanNavUpdate(g_stubMicros);
    EXPECT_EQ(g_disarmCalls, 0);

    g_stubMicros += 1'100'000; // past landingDetectionTime (1 s)
    flightPlanNavUpdate(g_stubMicros);

    EXPECT_EQ(g_disarmCalls, 1);
    EXPECT_EQ(g_lastDisarmReason, DISARM_REASON_LANDING);
    EXPECT_EQ(flightPlanNavGetState(), FP_NAV_COMPLETE);
}

// --- Rescue landing speed profile ---

TEST_F(FlightPlanRescueTest, RescueVerticalRateFollowsLandingProfile)
{
    ASSERT_TRUE(flightPlanNavStageRescuePlan(false));
    flightPlanNavEngage();

    // Climb/return legs: the alt-hold coupling caps at ascendRate.
    EXPECT_NEAR(flightPlanNavGetRescueVerticalRateCmS(), 200.0f, 0.01f);

    triggerReached(); // wp0 (climb) reached
    ASSERT_EQ(flightPlanNavGetCurrentIndex(), 1);

    // wp1 (fly home) advances through the executor's carrot gate.
    g_stubMicros += 100'000;
    flightPlanNavUpdate(g_stubMicros);
    ASSERT_EQ(flightPlanNavGetCurrentIndex(), 2);

    triggerReached(); // wp2 (LAND): starts the descent
    ASSERT_EQ(flightPlanNavGetState(), FP_NAV_LANDING);

    // Above the return altitude: descendRate.
    g_stubEstimate.position.v[ENU_U] = 4000.0f; // 40 m > 30 m return alt
    EXPECT_NEAR(flightPlanNavGetRescueVerticalRateCmS(), 200.0f, 0.01f);

    // Below the return altitude: landingRate for the gentle final descent.
    g_stubEstimate.position.v[ENU_U] = 500.0f; // 5 m < 30 m
    EXPECT_NEAR(flightPlanNavGetRescueVerticalRateCmS(), 50.0f, 0.01f);
}

TEST_F(FlightPlanRescueTest, LandingCruiseSpeedProfiledByAltitude)
{
    ASSERT_TRUE(flightPlanNavStageRescuePlan(false));
    flightPlanNavEngage();

    triggerReached();
    g_stubMicros += 100'000;
    flightPlanNavUpdate(g_stubMicros);
    ASSERT_EQ(flightPlanNavGetCurrentIndex(), 2);

    // LAND dispatched while above the return altitude: descendRate cruise,
    // with the alt-hold cap still slowing the descent below it.
    g_stubEstimate.position.v[ENU_U] = 4000.0f;
    triggerReached();
    ASSERT_EQ(flightPlanNavGetState(), FP_NAV_LANDING);
    EXPECT_NEAR(g_lastTarget.cruiseSpeedMps, 2.0f, 0.01f);

    g_stubEstimate.position.v[ENU_U] = 500.0f;
    EXPECT_NEAR(flightPlanNavGetRescueVerticalRateCmS(), 50.0f, 0.01f);
}

TEST_F(FlightPlanRescueTest, LandingCruiseStartsSlowBelowReturnAltitude)
{
    ASSERT_TRUE(flightPlanNavStageRescuePlan(false));
    flightPlanNavEngage();

    triggerReached();
    g_stubMicros += 100'000;
    flightPlanNavUpdate(g_stubMicros);
    ASSERT_EQ(flightPlanNavGetCurrentIndex(), 2);

    // LAND dispatched already below the return altitude (the usual FIXED_ALT
    // case, where the return leg ends at the return altitude): landingRate
    // cruise from the start of the descent.
    g_stubEstimate.position.v[ENU_U] = 500.0f;
    triggerReached();
    ASSERT_EQ(flightPlanNavGetState(), FP_NAV_LANDING);
    EXPECT_NEAR(g_lastTarget.cruiseSpeedMps, 0.5f, 0.01f);
}

TEST_F(FlightPlanRescueTest, FastDescentBrakingAboveLandingAltitudeDoesNotDisarm)
{
    gpsRescueConfigMutable()->returnAltitudeM = 8;
    ASSERT_TRUE(flightPlanNavStageRescuePlan(false));
    flightPlanNavEngage();
    triggerReached();
    g_stubMicros += 100'000;
    flightPlanNavUpdate(g_stubMicros);
    ASSERT_EQ(flightPlanNavGetCurrentIndex(), 2);

    g_stubEstimate.position.v[ENU_U] = 1500.0f;
    g_stubBelowLandingAltitude = false;
    triggerReached();
    ASSERT_EQ(flightPlanNavGetState(), FP_NAV_LANDING);
    g_stubEstimate.velocity.v[ENU_U] = -200.0f;
    g_stubMicros += 200'000;
    flightPlanNavUpdate(g_stubMicros);

    // The 2 -> 0.5 m/s profile transition can briefly arrest the descent at 6.8 m.
    g_stubEstimate.position.v[ENU_U] = 680.0f;
    g_stubEstimate.velocity.v[ENU_U] = 0.0f;
    EXPECT_NEAR(flightPlanNavGetRescueVerticalRateCmS(), 50.0f, 0.01f);
    for (int i = 0; i < 20; ++i) {
        g_stubMicros += 200'000;
        flightPlanNavUpdate(g_stubMicros);
    }
    EXPECT_EQ(g_disarmCalls, 0);
    EXPECT_EQ(flightPlanNavGetState(), FP_NAV_LANDING);

    g_stubEstimate.position.v[ENU_U] = 100.0f;
    g_stubBelowLandingAltitude = true;
    g_stubEstimate.velocity.v[ENU_U] = -50.0f;
    g_stubMicros += 200'000;
    flightPlanNavUpdate(g_stubMicros);
    g_stubEstimate.velocity.v[ENU_U] = 0.0f;
    g_stubMicros += 100'000;
    flightPlanNavUpdate(g_stubMicros);
    EXPECT_EQ(g_disarmCalls, 0);
    g_stubMicros += 1'100'000;
    flightPlanNavUpdate(g_stubMicros);
    EXPECT_EQ(g_disarmCalls, 1);
    EXPECT_EQ(g_lastDisarmReason, DISARM_REASON_LANDING);
}

// --- Estimator-loss abort grace ---

TEST_F(FlightPlanRescueTest, TransientXyInvalidityDoesNotAbort)
{
    ASSERT_TRUE(flightPlanNavStageRescuePlan(false));
    flightPlanNavEngage();
    ASSERT_EQ(flightPlanNavGetState(), FP_NAV_TARGETING);

    // A single-sample XY invalidation (mode-bit glitch, fix dip between
    // consumer ticks): the plan rides through the grace window.
    g_stubMicros += 100'000;
    g_stubValidXY = false;
    flightPlanNavUpdate(g_stubMicros);
    EXPECT_EQ(flightPlanNavGetState(), FP_NAV_TARGETING);

    g_stubMicros += 500'000; // still inside the 1 s grace
    flightPlanNavUpdate(g_stubMicros);
    EXPECT_EQ(flightPlanNavGetState(), FP_NAV_TARGETING);

    // Recovery inside the window resets the grace; a later short dip again
    // rides through rather than accumulating toward an abort.
    g_stubValidXY = true;
    flightPlanNavUpdate(g_stubMicros);
    EXPECT_EQ(flightPlanNavGetState(), FP_NAV_TARGETING);

    g_stubValidXY = false;
    g_stubMicros += 400'000;
    flightPlanNavUpdate(g_stubMicros);
    EXPECT_EQ(flightPlanNavGetState(), FP_NAV_TARGETING);

    g_stubValidXY = true;
    g_stubMicros += 100'000;
    flightPlanNavUpdate(g_stubMicros);
    EXPECT_EQ(flightPlanNavGetState(), FP_NAV_TARGETING);
}

TEST_F(FlightPlanRescueTest, SustainedXyInvalidityAbortsAfterGrace)
{
    ASSERT_TRUE(flightPlanNavStageRescuePlan(false));
    flightPlanNavEngage();
    ASSERT_EQ(flightPlanNavGetState(), FP_NAV_TARGETING);

    g_stubValidXY = false;
    g_stubMicros += 100'000;
    flightPlanNavUpdate(g_stubMicros);
    EXPECT_EQ(flightPlanNavGetState(), FP_NAV_TARGETING);

    // Outliving FP_ESTIMATOR_ABORT_GRACE_US (1 s) aborts on the estimator.
    g_stubMicros += 1'000'000;
    flightPlanNavUpdate(g_stubMicros);
    EXPECT_EQ(flightPlanNavGetState(), FP_NAV_ABORTED);
    EXPECT_EQ(flightPlanNavGetAbortReason(), FP_ABORT_ESTIMATOR);
}

// --- Fallback emergency descent (switch rescue: no fix, or plan aborted) ---

TEST_F(FlightPlanRescueTest, RescueDescentDrivesLandingAndDisarms)
{
    g_stubMicros = 1'000'000;
    EXPECT_FALSE(flightPlanNavIsRescueDescentActive());

    // Runs independently of the executor: alt-hold owns the throttle, this only
    // detects touchdown. Descent established.
    g_stubEstimate.velocity.v[ENU_U] = -40.0f; // cm/s
    flightPlanNavRescueDescent(true, g_stubMicros);
    EXPECT_TRUE(flightPlanNavIsRescueDescentActive());
    EXPECT_FALSE(flightPlanNavIsActive());
    // Estimator at 0 m, below the 30 m return altitude: landingRate cap.
    EXPECT_NEAR(flightPlanNavGetRescueVerticalRateCmS(), 50.0f, 0.01f);
    EXPECT_EQ(g_disarmCalls, 0);

    // Touchdown: descent stops and the vehicle is quiet, then the timer expires.
    g_stubEstimate.velocity.v[ENU_U] = 0.0f;
    g_stubMicros += 100'000;
    flightPlanNavRescueDescent(true, g_stubMicros);
    EXPECT_EQ(g_disarmCalls, 0);

    g_stubMicros += 1'100'000; // past landingDetectionTime (1 s)
    flightPlanNavRescueDescent(true, g_stubMicros);
    EXPECT_EQ(g_disarmCalls, 1);
    EXPECT_EQ(g_lastDisarmReason, DISARM_REASON_LANDING);
}

TEST_F(FlightPlanRescueTest, RescueDescentReleaseClears)
{
    flightPlanNavRescueDescent(true, g_stubMicros);
    EXPECT_TRUE(flightPlanNavIsRescueDescentActive());
    flightPlanNavRescueDescent(false, g_stubMicros);
    EXPECT_FALSE(flightPlanNavIsRescueDescentActive());
}

TEST_F(FlightPlanRescueTest, RescueDescentStopAboveLandingAltitudeDoesNotDisarm)
{
    g_stubMicros = 1'000'000;
    g_stubBelowLandingAltitude = false;
    g_stubEstimate.position.v[ENU_U] = 1500.0f;
    g_stubEstimate.velocity.v[ENU_U] = -200.0f;
    flightPlanNavRescueDescent(true, g_stubMicros);

    g_stubEstimate.position.v[ENU_U] = 680.0f;
    g_stubEstimate.velocity.v[ENU_U] = 0.0f;
    for (int i = 0; i < 10; ++i) {
        g_stubMicros += 1'000'000;
        flightPlanNavRescueDescent(true, g_stubMicros);
    }
    EXPECT_EQ(g_disarmCalls, 0);
}

// --- Leading hold: estimator position, rides while fast, settles ----------

TEST_F(FlightPlanRescueTest, LeadHoldTargetsEstimatorPositionNotGpsSample)
{
    // The staging sample is far off (multipath, or the first fix after an
    // outage); the estimator, fed by velocity too, is not.
    gpsSol.llh.lon = metresToLonUnits(300.0f);
    gpsSol.llh.lat = metresToLatUnits(200.0f);
    g_stubEstimate.position.v[ENU_E] = 1200.0f;
    g_stubEstimate.position.v[ENU_N] = -300.0f;

    ASSERT_TRUE(flightPlanNavStageRescuePlan(false));
    flightPlanNavEngage();

    ASSERT_TRUE(g_lastTarget.valid);
    EXPECT_NEAR(g_lastTarget.targetEfM.x, 12.0f, 0.1f);
    EXPECT_NEAR(g_lastTarget.targetEfM.y, -3.0f, 0.1f);
}

TEST_F(FlightPlanRescueTest, LeadHoldRidesWithAircraftWhileFast)
{
    ASSERT_TRUE(flightPlanNavStageRescuePlan(false));
    flightPlanNavEngage();

    // Well past the settle window and still carrying engage-time speed: the
    // hold rides along (brake where it stops), keeping the return altitude.
    g_stubMicros = 2'000'000;
    g_stubEstimate.position.v[ENU_E] = 2500.0f;
    g_stubEstimate.position.v[ENU_N] = -800.0f;
    g_stubEstimate.velocity.v[ENU_E] = 2000.0f;   // 20 m/s
    flightPlanNavUpdate(g_stubMicros);

    ASSERT_TRUE(g_lastTarget.valid);
    EXPECT_NEAR(g_lastTarget.targetEfM.x, 25.0f, 0.1f);
    EXPECT_NEAR(g_lastTarget.targetEfM.y, -8.0f, 0.1f);
    EXPECT_NEAR(g_lastTarget.targetEfM.z, kDefaultReturnAltM, 0.1f);
    EXPECT_EQ(flightPlanNavGetCurrentIndex(), 0);   // not "reached" at speed
}

TEST_F(FlightPlanRescueTest, LeadHoldFreezesOnceSlowAndSettled)
{
    ASSERT_TRUE(flightPlanNavStageRescuePlan(false));
    flightPlanNavEngage();

    // Slow from the start: the target follows for the settle window only.
    g_stubEstimate.position.v[ENU_E] = 500.0f;      // 5 m east
    g_stubMicros = 500'000;                         // inside the 1 s settle
    flightPlanNavUpdate(g_stubMicros);
    ASSERT_TRUE(g_lastTarget.valid);
    EXPECT_NEAR(g_lastTarget.targetEfM.x, 5.0f, 0.1f);

    g_stubEstimate.position.v[ENU_E] = 900.0f;      // drifting on
    g_stubMicros = 2'000'000;                       // settled and slow: frozen
    flightPlanNavUpdate(g_stubMicros);
    EXPECT_NEAR(g_lastTarget.targetEfM.x, 5.0f, 0.1f);
    EXPECT_NEAR(g_lastTarget.targetEfM.y, 0.0f, 0.1f);
}

TEST_F(FlightPlanRescueTest, LeadHoldCompletesOnlyOnceSlow)
{
    ASSERT_TRUE(flightPlanNavStageRescuePlan(false));
    flightPlanNavEngage();
    // "Within the hold radius" is meaningless while the target rides along.
    EXPECT_NEAR(g_lastTarget.completionSpeedMps, 1.5f, 0.01f);   // the hover gate
    EXPECT_TRUE(g_altitudeArrivalRequired);
}

// --- Return altitude in the estimator's frame --------------------------------

TEST_F(FlightPlanRescueTest, ReturnAltitudeIgnoresGpsAltitudeSample)
{
    gpsRescueConfigMutable()->altitudeMode = GPS_RESCUE_ALT_MODE_FIXED;
    g_stubAltitudeCm = 2000.0f;      // 20 m above arming

    gpsSol.llh.altCm = 3000.0f;      // sample 70 m low
    ASSERT_TRUE(flightPlanNavStageRescuePlan(false));
    flightPlanNavEngage();
    EXPECT_NEAR(g_lastTarget.targetEfM.z, 30.0f, 0.01f);
    flightPlanNavDisengage();

    gpsSol.llh.altCm = 90000.0f;     // sample 80 m high
    ASSERT_TRUE(flightPlanNavStageRescuePlan(false));
    flightPlanNavEngage();
    EXPECT_NEAR(g_lastTarget.targetEfM.z, 30.0f, 0.01f);
}

TEST_F(FlightPlanRescueTest, MaxAltitudeModeIgnoresGpsAltitudeSample)
{
    gpsRescueConfigMutable()->altitudeMode = GPS_RESCUE_ALT_MODE_MAX;
    g_stubMaxAltitudeCm = 4500.0f;   // the peak, in the estimator frame
    g_stubAltitudeCm = 1000.0f;      // engaged 35 m below it
    gpsSol.llh.altCm = 25000.0f;     // an unrelated sample

    ASSERT_TRUE(flightPlanNavStageRescuePlan(false));
    flightPlanNavEngage();

    // Peak + climb: neither the sample nor the height lost since the peak.
    EXPECT_NEAR(g_lastTarget.targetEfM.z, 55.0f, 0.01f);
}

TEST_F(FlightPlanRescueTest, StagedPlanKeepsTheFrameItWasBuiltIn)
{
    // Staged on one sample, engaged later on another: the plan was built in
    // the estimator frame and must not move when the sample does.
    ASSERT_TRUE(flightPlanNavStageRescuePlan(false));
    gpsSol.llh.altCm = 20000.0f;
    flightPlanNavEngage();

    EXPECT_NEAR(g_lastTarget.targetEfM.z, kDefaultReturnAltM, 0.01f);
}

TEST_F(FlightPlanRescueTest, ReplaceInFlightRecapturesAltitudeFrame)
{
    // A waypoint mission engaged when GPS read 100 m AMSL; the rescue replaces
    // it after the receiver's idea of MSL moved 100 m.
    addWaypoint(200000, 0, 15000, WAYPOINT_TYPE_FLYOVER);
    flightPlanNavEngage();
    ASSERT_FALSE(flightPlanNavIsRescuePlanActive());

    gpsSol.llh.altCm = 20000.0f;
    ASSERT_TRUE(flightPlanNavStageRescuePlan(false));

    EXPECT_TRUE(flightPlanNavIsRescuePlanActive());
    EXPECT_EQ(flightPlanNavGetCurrentIndex(), 0);
    ASSERT_TRUE(g_lastTarget.valid);
    EXPECT_NEAR(g_lastTarget.targetEfM.z, kDefaultReturnAltM, 0.01f);
}

// The estimator re-captures its horizontal origin wherever the aircraft is
// whenever horizontal fusion restarts - the instant a GPS outage ends. A plan
// staged just before that must keep its return altitude.

TEST_F(FlightPlanRescueTest, ReturnAltitudeIgnoresGpsOriginRecapture)
{
    // 10 m up (estimator frame); home at 100 m MSL; GPS agrees (110 m MSL).
    g_stubAltitudeCm = 1000.0f;
    gpsSol.llh.altCm = 11000;
    ASSERT_TRUE(flightPlanNavStageRescuePlan(false));

    // Before the plan is engaged, the estimator re-origins at the aircraft:
    // the origin's altitude is now the aircraft's own (110 m MSL) and its
    // position has moved with it.
    g_stubGpsOrigin.altCm = 11000;
    g_stubGpsOrigin.lat = gpsSol.llh.lat;
    g_stubGpsOrigin.lon = gpsSol.llh.lon;
    flightPlanNavEngage();

    ASSERT_TRUE(g_lastTarget.valid);
    // 10 m above the arming point (the estimator's zero), not 10 m below the
    // re-captured origin's idea of MSL.
    EXPECT_NEAR(g_lastTarget.targetEfM.z, 10.0f, 0.01f);
}

TEST_F(FlightPlanRescueTest, ReturnAltitudeSurvivesOriginRecaptureInFlight)
{
    g_stubAltitudeCm = 1000.0f;
    gpsSol.llh.altCm = 11000;
    ASSERT_TRUE(flightPlanNavStageRescuePlan(false));
    flightPlanNavEngage();
    ASSERT_TRUE(g_lastTarget.valid);
    EXPECT_NEAR(g_lastTarget.targetEfM.z, 10.0f, 0.01f);

    // Horizontal fusion restarts under the flying plan: the origin moves and
    // the position controller wipes the nav target, which is re-dispatched.
    g_stubGpsOrigin.altCm = 40000;
    positionNavClearTarget();
    g_stubMicros += 100'000;
    flightPlanNavUpdate(g_stubMicros);

    ASSERT_TRUE(g_lastTarget.valid);
    EXPECT_NEAR(g_lastTarget.targetEfM.z, 10.0f, 0.01f);
}

// --- Resume: carry on home ----------------------------------------------------

TEST_F(FlightPlanRescueTest, ResumePlanHeadsHomeWithoutLeadingHold)
{
    ASSERT_TRUE(flightPlanNavStageRescuePlan(true));
    flightPlanNavEngage();

    EXPECT_TRUE(flightPlanNavIsRescuePlanActive());
    EXPECT_EQ(flightPlanNavGetCurrentIndex(), 0);
    ASSERT_TRUE(g_lastTarget.valid);
    // Waypoint 0 is the fly-home leg itself: home, flown as a carrot leg.
    EXPECT_NEAR(g_lastTarget.targetEfM.x, 0.0f, 0.1f);
    EXPECT_NEAR(g_lastTarget.targetEfM.y, 0.0f, 0.1f);
    EXPECT_LT(g_lastTarget.acceptanceRadiusM, 0.0f);
    EXPECT_EQ(g_lastTarget.callback, nullptr);
    EXPECT_NEAR(g_lastTarget.cruiseSpeedMps, 7.5f, 0.01f);
}

TEST_F(FlightPlanRescueTest, ResumePlanHandsOverToLandingWithoutHoverGate)
{
    ASSERT_TRUE(flightPlanNavStageRescuePlan(true));
    flightPlanNavEngage();

    // Over home at cruise speed. The full plan would park here first (hover
    // gate on the climb-hold); a resumed plan has no hold to wait at.
    g_stubEstimate.velocity.v[ENU_E] = 1700.0f;
    g_stubMicros = 100'000;
    flightPlanNavUpdate(g_stubMicros);

    EXPECT_EQ(flightPlanNavGetCurrentIndex(), 1);
    EXPECT_EQ(flightPlanNavGetState(), FP_NAV_TARGETING);

    // The LAND waypoint is reached: the descent starts.
    triggerReached();
    EXPECT_EQ(flightPlanNavGetState(), FP_NAV_LANDING);
}

TEST_F(FlightPlanRescueTest, ResumePlanRegainsAltitudeAlongTheWay)
{
    // 500 m north of home, 10 m up after the dropout, returning to 30 m.
    gpsRescueConfigMutable()->altitudeMode = GPS_RESCUE_ALT_MODE_FIXED;
    g_stubAltitudeCm = 1000.0f;
    g_stubEstimate.position.v[ENU_U] = 1000.0f;
    g_stubEstimate.position.v[ENU_N] = 50000.0f;

    ASSERT_TRUE(flightPlanNavStageRescuePlan(true));
    flightPlanNavEngage();
    g_stubMicros = 100'000;
    flightPlanNavUpdate(g_stubMicros);
    ASSERT_TRUE(g_lastTarget.valid);
    // Setting out: no climb on the spot, the carrot sits at the current altitude.
    EXPECT_NEAR(g_lastTarget.targetEfM.z, 10.0f, 0.5f);

    // 0.12 m of climb per metre flown since the resume.
    g_stubMicros += 100'000;
    flightPlanNavUpdate(g_stubMicros);        // anchors the leg on the craft
    g_stubEstimate.position.v[ENU_N] = 40000.0f;   // 100 m flown
    g_stubMicros += 100'000;
    flightPlanNavUpdate(g_stubMicros);
    ASSERT_TRUE(g_lastTarget.valid);
    EXPECT_NEAR(g_lastTarget.targetEfM.z, 22.0f, 0.6f);

    // Past 167 m flown the ramp reaches the return altitude and stays there:
    // nearer home it does not come back down.
    g_stubEstimate.position.v[ENU_N] = 5000.0f;    // 495 m flown, 5 m left
    g_stubMicros += 100'000;
    flightPlanNavUpdate(g_stubMicros);
    ASSERT_TRUE(g_lastTarget.valid);
    EXPECT_NEAR(g_lastTarget.targetEfM.z, 30.0f, 0.1f);
}

TEST_F(FlightPlanRescueTest, ResumeRampNeverLowersTheTarget)
{
    // Engaged higher than the ramp has "earned" (28 m up, just setting out):
    // the ramp only lifts the carrot, it never pulls it below the aircraft.
    gpsRescueConfigMutable()->altitudeMode = GPS_RESCUE_ALT_MODE_FIXED;
    g_stubAltitudeCm = 2800.0f;
    g_stubEstimate.position.v[ENU_U] = 2800.0f;
    g_stubEstimate.position.v[ENU_N] = 50000.0f;

    ASSERT_TRUE(flightPlanNavStageRescuePlan(true));
    flightPlanNavEngage();
    g_stubMicros = 100'000;
    flightPlanNavUpdate(g_stubMicros);

    ASSERT_TRUE(g_lastTarget.valid);
    EXPECT_NEAR(g_lastTarget.targetEfM.z, 28.0f, 0.1f);
}

// --- No staging ---

TEST_F(FlightPlanRescueTest, EngageWithoutStagedRunsPgMission)
{
    addWaypoint(200000, 0, 15000, WAYPOINT_TYPE_FLYOVER); // ~2.2 km PG mission

    flightPlanNavEngage();

    EXPECT_FALSE(flightPlanNavIsRescuePlanActive());
    EXPECT_FALSE(flightPlanNavIsInjectedPlanActive());
    EXPECT_EQ(flightPlanNavGetCurrentIndex(), 0);
    EXPECT_EQ(flightPlanNavGetState(), FP_NAV_TARGETING);
    ASSERT_TRUE(g_lastTarget.valid);
    // The PG waypoint's altitude (50 m AMSL) is nowhere near the rescue climb.
    EXPECT_NEAR(g_lastTarget.targetEfM.z, 50.0f, 0.1f);
}
