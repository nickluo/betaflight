/*
 * This file is part of Cleanflight and Betaflight.
 *
 * Cleanflight and Betaflight are free software you can redistribute
 * this software and/or modify it under the terms of the GNU General
 * Public License as published by the Free Software Foundation,
 * either version 3 of the License, or (at your option) any later version.
 *
 * Cleanflight and Betaflight is distributed in the hope that it
 * will be useful, but WITHOUT ANY WARRANTY; without even the implied
 * warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this software.
 *
 * If not, see <http://www.gnu.org/licenses/>.
 */

// One-key-return switch logic (flight/rescue_switch.c): staging retries, the
// fallback descent, the descent latch, the bounded restart and the resume
// after a dropout, driven as the pure state machine it is.

#include <stdint.h>
#include <stdbool.h>
#include <string.h>

extern "C" {
    #include "platform.h"

    #include "flight/rescue_switch.h"
}

#include "unittest_macros.h"
#include "gtest/gtest.h"

struct StageLog {
    int calls;
    bool lastResume;
    bool result;     // what building the plan comes to with a fix and home present
    bool fixOk;      // no fix, no plan: as flightPlanNavStageRescuePlan
};

static StageLog g_stage;

extern "C" {
static bool stagePlan(bool resume, void *ctx)
{
    StageLog *log = (StageLog *)ctx;
    log->calls++;
    log->lastResume = resume;
    return log->result && log->fixOk;
}
}

class RescueSwitchTest : public ::testing::Test {
protected:
    rescueSwitchState_t st;
    rescueSwitchInput_t in;

    void SetUp() override
    {
        rescueSwitchReset(&st);
        memset(&in, 0, sizeof(in));
        in.gpsFix = true;
        in.xyValid = true;
        g_stage.calls = 0;
        g_stage.lastResume = false;
        g_stage.result = true;
        g_stage.fixOk = true;
    }

    rescueSwitchOutput_t step(uint32_t nowMs)
    {
        g_stage.fixOk = in.gpsFix;
        return rescueSwitchUpdate(&st, &in, nowMs, stagePlan, &g_stage);
    }

    // The plan has been staged, engaged, and is flying (one staging call so far).
    void fly(uint32_t nowMs)
    {
        step(nowMs);
        in.planActive = true;
        step(nowMs + 10);
        ASSERT_EQ(1, g_stage.calls);
    }

    // The flying plan aborted: descent latched, plan gone.
    void abortAndDrop(uint32_t nowMs)
    {
        in.planAborted = true;
        step(nowMs);
        in.planAborted = false;
        in.planActive = false;
    }
};

// --- Fresh activation ---

TEST_F(RescueSwitchTest, FreshSwitchStagesAFullPlanAndRequestsIt)
{
    const rescueSwitchOutput_t out = step(1000);

    EXPECT_TRUE(out.request);
    EXPECT_FALSE(out.descent);
    EXPECT_EQ(1, g_stage.calls);
    EXPECT_FALSE(g_stage.lastResume);   // nothing has flown yet: climb-hold first
    EXPECT_TRUE(st.staged);
    EXPECT_FALSE(st.flewOnce);
}

TEST_F(RescueSwitchTest, StagingFailureFallsBackToDescentAndIsRetried)
{
    g_stage.result = false;

    rescueSwitchOutput_t out = step(1000);
    EXPECT_TRUE(out.descent);
    EXPECT_FALSE(out.request);
    EXPECT_EQ(1, g_stage.calls);

    // Retried every cycle while the fix/home are missing.
    out = step(1020);
    EXPECT_TRUE(out.descent);
    EXPECT_EQ(2, g_stage.calls);

    // A fix returns: the plan stages and is requested.
    g_stage.result = true;
    out = step(1040);
    EXPECT_TRUE(out.request);
    EXPECT_FALSE(out.descent);
    EXPECT_EQ(3, g_stage.calls);
}

TEST_F(RescueSwitchTest, WithoutStagingTheSwitchOnlyDescends)
{
    const rescueSwitchOutput_t out = rescueSwitchUpdate(&st, &in, 1000, NULL, NULL);

    EXPECT_TRUE(out.descent);
    EXPECT_FALSE(out.request);
    EXPECT_FALSE(st.staged);
}

TEST_F(RescueSwitchTest, ResetClearsEverything)
{
    fly(1000);
    abortAndDrop(1010);

    rescueSwitchReset(&st);

    EXPECT_FALSE(st.staged);
    EXPECT_FALSE(st.descending);
    EXPECT_FALSE(st.prevActive);
    EXPECT_FALSE(st.flewOnce);
    EXPECT_EQ(0, st.restarts);
    EXPECT_EQ(0, st.abortMs);
    EXPECT_EQ(0, st.gapMs);
}

// --- Engagement and the first-engage exemption ---

TEST_F(RescueSwitchTest, PlanStillFlyingAfterAFailsafeIsAdoptedNotRebuilt)
{
    // The switch state machine is held in reset while a failsafe runs; the
    // return it was flying carries on through it. On recovery the plan is
    // simply picked back up: nothing is re-staged over it.
    in.planActive = true;
    rescueSwitchOutput_t out = step(5000);

    EXPECT_TRUE(out.request);
    EXPECT_FALSE(out.descent);
    EXPECT_EQ(0, g_stage.calls);
    EXPECT_TRUE(st.staged);
    EXPECT_TRUE(st.flewOnce);

    // ... and an abort from here restarts as a resume, like any other.
    in.planAborted = true;
    out = step(5010);
    EXPECT_TRUE(out.descent);
    in.planAborted = false;
    in.planActive = false;
    out = step(st.abortMs + RESCUE_SWITCH_ABORT_DWELL_MS);
    EXPECT_TRUE(out.request);
    EXPECT_EQ(1, g_stage.calls);
    EXPECT_TRUE(g_stage.lastResume);
}

TEST_F(RescueSwitchTest, FirstEngagementMayTakeAsLongAsItNeeds)
{
    // Staged, never yet engaged, fix healthy: the gap watchdog is for plans
    // that flew, not for an executor that has not been handed the plan yet.
    step(1000);
    for (uint32_t t = 1100; t <= 5000; t += 100) {
        const rescueSwitchOutput_t out = step(t);
        ASSERT_TRUE(out.request) << "t=" << t;
        ASSERT_FALSE(out.descent) << "t=" << t;
    }
    EXPECT_EQ(1, g_stage.calls);
    EXPECT_FALSE(st.descending);
}

TEST_F(RescueSwitchTest, EngagementLatchesFlewOnce)
{
    fly(1000);
    EXPECT_TRUE(st.flewOnce);

    // ... and survives the plan going away.
    in.planActive = false;
    step(1100);
    EXPECT_TRUE(st.flewOnce);
}

// --- GPS fix loss ---

TEST_F(RescueSwitchTest, FixLossAfterEngagementDescendsThenResumes)
{
    fly(1000);

    // The plan is dropped (AUTOPILOT needs the fix) and the fix is gone.
    in.planActive = false;
    in.gpsFix = false;
    rescueSwitchOutput_t out = step(2000);
    EXPECT_TRUE(out.descent);
    EXPECT_FALSE(out.request);
    EXPECT_FALSE(st.staged);

    // Still no fix: staging is retried and comes to nothing.
    out = step(2100);
    EXPECT_TRUE(out.descent);
    EXPECT_FALSE(st.staged);
    EXPECT_EQ(3, g_stage.calls);        // retried on every cycle

    // A fix returns: the plan is rebuilt - as a resume, it has already flown -
    // and requested in the same cycle.
    in.gpsFix = true;
    out = step(3000);
    EXPECT_TRUE(out.request);
    EXPECT_FALSE(out.descent);
    EXPECT_EQ(4, g_stage.calls);
    EXPECT_TRUE(g_stage.lastResume);
}

TEST_F(RescueSwitchTest, FixLossBeforeThePlanEverFlewRebuildsAFullPlan)
{
    step(1000);                 // staged, not yet engaged

    in.planActive = false;
    in.gpsFix = false;
    rescueSwitchOutput_t out = step(2000);
    EXPECT_TRUE(out.descent);

    in.gpsFix = true;
    out = step(3000);
    EXPECT_TRUE(out.request);
    EXPECT_EQ(3, g_stage.calls);        // retried while the fix was gone
    EXPECT_FALSE(g_stage.lastResume);   // the climb-hold has not happened yet
}

TEST_F(RescueSwitchTest, FixLossWithThePlanStillFlyingChangesNothing)
{
    // The cycle in which the fix drops, before the executor has been told:
    // nothing is unlatched.
    fly(1000);
    in.gpsFix = false;
    const rescueSwitchOutput_t out = step(2000);

    EXPECT_TRUE(out.request);
    EXPECT_FALSE(out.descent);
    EXPECT_TRUE(st.staged);
}

// --- Plan lost / aborted ---

TEST_F(RescueSwitchTest, PlanLostWithFixHealthyLatchesTheDescent)
{
    fly(1000);

    // The executor went away without an abort and the fix never dropped.
    in.planActive = false;
    const rescueSwitchOutput_t out = step(1100);

    EXPECT_TRUE(out.descent);
    EXPECT_FALSE(out.request);
    EXPECT_TRUE(st.descending);
    EXPECT_NE(0u, st.abortMs);
}

TEST_F(RescueSwitchTest, AbortLatchesTheDescent)
{
    fly(1000);
    in.planAborted = true;

    const rescueSwitchOutput_t out = step(1100);

    EXPECT_TRUE(out.descent);
    EXPECT_FALSE(out.request);
    EXPECT_TRUE(st.descending);
}

TEST_F(RescueSwitchTest, RestartWaitsForTheDwell)
{
    fly(1000);
    abortAndDrop(1100);
    const uint32_t latchMs = st.abortMs;

    // Just before the dwell ends: still descending, nothing re-staged.
    rescueSwitchOutput_t out = step(latchMs + RESCUE_SWITCH_ABORT_DWELL_MS - 1);
    EXPECT_TRUE(out.descent);
    EXPECT_EQ(1, g_stage.calls);

    // At the dwell: re-staged as a resume and requested.
    out = step(latchMs + RESCUE_SWITCH_ABORT_DWELL_MS);
    EXPECT_TRUE(out.request);
    EXPECT_FALSE(out.descent);
    EXPECT_EQ(2, g_stage.calls);
    EXPECT_TRUE(g_stage.lastResume);
    EXPECT_EQ(1, st.restarts);
}

TEST_F(RescueSwitchTest, RestartNeedsThePositionEstimate)
{
    fly(1000);
    abortAndDrop(1100);
    const uint32_t latchMs = st.abortMs;
    const uint32_t dueMs = latchMs + RESCUE_SWITCH_ABORT_DWELL_MS;

    // The dwell is over but the position estimate is not back: keep descending.
    in.xyValid = false;
    rescueSwitchOutput_t out = step(dueMs);
    EXPECT_TRUE(out.descent);
    EXPECT_EQ(1, g_stage.calls);

    in.xyValid = true;
    out = step(dueMs + 10);
    EXPECT_TRUE(out.request);
    EXPECT_EQ(2, g_stage.calls);
    EXPECT_TRUE(g_stage.lastResume);
}

TEST_F(RescueSwitchTest, RestartBudgetIsTwoPerSwitchActivation)
{
    fly(1000);
    uint32_t now = 1100;
    for (int restart = 1; restart <= 2; restart++) {
        abortAndDrop(now);
        const rescueSwitchOutput_t out = step(st.abortMs + RESCUE_SWITCH_ABORT_DWELL_MS);
        EXPECT_TRUE(out.request) << "restart " << restart;
        EXPECT_EQ(1 + restart, g_stage.calls);
        EXPECT_TRUE(g_stage.lastResume);
        now = st.abortMs + RESCUE_SWITCH_ABORT_DWELL_MS + 10;
    }

    // Third abort: the budget is spent, the descent is final.
    in.planActive = true;
    step(now);
    abortAndDrop(now + 10);
    const int callsAfterBudget = g_stage.calls;
    for (uint32_t t = 0; t <= 5 * RESCUE_SWITCH_ABORT_DWELL_MS; t += 100) {
        const rescueSwitchOutput_t out = step(st.abortMs + t);
        ASSERT_TRUE(out.descent) << "t=" << t;
        ASSERT_FALSE(out.request) << "t=" << t;
    }
    EXPECT_EQ(callsAfterBudget, g_stage.calls);
    EXPECT_EQ(RESCUE_SWITCH_MAX_RESTARTS, st.restarts);
}

TEST_F(RescueSwitchTest, DialCycleRefillsTheRestartBudget)
{
    fly(1000);
    abortAndDrop(1100);
    step(st.abortMs + RESCUE_SWITCH_ABORT_DWELL_MS);
    EXPECT_EQ(1, st.restarts);

    // The pilot turns the return switch off and on again.
    rescueSwitchReset(&st);

    EXPECT_EQ(0, st.restarts);
    const rescueSwitchOutput_t out = step(5000);
    EXPECT_TRUE(out.request);
    EXPECT_EQ(3, g_stage.calls);          // a fresh full plan...
    EXPECT_FALSE(g_stage.lastResume);     // ... climb-hold first, as at the first flip
}

// --- Gap watchdog ---

TEST_F(RescueSwitchTest, RestartThatNeverEngagesTripsTheGapWatchdog)
{
    fly(1000);
    abortAndDrop(1100);
    const uint32_t restartMs = st.abortMs + RESCUE_SWITCH_ABORT_DWELL_MS;
    step(restartMs);                       // re-staged (resume), requested
    ASSERT_TRUE(st.staged);
    ASSERT_FALSE(st.descending);

    // The executor never picks the plan up, though the fix stays healthy.
    rescueSwitchOutput_t out = step(restartMs + RESCUE_SWITCH_GAP_WATCHDOG_MS);
    EXPECT_TRUE(out.request);

    out = step(restartMs + RESCUE_SWITCH_GAP_WATCHDOG_MS + 1);
    EXPECT_TRUE(out.descent);
    EXPECT_FALSE(out.request);
    EXPECT_TRUE(st.descending);
}

TEST_F(RescueSwitchTest, RestartThatEngagesInTimeFliesOn)
{
    fly(1000);
    abortAndDrop(1100);
    const uint32_t restartMs = st.abortMs + RESCUE_SWITCH_ABORT_DWELL_MS;
    step(restartMs);                       // re-staged (resume)

    in.planActive = true;
    for (uint32_t t = restartMs + 50; t <= restartMs + 4 * RESCUE_SWITCH_GAP_WATCHDOG_MS; t += 50) {
        const rescueSwitchOutput_t out = step(t);
        ASSERT_TRUE(out.request) << "t=" << t;
        ASSERT_FALSE(out.descent) << "t=" << t;
    }
    EXPECT_FALSE(st.descending);
    EXPECT_EQ(2, g_stage.calls);
}

// --- Debounce ---

TEST_F(RescueSwitchTest, SwitchIsSeenActiveWhileHeldAfterADrop)
{
    EXPECT_TRUE(rescueSwitchDebounce(&st, true, 10000));

    // Drops: still active for the hold time...
    EXPECT_TRUE(rescueSwitchDebounce(&st, false, 10000 + RESCUE_SWITCH_HOLD_MS - 1));
    // ... and gone once it has elapsed.
    EXPECT_FALSE(rescueSwitchDebounce(&st, false, 10000 + RESCUE_SWITCH_HOLD_MS));
    EXPECT_FALSE(rescueSwitchDebounce(&st, false, 10000 + RESCUE_SWITCH_HOLD_MS + 1));

    // Back on: active at once.
    EXPECT_TRUE(rescueSwitchDebounce(&st, true, 20000));
    EXPECT_TRUE(rescueSwitchDebounce(&st, false, 20000 + 1));
}

TEST_F(RescueSwitchTest, SwitchNeverSeenOnIsNotActive)
{
    EXPECT_FALSE(rescueSwitchDebounce(&st, false, 5000));
}

TEST_F(RescueSwitchTest, DebounceForgetsTheSwitchOnceReset)
{
    EXPECT_TRUE(rescueSwitchDebounce(&st, true, 10000));

    rescueSwitchReset(&st);

    EXPECT_FALSE(rescueSwitchDebounce(&st, false, 10001));
}

TEST_F(RescueSwitchTest, DebounceSurvivesMillisRollover)
{
    const uint32_t beforeWrap = 0xFFFFFFF0u - 10u;
    EXPECT_TRUE(rescueSwitchDebounce(&st, true, beforeWrap));

    // 20 ms after the drop, across the uint32 wrap: still inside the hold.
    EXPECT_TRUE(rescueSwitchDebounce(&st, false, beforeWrap + 20u));
    EXPECT_FALSE(rescueSwitchDebounce(&st, false, beforeWrap + RESCUE_SWITCH_HOLD_MS));
}
