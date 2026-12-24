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

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "platform.h"

#include "flight/rescue_switch.h"

#if defined(USE_GPS_RESCUE) && ENABLE_RESCUE_PLAN

void rescueSwitchReset(rescueSwitchState_t *st)
{
    memset(st, 0, sizeof(*st));
}

bool rescueSwitchDebounce(rescueSwitchState_t *st, bool rawActive, uint32_t nowMs)
{
    if (rawActive) {
        st->lastActiveMs = nowMs;
        st->lastActiveValid = true;
        return true;
    }
    return st->lastActiveValid && (nowMs - st->lastActiveMs) < RESCUE_SWITCH_HOLD_MS;
}

rescueSwitchOutput_t rescueSwitchUpdate(
    rescueSwitchState_t *st,
    const rescueSwitchInput_t *in,
    uint32_t nowMs,
    rescueSwitchStageFn stage,
    void *ctx)
{
    rescueSwitchOutput_t out = { .request = false, .descent = false };

    // A plan already flying under this switch with nothing staged: adopt it.
    // This state machine is held in reset while a failsafe runs, and the return
    // it was flying carries on through the failsafe (failsafe.c); on recovery
    // the plan must not be rebuilt over.
    if (!st->staged && in->planActive) {
        st->staged = true;
    }

    // Latch the descent once the staged plan aborts, or on the falling edge of
    // a plan that was flying: the fix-loss disengage path clears the executor
    // without setting FP_NAV_ABORTED, and without this latch the held switch
    // would neither re-stage (staged stays true) nor fall back to the descent.
    // The edge (not a level test) keeps the staging -> engagement gap of the
    // recovery re-stage from re-latching instantly.
    const bool rescuePlanActive = in->planActive;
    const bool rescuePlanLost = st->prevActive && !rescuePlanActive;
    st->prevActive = rescuePlanActive;
    if (rescuePlanActive) {
        st->flewOnce = true;
    }

    if (st->staged && !rescuePlanActive && !in->gpsFix) {
        // Staged but the fix died before engagement could complete: invalidate
        // the staging so the retry loop owns it - no fix means the descent
        // request (!staged), a returning fix means a fresh stage (as a resume
        // once the plan has flown).
        st->staged = false;
        st->gapMs = 0;
    } else if (st->staged && st->flewOnce && !rescuePlanActive && !st->descending) {
        // A plan that flew, then went quiet without aborting while the fix
        // stayed healthy: the gap watchdog latches the descent. The first
        // engagement is exempt - it can legitimately be held off for seconds.
        if (st->gapMs == 0) {
            st->gapMs = nowMs;
        } else if (nowMs - st->gapMs > RESCUE_SWITCH_GAP_WATCHDOG_MS) {
            st->descending = true;
            if (st->abortMs == 0) {
                st->abortMs = nowMs;
            }
        }
    } else {
        st->gapMs = 0;
    }

    if (st->staged && (in->planAborted || rescuePlanLost)) {
        st->descending = true;
        if (st->abortMs == 0) {
            st->abortMs = nowMs;
        }
    }

    // Bounded recovery: a transient abort must not strand an otherwise healthy
    // aircraft in the altitude-only descent far from home. After a dwell,
    // re-stage and re-fly while the navigation inputs are still healthy; capped
    // so a genuinely bad engagement settles into the descent permanently.
    if (st->descending
        && st->restarts < RESCUE_SWITCH_MAX_RESTARTS
        && st->abortMs != 0
        && nowMs - st->abortMs >= RESCUE_SWITCH_ABORT_DWELL_MS
        && in->gpsFix
        && in->xyValid) {
        st->restarts++;
        st->staged = false;
        st->descending = false;
        st->abortMs = 0;
    }

    // Staging, whenever nothing is staged: a fresh activation, the retry while
    // there is no fix or home to build from, or the re-stage after a restart.
    // It is a resume once the plan has flown in this activation.
    if (!st->staged && stage != NULL) {
        st->staged = stage(st->flewOnce, ctx);
    }
    if (st->staged && st->flewOnce && !in->planActive && !st->descending && st->gapMs == 0) {
        // The engagement gap of a re-stage starts with the re-stage itself.
        st->gapMs = nowMs;
    }

    if (st->descending || !st->staged) {
        out.descent = true;
    } else {
        out.request = true;
    }
    return out;
}

#endif
