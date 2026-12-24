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

#pragma once

#include <stdbool.h>
#include <stdint.h>

#if defined(USE_GPS_RESCUE) && ENABLE_RESCUE_PLAN

// One-key return (the BOXGPSRESCUE switch) as flown by the rescue flight plan.
//
// The switch alone decides between "fly the staged plan" and "fall back to the
// altitude-only descent", and rebuilds the plan after a dropout. This is that
// decision as a pure state machine: no flight modes, no scheduler, no globals,
// so every sequence (fix loss and return, abort and restart, switch dropout)
// is exercised in rescue_switch_unittest.cc.

// A switch that reads inactive for less than this is still "on": one corrupted
// RC frame, or a dial resting on a range boundary, must not drop a plan that is
// halfway home (nor hand the aircraft to the companion, which waits on the same
// signal - see customLinkUpdateRcModes).
#define RESCUE_SWITCH_HOLD_MS               300

// Descent latched (plan aborted or lost): dwell this long before a restart, and
// at most this many restarts per switch activation.
#define RESCUE_SWITCH_ABORT_DWELL_MS        1000
#define RESCUE_SWITCH_MAX_RESTARTS          2

// A plan that flew, then went quiet without aborting while the fix stayed
// healthy: after this long the descent is latched rather than leave the
// aircraft in bare ANGLE at cruise speed.
#define RESCUE_SWITCH_GAP_WATCHDOG_MS       500

typedef struct {
    bool staged;            // a plan is staged (or flying) for this activation
    bool descending;        // fallback descent latched
    bool prevActive;        // the plan was active on the previous update
    bool flewOnce;          // the plan has engaged at least once in this activation
    uint32_t gapMs;         // start of the current engagement gap, 0 = none
    uint32_t abortMs;       // start of the descent latch, 0 = not latched
    uint8_t restarts;
    uint32_t lastActiveMs;  // when the raw switch was last seen active
    bool lastActiveValid;
} rescueSwitchState_t;

typedef struct {
    bool planActive;        // flightPlanNavIsRescuePlanActive()
    bool planAborted;       // flightPlanNavGetState() == FP_NAV_ABORTED
    bool gpsFix;            // STATE(GPS_FIX)
    bool xyValid;           // positionEstimatorIsValidXY()
} rescueSwitchInput_t;

typedef struct {
    bool request;           // fly the staged plan
    bool descent;           // altitude-only fallback descent
} rescueSwitchOutput_t;

// Stage the rescue plan. `resume` asks for the carry-on-home form: once the
// plan has already flown in this activation, a rebuilt plan heads home from
// where the aircraft is instead of parking on the spot and climbing the return
// altitude again. Returns false when the plan cannot be built (no fix/home).
typedef bool (*rescueSwitchStageFn)(bool resume, void *ctx);

void rescueSwitchReset(rescueSwitchState_t *st);

// The switch as the rest of the firmware should see it: active while the raw
// switch is active, and for RESCUE_SWITCH_HOLD_MS after it drops.
bool rescueSwitchDebounce(rescueSwitchState_t *st, bool rawActive, uint32_t nowMs);

// One update per RX cycle while the debounced switch is active and the aircraft
// is armed and not in failsafe. `stage` is called whenever a plan needs
// (re)staging; pass NULL to run without staging (the switch stays unstaged).
rescueSwitchOutput_t rescueSwitchUpdate(
    rescueSwitchState_t *st,
    const rescueSwitchInput_t *in,
    uint32_t nowMs,
    rescueSwitchStageFn stage,
    void *ctx);

#endif
