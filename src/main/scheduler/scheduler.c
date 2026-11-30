/*
 * This file is part of Cleanflight and Betaflight.
 *
 * Cleanflight and Betaflight are free software. You can redistribute
 * this software and/or modify this software under the terms of the
 * GNU General Public License as published by the Free Software
 * Foundation, either version 3 of the License, or (at your option)
 * any later version.
 *
 * Cleanflight and Betaflight are distributed in the hope that they
 * will be useful, but WITHOUT ANY WARRANTY; without even the implied
 * warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this software.
 *
 * If not, see <http://www.gnu.org/licenses/>.
 */

#define SRC_MAIN_SCHEDULER_C_

#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <limits.h>
#include <math.h>

#include "platform.h"

#include "drivers/accgyro/accgyro.h"

#include "build/build_config.h"
#include "build/debug.h"

#include "common/maths.h"
#include "common/time.h"
#include "common/utils.h"

#include "drivers/time.h"
#include "drivers/accgyro/accgyro.h"
#include "drivers/system.h"

#include "fc/core.h"
#include "fc/tasks.h"

#include "rx/rx.h"
#include "flight/failsafe.h"

#include "scheduler.h"

#include "sensors/gyro_init.h"

// DEBUG_SCHEDULER, timings for:
// 0 - Average time spent executing check function
// 1 - Time spent priortising
// 2 - time spent in scheduler

// DEBUG_SCHEDULER_DETERMINISM, requires USE_LATE_TASK_STATISTICS to be defined
// 0 - Gyro task start cycle time in 10th of a us
// 1 - ID of late task
// 2 - Amount task is late in 10th of a us
// 3 - Gyro lock skew in 10th of a us
// 4 - Minimum Gyro period in 100th of a us
// 5 - Maximum Gyro period in 100th of a us
// 6 - Span of Gyro period in 100th of a us
// 7 - Standard deviation of gyro cycle time in 100th of a us

// DEBUG_TIMING_ACCURACY, requires USE_LATE_TASK_STATISTICS to be defined
// 0 - % CPU busy
// 1 - Tasks late in last second
// 2 - Total lateness in last second in 10ths us
// 3 - Total tasks run in last second
// 4 - 10ths % of tasks late in last second
// 7 - Standard deviation of gyro cycle time in 100th of a us

// DEBUG_TASK, requires USE_LATE_TASK_STATISTICS to be defined
// 0 - Value of scheduler_debug_task setting
// 1 - rate (Hz)
// 2 - max (us)
// 3 - average (us)
// 4 - estimated execution time (us)
// 5 - actual execution time (us)
// 6 - difference between estimated and actual execution time
// 7 - late count

extern task_t tasks[];

static FAST_DATA_ZERO_INIT task_t *currentTask = NULL;
static FAST_DATA_ZERO_INIT bool ignoreCurrentTaskExecRate;
static FAST_DATA_ZERO_INIT bool ignoreCurrentTaskExecTime;

int32_t schedLoopStartCycles;
static int32_t schedLoopStartMinCycles;
static int32_t schedLoopStartMaxCycles;
static uint32_t schedLoopStartDeltaDownCycles;
static uint32_t schedLoopStartDeltaUpCycles;

#if defined(SIMULATOR_BUILD)
static void schedulerSimInit(void);
void schedulerSimPrint(void);
#endif

// Realtime tasks gap guard, a fallback for the simulator. scheduler() runs the gyro, filtering
// and PID tasks at a gyro period boundary. When a pass is more than a period late the recovery in
// scheduler() pushes the boundary ahead by whole periods and the realtime tasks wait for it. With
// the guard enabled, a pass that would not run them (the boundary is still ahead) but finds them
// not run for SCHEDULER_REALTIME_MAX_GAP_PERIODS periods counts as a boundary: it runs them at
// once, starts the period grid at its own entry, and goes on to the next boundary one period
// later, running one lower priority task as after any boundary. When they run on time the guard
// does nothing. Compiled for unit tests too, where it is off unless a test enables it.
#define SCHEDULER_REALTIME_MAX_GAP_PERIODS 1

#if defined(SIMULATOR_BUILD) || defined(UNIT_TEST)
STATIC_UNIT_TESTED uint8_t schedulerRealtimeMaxGapPeriods;
static bool schedulerRealtimeSeen;
static uint32_t schedulerRealtimeLastCycles;
#endif

int32_t taskGuardCycles;
static int32_t taskGuardMinCycles;
static int32_t taskGuardMaxCycles;
static uint32_t taskGuardDeltaDownCycles;
static uint32_t taskGuardDeltaUpCycles;

FAST_DATA_ZERO_INIT uint16_t averageSystemLoadPercent = 0;

static FAST_DATA_ZERO_INIT int taskQueuePos = 0;
STATIC_UNIT_TESTED FAST_DATA_ZERO_INIT int taskQueueSize = 0;

static FAST_DATA_ZERO_INIT bool gyroEnabled;

static int32_t desiredPeriodCycles;
STATIC_UNIT_TESTED uint32_t lastTargetCycles;

static uint8_t skippedRxAttempts = 0;
#ifdef USE_OSD
static uint8_t skippedOSDAttempts = 0;
#endif

#if defined(USE_LATE_TASK_STATISTICS)
static uint32_t lateTaskCount = 0;
static uint32_t lateTaskTotal = 0;
static uint32_t taskCount = 0;
static uint32_t lateTaskPercentage = 0;
static uint32_t nextTimingCycles;
static int32_t gyroCyclesNow;
#endif

static timeMs_t lastFailsafeCheckMs = 0;

// No need for a linked list for the queue, since items are only inserted at startup
#ifdef UNIT_TEST
#define TASK_QUEUE_RESERVE 1
#else
#define TASK_QUEUE_RESERVE 0
#endif
STATIC_UNIT_TESTED FAST_DATA_ZERO_INIT task_t* taskQueueArray[TASK_COUNT + 1 + TASK_QUEUE_RESERVE]; // extra item for NULL pointer at end of queue (+ overflow check in UNTT_TEST)

STATIC_UNIT_TESTED void queueClear(void)
{
    memset(taskQueueArray, 0, sizeof(taskQueueArray));
    taskQueuePos = 0;
    taskQueueSize = 0;
}

static bool queueContains(const task_t *task)
{
    for (int ii = 0; ii < taskQueueSize; ++ii) {
        if (taskQueueArray[ii] == task) {
            return true;
        }
    }
    return false;
}

STATIC_UNIT_TESTED bool queueAdd(task_t *task)
{
    if ((taskQueueSize >= TASK_COUNT) || queueContains(task)) {
        return false;
    }
    for (int ii = 0; ii <= taskQueueSize; ++ii) {
        if (taskQueueArray[ii] == NULL || taskQueueArray[ii]->attribute->staticPriority < task->attribute->staticPriority) {
            memmove(&taskQueueArray[ii+1], &taskQueueArray[ii], sizeof(task) * (taskQueueSize - ii));
            taskQueueArray[ii] = task;
            ++taskQueueSize;
            return true;
        }
    }
    return false;
}

STATIC_UNIT_TESTED bool queueRemove(task_t *task)
{
    for (int ii = 0; ii < taskQueueSize; ++ii) {
        if (taskQueueArray[ii] == task) {
            memmove(&taskQueueArray[ii], &taskQueueArray[ii+1], sizeof(task) * (taskQueueSize - ii));
            --taskQueueSize;
            return true;
        }
    }
    return false;
}

/*
 * Returns first item queue or NULL if queue empty
 */
STATIC_UNIT_TESTED FAST_CODE task_t *queueFirst(void)
{
    taskQueuePos = 0;
    return taskQueueArray[0]; // guaranteed to be NULL if queue is empty
}

/*
 * Returns next item in queue or NULL if at end of queue
 */
STATIC_UNIT_TESTED FAST_CODE task_t *queueNext(void)
{
    return taskQueueArray[++taskQueuePos]; // guaranteed to be NULL at end of queue
}

static timeUs_t taskTotalExecutionTime = 0;

void taskSystemLoad(timeUs_t currentTimeUs)
{
    static timeUs_t lastExecutedAtUs;
    timeDelta_t deltaTime = cmpTimeUs(currentTimeUs, lastExecutedAtUs);

    // Calculate system load
    if (deltaTime) {
        averageSystemLoadPercent = 100 * taskTotalExecutionTime / deltaTime;
        taskTotalExecutionTime = 0;
        lastExecutedAtUs = currentTimeUs;
    } else {
        schedulerIgnoreTaskExecTime();
    }

#if ENABLE_SIMULATOR
    averageSystemLoadPercent = 0;
#endif
}

uint32_t getCpuPercentageLate(void)
{
#if defined(USE_LATE_TASK_STATISTICS)
    return lateTaskPercentage;
#else
    return 0;
#endif
}

static timeUs_t checkFuncMaxExecutionTimeUs;
static timeUs_t checkFuncTotalExecutionTimeUs;
static timeUs_t checkFuncMovingSumExecutionTimeUs;
static timeUs_t checkFuncMovingSumDeltaTimeUs;

void getCheckFuncInfo(cfCheckFuncInfo_t *checkFuncInfo)
{
    checkFuncInfo->maxExecutionTimeUs = checkFuncMaxExecutionTimeUs;
    checkFuncInfo->totalExecutionTimeUs = checkFuncTotalExecutionTimeUs;
    checkFuncInfo->averageExecutionTimeUs = checkFuncMovingSumExecutionTimeUs / TASK_STATS_MOVING_SUM_COUNT;
    checkFuncInfo->averageDeltaTimeUs = checkFuncMovingSumDeltaTimeUs / TASK_STATS_MOVING_SUM_COUNT;
}

void getTaskInfo(taskId_e taskId, taskInfo_t * taskInfo)
{
    task_t *taskPtr = getTask(taskId);
    taskInfo->isEnabled = queueContains(taskPtr);
    taskInfo->desiredPeriodUs = taskPtr->attribute->desiredPeriodUs;
    taskInfo->staticPriority = taskPtr->attribute->staticPriority;
    taskInfo->taskName = taskPtr->attribute->taskName;
    taskInfo->subTaskName = taskPtr->attribute->subTaskName;
    taskInfo->maxExecutionTimeUs = taskPtr->maxExecutionTimeUs;
    taskInfo->totalExecutionTimeUs = taskPtr->totalExecutionTimeUs;
    taskInfo->averageExecutionTime10thUs = taskPtr->movingSumExecutionTime10thUs / TASK_STATS_MOVING_SUM_COUNT;
    taskInfo->averageDeltaTime10thUs = taskPtr->movingSumDeltaTime10thUs / TASK_STATS_MOVING_SUM_COUNT;
    taskInfo->latestDeltaTimeUs = taskPtr->taskLatestDeltaTimeUs;
    taskInfo->movingAverageLoad10thPct =  taskPtr->movingSumDeltaTime10thUs == 0 ? 0 : (taskPtr->movingSumStatesExecTime10thUs * 1000) / taskPtr->movingSumDeltaTime10thUs;
    taskInfo->maxLoad10thPct = taskInfo->averageDeltaTime10thUs == 0 ? 0 : (taskPtr->maxStatesExecTimeUs * 10000) /  taskInfo->averageDeltaTime10thUs;

#if defined(USE_LATE_TASK_STATISTICS)
    taskInfo->lateCount = taskPtr->lateCount;
    taskInfo->runCount = taskPtr->runCount;
    taskInfo->execTime = taskPtr->execTime;
#endif
}

void rescheduleTask(taskId_e taskId, timeDelta_t newPeriodUs)
{
    task_t *task;

    if (taskId == TASK_SELF) {
        task = currentTask;
    } else if (taskId < TASK_COUNT) {
        task = getTask(taskId);
    } else {
        return;
    }
    task->attribute->desiredPeriodUs = MAX(SCHEDULER_DELAY_LIMIT, newPeriodUs);  // Limit delay to 100us (10 kHz) to prevent scheduler clogging

    // Catch the case where the gyro loop is adjusted
    if (taskId == TASK_GYRO) {
        desiredPeriodCycles = (int32_t)clockMicrosToCycles((uint32_t)getTask(TASK_GYRO)->attribute->desiredPeriodUs);
    }
}

void setTaskEnabled(taskId_e taskId, bool enabled)
{
    if (taskId == TASK_SELF || taskId < TASK_COUNT) {
        task_t *task = taskId == TASK_SELF ? currentTask : getTask(taskId);
        if (enabled && task->attribute->taskFunc) {
            queueAdd(task);
        } else {
            queueRemove(task);
        }
    }
}

timeDelta_t getTaskDeltaTimeUs(taskId_e taskId)
{
    if (taskId == TASK_SELF) {
        return currentTask->taskLatestDeltaTimeUs;
    } else if (taskId < TASK_COUNT) {
        return getTask(taskId)->taskLatestDeltaTimeUs;
    } else {
        return 0;
    }
}

// Called by tasks executing what are known to be short states
void schedulerIgnoreTaskStateTime(void)
{
    ignoreCurrentTaskExecRate = true;
    ignoreCurrentTaskExecTime = true;
}

// Called by tasks with state machines to only count one state as determining rate
void schedulerIgnoreTaskExecRate(void)
{
    ignoreCurrentTaskExecRate = true;
}

// Called by tasks without state machines executing in what is known to be a shorter time than peak
void schedulerIgnoreTaskExecTime(void)
{
    ignoreCurrentTaskExecTime = true;
}

bool schedulerGetIgnoreTaskExecTime(void)
{
    return ignoreCurrentTaskExecTime;
}

void schedulerResetTaskStatistics(taskId_e taskId)
{
    if (taskId == TASK_SELF) {
        currentTask->anticipatedExecutionTime = 0;
        currentTask->movingSumDeltaTime10thUs = 0;
        currentTask->totalExecutionTimeUs = 0;
        currentTask->maxExecutionTimeUs = 0;
        currentTask->maxStatesExecTimeUs = 0;
    } else if (taskId < TASK_COUNT) {
        getTask(taskId)->anticipatedExecutionTime = 0;
        getTask(taskId)->movingSumDeltaTime10thUs = 0;
        getTask(taskId)->totalExecutionTimeUs = 0;
        getTask(taskId)->maxExecutionTimeUs = 0;
        getTask(taskId)->maxStatesExecTimeUs = 0;
    }
}

void schedulerResetTaskMaxExecutionTime(taskId_e taskId)
{
    if (taskId == TASK_SELF) {
        currentTask->maxExecutionTimeUs = 0;
        currentTask->maxStatesExecTimeUs = 0;
    } else if (taskId < TASK_COUNT) {
        task_t *task = getTask(taskId);
        task->maxExecutionTimeUs = 0;
        task->maxStatesExecTimeUs = 0;
#if defined(USE_LATE_TASK_STATISTICS)
        task->lateCount = 0;
        task->runCount = 0;
#endif
    }
}

void schedulerResetCheckFunctionMaxExecutionTime(void)
{
    checkFuncMaxExecutionTimeUs = 0;
}

void schedulerInit(void)
{
    queueClear();
    queueAdd(getTask(TASK_SYSTEM));

    schedLoopStartMinCycles = clockMicrosToCycles(SCHED_START_LOOP_MIN_US);
    schedLoopStartMaxCycles = clockMicrosToCycles(SCHED_START_LOOP_MAX_US);
    schedLoopStartCycles = schedLoopStartMinCycles;
    schedLoopStartDeltaDownCycles = clockMicrosToCycles(1) / SCHED_START_LOOP_DOWN_STEP;
    schedLoopStartDeltaUpCycles = clockMicrosToCycles(1) / SCHED_START_LOOP_UP_STEP;

    taskGuardMinCycles = clockMicrosToCycles(TASK_GUARD_MARGIN_MIN_US);
    taskGuardMaxCycles = clockMicrosToCycles(TASK_GUARD_MARGIN_MAX_US);
    taskGuardCycles = taskGuardMinCycles;
    taskGuardDeltaDownCycles = clockMicrosToCycles(1) / TASK_GUARD_MARGIN_DOWN_STEP;
    taskGuardDeltaUpCycles = clockMicrosToCycles(1) / TASK_GUARD_MARGIN_UP_STEP;

    desiredPeriodCycles = (int32_t)clockMicrosToCycles((uint32_t)getTask(TASK_GYRO)->attribute->desiredPeriodUs);

#if defined(SIMULATOR_BUILD)
    schedulerRealtimeMaxGapPeriods = SCHEDULER_REALTIME_MAX_GAP_PERIODS;
    schedulerSimInit();
#endif

    lastTargetCycles = getCycleCounter();

#if defined(USE_LATE_TASK_STATISTICS)
    nextTimingCycles = lastTargetCycles;
#endif

    for (taskId_e taskId = 0; taskId < TASK_COUNT; taskId++) {
        schedulerResetTaskStatistics(taskId);
    }
}

static timeDelta_t taskNextStateTime;

FAST_CODE void schedulerSetNextStateTime(timeDelta_t nextStateTime)
{
    taskNextStateTime = nextStateTime;
}

FAST_CODE timeDelta_t schedulerGetNextStateTime(void)
{
    return currentTask->anticipatedExecutionTime >> TASK_EXEC_TIME_SHIFT;
}

FAST_CODE timeUs_t schedulerExecuteTask(task_t *selectedTask, timeUs_t currentTimeUs)
{
    timeUs_t taskExecutionTimeUs = 0;

    if (selectedTask) {
        currentTask = selectedTask;
        ignoreCurrentTaskExecRate = false;
        ignoreCurrentTaskExecTime = false;
        taskNextStateTime = -1;
        selectedTask->lastExecutedAtUs = currentTimeUs;
        selectedTask->lastDesiredAt += selectedTask->attribute->desiredPeriodUs;
        selectedTask->dynamicPriority = 0;

        // Execute task
        const timeUs_t currentTimeBeforeTaskCallUs = micros();
#if defined(USE_LATE_TASK_STATISTICS)
        const timeUs_t estimatedExecutionUs = selectedTask->execTime;
#endif
        selectedTask->attribute->taskFunc(currentTimeBeforeTaskCallUs);
        taskExecutionTimeUs = micros() - currentTimeBeforeTaskCallUs;
        taskTotalExecutionTime += taskExecutionTimeUs;
        if (!ignoreCurrentTaskExecTime) {
            selectedTask->execTimeSinceStatesTime += taskExecutionTimeUs;
        }

        selectedTask->movingSumExecutionTime10thUs += (taskExecutionTimeUs * 10) - selectedTask->movingSumExecutionTime10thUs / TASK_STATS_MOVING_SUM_COUNT;
        if (!ignoreCurrentTaskExecRate) {
            // Record task execution rate and max execution time
            uint32_t deltaStateTime = cmpTimeUs(currentTimeUs, selectedTask->lastStatsAtUs);
            selectedTask->taskLatestDeltaTimeUs = deltaStateTime;
            selectedTask->movingSumDeltaTime10thUs += (selectedTask->taskLatestDeltaTimeUs * 10) - selectedTask->movingSumDeltaTime10thUs / TASK_STATS_MOVING_SUM_COUNT;
            selectedTask->lastStatsAtUs = currentTimeUs;
            selectedTask->movingSumStatesExecTime10thUs += (selectedTask->execTimeSinceStatesTime * 10) - selectedTask->movingSumStatesExecTime10thUs / TASK_STATS_MOVING_SUM_COUNT;
            selectedTask->maxStatesExecTimeUs = MAX(selectedTask->maxStatesExecTimeUs, selectedTask->execTimeSinceStatesTime);
            selectedTask->execTimeSinceStatesTime = 0;
        }

        // Update estimate of expected task duration
        if (taskNextStateTime != -1) {
            selectedTask->anticipatedExecutionTime = taskNextStateTime << TASK_EXEC_TIME_SHIFT;
        } else if (!ignoreCurrentTaskExecTime) {
            timeUs_t taskExecutionEstimateUs = taskExecutionTimeUs;
            if ((TASK_EXEC_TIME_CLAMP_US != 0) && (taskExecutionEstimateUs > TASK_EXEC_TIME_CLAMP_US)) {
                taskExecutionEstimateUs = TASK_EXEC_TIME_CLAMP_US;
            }
            if (taskExecutionEstimateUs > (selectedTask->anticipatedExecutionTime >> TASK_EXEC_TIME_SHIFT)) {
                selectedTask->anticipatedExecutionTime = taskExecutionEstimateUs << TASK_EXEC_TIME_SHIFT;
            } else if (selectedTask->anticipatedExecutionTime > 1) {
                // Slowly decay the max time
                selectedTask->anticipatedExecutionTime--;
            }
        }

        if (!ignoreCurrentTaskExecTime) {
            selectedTask->maxExecutionTimeUs = MAX(selectedTask->maxExecutionTimeUs, taskExecutionTimeUs);
        }

        selectedTask->totalExecutionTimeUs += taskExecutionTimeUs;   // time consumed by scheduler + task
#if defined(USE_LATE_TASK_STATISTICS)
        selectedTask->runCount++;

        if ((selectedTask - tasks) == schedulerConfig()->debugTask) {
            timeUs_t averageDeltaTime10thUs = selectedTask->movingSumDeltaTime10thUs / TASK_STATS_MOVING_SUM_COUNT;
            int16_t taskFrequency = averageDeltaTime10thUs == 0 ? 0 : lrintf(1e7f / averageDeltaTime10thUs);
            DEBUG_SET(DEBUG_TASK, 0, schedulerConfig()->debugTask);
            DEBUG_SET(DEBUG_TASK, 1, taskFrequency);
            DEBUG_SET(DEBUG_TASK, 2, selectedTask->maxExecutionTimeUs);
            DEBUG_SET(DEBUG_TASK, 3, selectedTask->movingSumExecutionTime10thUs / TASK_STATS_MOVING_SUM_COUNT / 10);
            DEBUG_SET(DEBUG_TASK, 4, estimatedExecutionUs);
            DEBUG_SET(DEBUG_TASK, 5, taskExecutionTimeUs);
            DEBUG_SET(DEBUG_TASK, 6, estimatedExecutionUs - taskExecutionTimeUs);
            DEBUG_SET(DEBUG_TASK, 7, selectedTask->lateCount);
        }
#endif
    }

    return taskExecutionTimeUs;
}

#if defined(UNIT_TEST)
STATIC_UNIT_TESTED task_t *unittest_scheduler_selectedTask;
STATIC_UNIT_TESTED uint8_t unittest_scheduler_selectedTaskDynamicPriority;

static void readSchedulerLocals(task_t *selectedTask, uint8_t selectedTaskDynamicPriority)
{
    unittest_scheduler_selectedTask = selectedTask;
    unittest_scheduler_selectedTaskDynamicPriority = selectedTaskDynamicPriority;
}
#endif



#if defined(SIMULATOR_BUILD)
// [SCHEDDBG] Simulator only. run() sleeps between scheduler passes, so a pass is about 100 us
// and the 1 ms gyro period is ten passes. The period boundary is kept relative to the last run
// of the gyro, filtering and PID tasks, and the recovery in scheduler() only pushes it ahead by
// whole periods: after one pass that took more than about two periods (the OS descheduling this
// thread for a few ms does) every later pass is late again, the boundary is pushed on again,
// and the realtime tasks only run when the remainder to that boundary happens to fall under
// schedLoopStartCycles - passes of ~100 us step over those 12 us most of the time. Lower
// priority tasks keep running meanwhile. That starved the realtime tasks for 30-800 ms at a
// time, dozens of times per flight: the controller's gyro stood still at its last sample with
// the accelerometer in the same frames moving, the motors kept their last outputs, and the
// vehicle turned away uncontrolled (launcher failures of 2026-11-27). The gap guard above ends
// it; SITL_SCHED_GUARD=0 disables the guard (to reproduce) and SITL_SCHED_TRACE=<ms> prints the
// last passes whenever the realtime tasks were not run for that long. The printing is done by
// run() after the pass (schedulerSimPrint), so that it does not delay the realtime tasks; it
// does delay the next pass by about a millisecond, so a threshold of a few ms would re-arm
// itself - keep it at 5 ms or more.
#include <stdio.h>
#include <stdlib.h>

#define SCHED_SIM_PASSES 256
#define SCHED_SIM_TEXT (SCHED_SIM_PASSES * 96 + 512)

static uint8_t schedSimTrace;                   // 0 off, 1 recording, 2 a trace waits for run() to print it
static int32_t schedSimTraceGapCycles;
static long schedSimTraceGapMs;
static uint32_t schedSimLastEntryCycles;
static int32_t schedSimPendingGapCycles;
static timeUs_t schedSimPendingFcUs;

struct schedSimPass_s {
    uint32_t iterationCycles;    // from the previous scheduler entry to this one
    int32_t entryRemaining;      // cycles to the gyro period boundary on entry, before the recovery
    uint32_t taskCycles;         // what the task after the realtime tasks took
    int16_t taskId;              // that task, -1 for none
    uint8_t flags;               // 1: boundary pushed on, 2: gap guard ran the realtime tasks, 4: realtime tasks ran
};
static struct schedSimPass_s schedSimRing[SCHED_SIM_PASSES];
static uint8_t schedSimNext;
static char schedSimText[SCHED_SIM_TEXT];

static void schedulerSimInit(void)
{
    const char *trace = getenv("SITL_SCHED_TRACE");
    if (trace != NULL) {
        const long ms = atol(trace);
        if (ms > 0 && ms <= 60000) {
            schedSimTraceGapCycles = (int32_t)clockMicrosToCycles((uint32_t)ms * 1000);
            schedSimTraceGapMs = ms;
            schedSimTrace = 1;
            for (unsigned i = 0; i < SCHED_SIM_PASSES; i++) {
                schedSimRing[i].taskId = -1;
            }
        }
    }
    const char *guard = getenv("SITL_SCHED_GUARD");
    if (guard != NULL && strcmp(guard, "0") == 0) {
        schedulerRealtimeMaxGapPeriods = 0;
    }
    schedSimLastEntryCycles = getCycleCounter();
    // The settings go on disk with every flight log (sitl.log): the state of the guard and the
    // trace threshold of a recorded flight must not have to be inferred from its behaviour.
    fprintf(stderr, "[SCHEDDBG] simulator scheduler: realtime task gap guard %s; starvation trace %s\n",
            schedulerRealtimeMaxGapPeriods != 0 ? "on" : "off (SITL_SCHED_GUARD=0)",
            schedSimTrace != 0 ? "armed" : "off");
    if (schedSimTrace != 0) {
        fprintf(stderr, "[SCHEDDBG] starvation trace threshold %ld ms\n", schedSimTraceGapMs);
    }
}

// Called by run() once a pass is over. One write for the whole trace.
void schedulerSimPrint(void)
{
    if (schedSimTrace != 2) {
        return;
    }
    char *text = schedSimText;
    const char * const end = text + sizeof(schedSimText);
    int written = snprintf(text, end - text, "[SCHEDDBG] realtime tasks not run for %d us, resumed at fc_us %lu "
                         "(gyro period %d us, loop start %d us): the last %d scheduler passes, oldest first; "
                         "flags P boundary pushed on, F gap guard, R realtime tasks ran, T a task ran\n",
                         (int)schedSimPendingGapCycles, (unsigned long)(uint32_t)schedSimPendingFcUs,
                         (int)desiredPeriodCycles, (int)schedLoopStartCycles, SCHED_SIM_PASSES);
    for (unsigned n = 1; written > 0 && text + written < end && n <= SCHED_SIM_PASSES; n++) {
        const struct schedSimPass_s *pass = &schedSimRing[(schedSimNext + n) % SCHED_SIM_PASSES];
        char flags[5];
        flags[0] = (pass->flags & 1) ? 'P' : '-';
        flags[1] = (pass->flags & 2) ? 'F' : '-';
        flags[2] = (pass->flags & 4) ? 'R' : '-';
        flags[3] = (pass->taskId >= 0) ? 'T' : '-';
        flags[4] = '\0';
        text += written;
        written = snprintf(text, end - text, "[SCHEDDBG] %4u %8u %7d   %s  %.20s (%u)\n", n,
                           (unsigned)pass->iterationCycles, (int)pass->entryRemaining, flags,
                           pass->taskId >= 0 ? getTask((taskId_e)pass->taskId)->attribute->taskName : "-",
                           (unsigned)pass->taskCycles);
    }
    if (written > 0) {
        text += written;
        fwrite(schedSimText, 1, text - schedSimText, stderr);
    }
    schedSimTrace = 1;
    schedSimNext = (schedSimNext + 1) % SCHED_SIM_PASSES;
}
#endif

FAST_CODE void scheduler(void)
{
    static uint32_t checkCycles = 0;
    static uint32_t scheduleCount = 0;
#if defined(USE_LATE_TASK_STATISTICS)
    static uint32_t gyroCyclesMean = 0;
    static uint32_t gyroCyclesCount = 0;
    static uint64_t gyroCyclesTotal = 0;
    static float devSquared = 0.0f;
#endif

#if !defined(UNIT_TEST)
    const timeUs_t schedulerStartTimeUs = micros();
#endif
    timeUs_t currentTimeUs;
    uint32_t nowCycles;
    timeUs_t taskExecutionTimeUs = 0;
    task_t *selectedTask = NULL;
    uint16_t selectedTaskDynamicPriority = 0;
    uint32_t nextTargetCycles = 0;
    int32_t schedLoopRemainingCycles;
    bool firstSchedulingOpportunity = false;

#if defined(UNIT_TEST)
    if (nextTargetCycles == 0) {
        lastTargetCycles = getCycleCounter();
        nextTargetCycles = lastTargetCycles + desiredPeriodCycles;
    }
#endif

    if (gyroEnabled) {
        // Realtime gyro/filtering/PID tasks get complete priority
        task_t *gyroTask = getTask(TASK_GYRO);
        nowCycles = getCycleCounter();
#if defined(UNIT_TEST)
        lastTargetCycles = clockMicrosToCycles(gyroTask->lastExecutedAtUs);
#endif
        nextTargetCycles = lastTargetCycles + desiredPeriodCycles;
        schedLoopRemainingCycles = cmpTimeCycles(nextTargetCycles, nowCycles);

#if defined(SIMULATOR_BUILD) || defined(UNIT_TEST)
        const uint32_t realtimeEntryCycles = nowCycles;
        bool realtimeForced = false;
#endif
#if defined(SIMULATOR_BUILD)
        if (schedSimTrace == 1) {
            struct schedSimPass_s *pass = &schedSimRing[schedSimNext];
            pass->iterationCycles = nowCycles - schedSimLastEntryCycles;
            schedSimLastEntryCycles = nowCycles;
            pass->entryRemaining = schedLoopRemainingCycles;
            pass->taskCycles = 0;
            pass->taskId = -1;
            pass->flags = 0;
        }
#endif

        if (schedLoopRemainingCycles < -desiredPeriodCycles) {
            /* A task has so grossly overrun that at entire gyro cycle has been skipped
             * This is most likely to occur when connected to the configurator via USB as the serial
             * task is non-deterministic
             * Recover as best we can, advancing scheduling by a whole number of cycles
             */
            nextTargetCycles += desiredPeriodCycles * (1 + (schedLoopRemainingCycles / -desiredPeriodCycles));
            schedLoopRemainingCycles = cmpTimeCycles(nextTargetCycles, nowCycles);
#if defined(SIMULATOR_BUILD)
            if (schedSimTrace) {
                schedSimRing[schedSimNext].flags |= 1;
            }
#endif
        }

        // Tune out the time lost between completing the last task execution and re-entering the scheduler
        if ((schedLoopRemainingCycles < schedLoopStartMinCycles) &&
            (schedLoopStartCycles < schedLoopStartMaxCycles)) {
            schedLoopStartCycles += schedLoopStartDeltaUpCycles;
        }

#if defined(SIMULATOR_BUILD) || defined(UNIT_TEST)
        // Gap guard: the boundary is still ahead, so this pass would not run the realtime tasks,
        // and they have not run for a period - count this pass as the boundary.
        if (schedulerRealtimeSeen && schedulerRealtimeMaxGapPeriods != 0 &&
            schedLoopRemainingCycles >= schedLoopStartCycles &&
            cmpTimeCycles(nowCycles, schedulerRealtimeLastCycles) >= (int32_t)schedulerRealtimeMaxGapPeriods * desiredPeriodCycles) {
            nextTargetCycles = realtimeEntryCycles;
            schedLoopRemainingCycles = 0;
            realtimeForced = true;
#if defined(SIMULATOR_BUILD)
            if (schedSimTrace) {
                schedSimRing[schedSimNext].flags |= 2;
            }
#endif
        }
#endif

        // Once close to the timing boundary, poll for it's arrival
        if (schedLoopRemainingCycles < schedLoopStartCycles) {
            if (schedLoopStartCycles > schedLoopStartMinCycles) {
                schedLoopStartCycles -= schedLoopStartDeltaDownCycles;
            }
#if !defined(UNIT_TEST)
            while (schedLoopRemainingCycles > 0) {
                nowCycles = getCycleCounter();
                schedLoopRemainingCycles = cmpTimeCycles(nextTargetCycles, nowCycles);
            }
#endif
#if defined(SIMULATOR_BUILD)
            const int32_t realtimeGapCycles = schedulerRealtimeSeen ? cmpTimeCycles(realtimeEntryCycles, schedulerRealtimeLastCycles) : 0;
#endif
#if defined(SIMULATOR_BUILD) || defined(UNIT_TEST)
            schedulerRealtimeLastCycles = realtimeEntryCycles;
            schedulerRealtimeSeen = true;
#endif
            currentTimeUs = micros();
#if defined(SIMULATOR_BUILD)
            if (schedSimTrace) {
                schedSimRing[schedSimNext].flags |= 4;
            }
            if (schedSimTrace == 1 && realtimeGapCycles > schedSimTraceGapCycles) {
                // run() prints it once this pass is over: printing here would hold up the realtime tasks
                schedSimPendingGapCycles = realtimeGapCycles;
                schedSimPendingFcUs = currentTimeUs;
                schedSimTrace = 2;
            }
#endif
            taskExecutionTimeUs += schedulerExecuteTask(gyroTask, currentTimeUs);

            if (gyroFilterReady()) {
                taskExecutionTimeUs += schedulerExecuteTask(getTask(TASK_FILTER), currentTimeUs);
            }
            if (pidLoopReady()) {
                taskExecutionTimeUs += schedulerExecuteTask(getTask(TASK_PID), currentTimeUs);
            }

            // Check for incoming RX data. Don't do this in the checker as that is called repeatedly within
            // a given gyro loop, and ELRS takes a long time to process this and so can only be safely processed
            // before the checkers
            rxFrameCheck(currentTimeUs, cmpTimeUs(currentTimeUs, getTask(TASK_RX)->lastExecutedAtUs));

            // Check for failsafe conditions without reliance on the RX task being well behaved
            if (cmp32(millis(), lastFailsafeCheckMs) > PERIOD_RXDATA_FAILURE) {
                // This is very low cost taking less that 4us every 10ms
                failsafeCheckDataFailurePeriod();
                failsafeUpdateState();
                lastFailsafeCheckMs = millis();
            }

            // This is the first scheduling opportunity after the realtime tasks have run
            firstSchedulingOpportunity = true;

#if defined(USE_LATE_TASK_STATISTICS)
            gyroCyclesNow = cmpTimeCycles(nowCycles, lastTargetCycles);
            gyroCyclesTotal += gyroCyclesNow;
            gyroCyclesCount++;
            DEBUG_SET(DEBUG_SCHEDULER_DETERMINISM, 0, clockCyclesTo10thMicros(gyroCyclesNow));
            int32_t deviationCycles = gyroCyclesNow - gyroCyclesMean;
            devSquared += deviationCycles * deviationCycles;

            // % CPU busy
            DEBUG_SET(DEBUG_TIMING_ACCURACY, 0, getAverageSystemLoadPercent());

            if (cmpTimeCycles(nextTimingCycles, nowCycles) < 0) {
                nextTimingCycles += clockMicrosToCycles(1000000);

                // Tasks late in last second
                DEBUG_SET(DEBUG_TIMING_ACCURACY, 1, lateTaskCount);
                // Total lateness in last second in us
                DEBUG_SET(DEBUG_TIMING_ACCURACY, 2, clockCyclesTo10thMicros(lateTaskTotal));
                // Total tasks run in last second
                DEBUG_SET(DEBUG_TIMING_ACCURACY, 3, taskCount);

                lateTaskPercentage = 1000 * (uint32_t)lateTaskCount / taskCount;
                // 10ths % of tasks late in last second
                DEBUG_SET(DEBUG_TIMING_ACCURACY, 4, lateTaskPercentage);

                float gyroCyclesStdDev = sqrtf(devSquared/gyroCyclesCount);
                int32_t gyroCyclesStdDev100thus = clockCyclesTo100thMicros((int32_t)gyroCyclesStdDev);
                DEBUG_SET(DEBUG_TIMING_ACCURACY, 7, gyroCyclesStdDev100thus);
                DEBUG_SET(DEBUG_SCHEDULER_DETERMINISM, 7, gyroCyclesStdDev100thus);

                gyroCyclesMean = gyroCyclesTotal/gyroCyclesCount;

                devSquared = 0.0f;
                gyroCyclesTotal = 0;
                gyroCyclesCount = 0;
                lateTaskCount = 0;
                lateTaskTotal = 0;
                taskCount = 0;
            }
#endif
            lastTargetCycles = nextTargetCycles;

#if defined(SIMULATOR_BUILD) || defined(UNIT_TEST)
            if (realtimeForced) {
                // This pass counted as the period boundary (the grid starts at its entry) and goes on
                // to the next one, one period later, with the usual budget for one lower priority task.
                nextTargetCycles += desiredPeriodCycles;
            }
#endif

            gyroDev_t *gyro = gyroActiveDev();

            // Bring the scheduler into lock with the gyro
            if (gyro->gyroModeSPI != GYRO_EXTI_NO_INT) {
                // Track the actual gyro rate over given number of cycle times and set the expected timebase
                static uint32_t terminalGyroRateCount = 0;
                static int32_t sampleRateStartCycles;

                if (terminalGyroRateCount == 0) {
                    terminalGyroRateCount = gyro->detectedEXTI + GYRO_RATE_COUNT;
                    sampleRateStartCycles = nowCycles;
                }

                if (gyro->detectedEXTI >= terminalGyroRateCount) {
                    // Calculate the number of clock cycles on average between gyro interrupts
                    uint32_t sampleCycles = nowCycles - sampleRateStartCycles;
                    desiredPeriodCycles = sampleCycles / GYRO_RATE_COUNT;
                    sampleRateStartCycles = nowCycles;
                    terminalGyroRateCount += GYRO_RATE_COUNT;
                }

                // Track the actual gyro rate over given number of cycle times and remove skew
                static uint32_t terminalGyroLockCount = 0;
                static int32_t accGyroSkew = 0;

                int32_t gyroSkew = cmpTimeCycles(nextTargetCycles, gyro->gyroSyncEXTI) % desiredPeriodCycles;
                if (gyroSkew > (desiredPeriodCycles / 2)) {
                    gyroSkew -= desiredPeriodCycles;
                }

                accGyroSkew += gyroSkew;

#if defined(USE_LATE_TASK_STATISTICS)
                static int32_t minGyroPeriod = (int32_t)INT_MAX;
                static int32_t maxGyroPeriod = (int32_t)INT_MIN;
                static uint32_t lastGyroSyncEXTI;

                gyroCyclesNow = cmpTimeCycles(gyro->gyroSyncEXTI, lastGyroSyncEXTI);

                if (gyroCyclesNow) {
                    lastGyroSyncEXTI = gyro->gyroSyncEXTI;
                    // If we're syncing to a short cycle, divide by eight
                    if (gyro->gyroShortPeriod != 0) {
                        gyroCyclesNow /= 8;
                    }
                    if (gyroCyclesNow < minGyroPeriod) {
                        minGyroPeriod = gyroCyclesNow;
                    }
                    // Crude detection of missed cycles caused by configurator traffic
                    if ((gyroCyclesNow > maxGyroPeriod) && (gyroCyclesNow < minGyroPeriod + minGyroPeriod / 2)) {  // 1.5 * minGyroPeriod
                        maxGyroPeriod = gyroCyclesNow;
                    }
                }
#endif

                if (terminalGyroLockCount == 0) {
                    terminalGyroLockCount = gyro->detectedEXTI + GYRO_LOCK_COUNT;
                }

                if (gyro->detectedEXTI >= terminalGyroLockCount) {
                    terminalGyroLockCount += GYRO_LOCK_COUNT;

                    // Move the desired start time of the gyroTask
                    lastTargetCycles -= (accGyroSkew/GYRO_LOCK_COUNT);

#if defined(USE_LATE_TASK_STATISTICS)
                    DEBUG_SET(DEBUG_SCHEDULER_DETERMINISM, 3, clockCyclesTo10thMicros(accGyroSkew/GYRO_LOCK_COUNT));
                    DEBUG_SET(DEBUG_SCHEDULER_DETERMINISM, 4, clockCyclesTo100thMicros(minGyroPeriod));
                    DEBUG_SET(DEBUG_SCHEDULER_DETERMINISM, 5, clockCyclesTo100thMicros(maxGyroPeriod));
                    DEBUG_SET(DEBUG_SCHEDULER_DETERMINISM, 6, clockCyclesTo100thMicros(maxGyroPeriod - minGyroPeriod));
                    minGyroPeriod = INT_MAX;
                    maxGyroPeriod = INT_MIN;
#endif
                    accGyroSkew = 0;
                }
            }
       }
    }

    nowCycles = getCycleCounter();
    schedLoopRemainingCycles = cmpTimeCycles(nextTargetCycles, nowCycles);

    if (!gyroEnabled || (schedLoopRemainingCycles > (int32_t)clockMicrosToCycles(CHECK_GUARD_MARGIN_US))) {
        currentTimeUs = micros();

        // Update task dynamic priorities
        for (task_t *task = queueFirst(); task != NULL; task = queueNext()) {
            if (task->attribute->staticPriority != TASK_PRIORITY_REALTIME) {
                // Task has checkFunc - event driven
                if (task->attribute->checkFunc) {
                    // Increase priority for event driven tasks
                    if (task->dynamicPriority > 0) {
                        task->taskAgePeriods = 1 + (cmpTimeUs(currentTimeUs, task->lastSignaledAtUs) / task->attribute->desiredPeriodUs);
                        task->dynamicPriority = 1 + task->attribute->staticPriority * task->taskAgePeriods;
                    } else if (task->attribute->checkFunc(currentTimeUs, cmpTimeUs(currentTimeUs, task->lastExecutedAtUs))) {
                        const uint32_t checkFuncExecutionTimeUs = cmpTimeUs(micros(), currentTimeUs);
                        checkFuncMovingSumExecutionTimeUs += checkFuncExecutionTimeUs - checkFuncMovingSumExecutionTimeUs / TASK_STATS_MOVING_SUM_COUNT;
                        checkFuncMovingSumDeltaTimeUs += task->taskLatestDeltaTimeUs - checkFuncMovingSumDeltaTimeUs / TASK_STATS_MOVING_SUM_COUNT;
                        checkFuncTotalExecutionTimeUs += checkFuncExecutionTimeUs;   // time consumed by scheduler + task
                        checkFuncMaxExecutionTimeUs = MAX(checkFuncMaxExecutionTimeUs, checkFuncExecutionTimeUs);
                        task->lastSignaledAtUs = currentTimeUs;
                        task->taskAgePeriods = 1;
                        task->dynamicPriority = 1 + task->attribute->staticPriority;
                    } else {
                        task->taskAgePeriods = 0;
                    }
                } else {
                    // Task is time-driven, dynamicPriority is last execution age (measured in desiredPeriods)
                    // Task age is calculated from last execution
                    task->taskAgePeriods = (cmpTimeUs(currentTimeUs, task->lastExecutedAtUs) / task->attribute->desiredPeriodUs);
                    if (task->taskAgePeriods > 0) {
                        task->dynamicPriority = 1 + task->attribute->staticPriority * task->taskAgePeriods;
                    }
                }

                if (task->dynamicPriority > selectedTaskDynamicPriority) {
                    timeDelta_t taskRequiredTimeUs = task->anticipatedExecutionTime >> TASK_EXEC_TIME_SHIFT;
                    int32_t taskRequiredTimeCycles = (int32_t)clockMicrosToCycles((uint32_t)taskRequiredTimeUs);
                    // Allow a little extra time
                    taskRequiredTimeCycles += checkCycles + taskGuardCycles;

                    // If there's no time to run the task, discount it from prioritisation unless aged sufficiently
                    // Don't block the SERIAL task.
                    if ((taskRequiredTimeCycles < schedLoopRemainingCycles) ||
                        ((scheduleCount & SCHED_TASK_DEFER_MASK) == 0) ||
                        ((task - tasks) == TASK_SERIAL)) {
                        selectedTaskDynamicPriority = task->dynamicPriority;
                        selectedTask = task;
                    }
                }
            }

        }

        // The number of cycles taken to run the checkers is quite consistent with some higher spikes, but
        // that doesn't defeat its use
        checkCycles = cmpTimeCycles(getCycleCounter(), nowCycles);

        if (selectedTask) {
            // Recheck the available time as checkCycles is only approximate
            timeDelta_t taskRequiredTimeUs = selectedTask->anticipatedExecutionTime >> TASK_EXEC_TIME_SHIFT;
#if defined(USE_LATE_TASK_STATISTICS)
            selectedTask->execTime = taskRequiredTimeUs;
#endif
            int32_t taskRequiredTimeCycles = (int32_t)clockMicrosToCycles((uint32_t)taskRequiredTimeUs);

            nowCycles = getCycleCounter();
            schedLoopRemainingCycles = cmpTimeCycles(nextTargetCycles, nowCycles);

            // Allow a little extra time
            taskRequiredTimeCycles += taskGuardCycles;

            if (!gyroEnabled || firstSchedulingOpportunity || (taskRequiredTimeCycles < schedLoopRemainingCycles)) {
                uint32_t antipatedEndCycles = nowCycles + taskRequiredTimeCycles;
#if defined(SIMULATOR_BUILD)
                const timeUs_t schedSimBeforeTaskUs = taskExecutionTimeUs;
#endif
                taskExecutionTimeUs += schedulerExecuteTask(selectedTask, currentTimeUs);
#if defined(SIMULATOR_BUILD)
                if (schedSimTrace) {
                    struct schedSimPass_s *pass = &schedSimRing[schedSimNext];
                    pass->taskId = (int16_t)(selectedTask - tasks);
                    pass->taskCycles = (uint32_t)(taskExecutionTimeUs - schedSimBeforeTaskUs);
                }
#endif
                nowCycles = getCycleCounter();
                int32_t cyclesOverdue = cmpTimeCycles(nowCycles, antipatedEndCycles);

#if defined(USE_LATE_TASK_STATISTICS)
                if (cyclesOverdue > 0) {
                    // Serial-writing tasks (TASK_SERIAL, custom link streams) spend
                    // unbounded time in the UART write path; their budget estimate
                    // is meaningless and every run would otherwise count as late,
                    // tripping the ARMING_DISABLED_LOAD gate.
                    const taskId_e lateTaskId = currentTask - tasks;
                    bool lateStatExempt = (lateTaskId == TASK_SERIAL);
#ifdef USE_CUSTOM_LINK
                    lateStatExempt = lateStatExempt ||
                        (lateTaskId >= TASK_CUSTOM_LINK_FAST && lateTaskId <= TASK_CUSTOM_LINK_SLOW);
#endif
                    if (!lateStatExempt) {
                        DEBUG_SET(DEBUG_SCHEDULER_DETERMINISM, 1, currentTask - tasks);
                        DEBUG_SET(DEBUG_SCHEDULER_DETERMINISM, 2, clockCyclesTo10thMicros(cyclesOverdue));
                        currentTask->lateCount++;
                        lateTaskCount++;
                        lateTaskTotal += cyclesOverdue;
                    }
                }
#endif  // USE_LATE_TASK_STATISTICS

                if ((currentTask - tasks) == TASK_RX) {
                    skippedRxAttempts = 0;
                }
#ifdef USE_OSD
                else if ((currentTask - tasks) == TASK_OSD) {
                    skippedOSDAttempts = 0;
                }
#endif

                if ((cyclesOverdue > 0) || (-cyclesOverdue < taskGuardMinCycles)) {
                    if (taskGuardCycles < taskGuardMaxCycles) {
                        taskGuardCycles += taskGuardDeltaUpCycles;
                    }
                } else if (taskGuardCycles > taskGuardMinCycles) {
                    taskGuardCycles -= taskGuardDeltaDownCycles;
                }
#if defined(USE_LATE_TASK_STATISTICS)
                taskCount++;
#endif  // USE_LATE_TASK_STATISTICS
            } else if ((selectedTask->taskAgePeriods > TASK_AGE_EXPEDITE_COUNT) ||
#ifdef USE_OSD
                       (((selectedTask - tasks) == TASK_OSD) && (TASK_AGE_EXPEDITE_OSD != 0) && (++skippedOSDAttempts > TASK_AGE_EXPEDITE_OSD)) ||
#endif
                       (((selectedTask - tasks) == TASK_RX) && (TASK_AGE_EXPEDITE_RX != 0) && (++skippedRxAttempts > TASK_AGE_EXPEDITE_RX))) {
                // If a task has been unable to run, then reduce it's recorded estimated run time to ensure
                // it's ultimate scheduling
                selectedTask->anticipatedExecutionTime *= TASK_AGE_EXPEDITE_SCALE;
            }
        }
    }

#if defined(UNIT_TEST)
    readSchedulerLocals(selectedTask, selectedTaskDynamicPriority);
    UNUSED(taskExecutionTimeUs);
#else
    DEBUG_SET(DEBUG_SCHEDULER, 2, micros() - schedulerStartTimeUs - taskExecutionTimeUs); // time spent in scheduler
#endif

#if defined(SIMULATOR_BUILD)
    if (schedSimTrace == 1) {
        schedSimNext = (schedSimNext + 1) % SCHED_SIM_PASSES;
    }
#endif
    scheduleCount++;
}

void schedulerEnableGyro(void)
{
    gyroEnabled = true;
}

uint16_t getAverageSystemLoadPercent(void)
{
    return averageSystemLoadPercent;
}

float schedulerGetCycleTimeMultiplier(void)
{
    return (float)clockMicrosToCycles(getTask(TASK_GYRO)->attribute->desiredPeriodUs) / desiredPeriodCycles;
}
