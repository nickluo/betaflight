// Host regression test for the SITL time base (src/platform/SIMULATOR/sitl.c: micros64/millis64).
//
// Several SITL threads call millis() concurrently. The stock implementation kept two plain
// static accumulators per clock:
//
//     out += (now - last) * simRate;
//     last = now;
//
// A thread whose clock reading predated another thread's update then added a NEGATIVE delta.
// In double arithmetic a delta of -1 us is 2^64 - 1000, which rounds to 2^64; out + 2^64 is
// outside the uint64 range and the conversion (undefined behaviour) restarted the clock from
// zero. Seen in flight (AirSim RTH, 2026-11-25): millis() went 67831 -> 0 while micros() ran
// on, the virtual-GPS rate limiter waited 68 s, the position estimate timed out and the
// rescue descended 68 m from home.
//
// This file carries both implementations verbatim and hammers them from several threads:
//
//     gcc -O2 -pthread src/test/sitl/sitl_timebase_race_test.c -o /tmp/sitl_timebase_race_test
//     /tmp/sitl_timebase_race_test [seconds]        # exit code 0 = the fixed clock never jumps back
#include <pthread.h>
#include <stdatomic.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <time.h>

#define THREADS 6

static struct timespec startTime;
static double simRate = 1.0;

static uint64_t nanos64Real(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (ts.tv_sec * 1e9 + ts.tv_nsec) - (startTime.tv_sec * 1e9 + startTime.tv_nsec);
}

// ---- the implementation before the fix -------------------------------------------
static uint64_t millis64Old(void)
{
    static uint64_t last = 0;
    static uint64_t out = 0;
    const uint64_t now = nanos64Real();

    out += (now - last) * simRate;
    last = now;

    return out / (1000 * 1000);
}

// ---- the implementation in sitl.c (simClockNanos) --------------------------------
static uint64_t simClockNanos(atomic_uint_least64_t *last, atomic_uint_least64_t *out)
{
    const uint64_t now = nanos64Real();
    uint64_t prev = atomic_load_explicit(last, memory_order_acquire);

    while (now > prev) {
        const uint64_t delta = (uint64_t)((double)(now - prev) * simRate);
        if (atomic_compare_exchange_weak_explicit(last, &prev, now, memory_order_acq_rel, memory_order_acquire)) {
            atomic_fetch_add_explicit(out, delta, memory_order_relaxed);
            break;
        }
    }

    return atomic_load_explicit(out, memory_order_acquire);
}

static atomic_uint_least64_t millisLast, millisOut;

static uint64_t millis64New(void)
{
    return simClockNanos(&millisLast, &millisOut) / (1000 * 1000);
}

static volatile int running = 1;

static void *workerOld(void *arg)
{
    long *calls = arg;
    while (running) {
        (void)millis64Old();
        (*calls)++;
    }
    return NULL;
}

static void *workerNew(void *arg)
{
    long *calls = arg;
    while (running) {
        (void)millis64New();
        (*calls)++;
    }
    return NULL;
}

// hammer the clock from THREADS threads for `seconds`; returns how often it went backwards
static long run(int useNew, double seconds, long *calls)
{
    pthread_t th[THREADS];
    long perThread[THREADS] = {0};
    running = 1;
    for (int i = 0; i < THREADS; i++) {
        pthread_create(&th[i], NULL, useNew ? workerNew : workerOld, &perThread[i]);
    }
    const uint64_t realStart = nanos64Real();
    uint64_t prev = useNew ? millis64New() : millis64Old();
    long backwards = 0;
    while (nanos64Real() - realStart < (uint64_t)(seconds * 1e9)) {
        struct timespec pause = {0, 200000};   // sample every 0.2 ms
        nanosleep(&pause, NULL);
        const uint64_t now = useNew ? millis64New() : millis64Old();
        if (now + 1000 < prev) {               // +1000 guards the uint64 wrap
            backwards++;
        }
        prev = now;
    }
    running = 0;
    *calls = 0;
    for (int i = 0; i < THREADS; i++) {
        pthread_join(th[i], NULL);
        *calls += perThread[i];
    }
    return backwards;
}

int main(int argc, char **argv)
{
    const double seconds = argc > 1 ? atof(argv[1]) : 5.0;
    clock_gettime(CLOCK_MONOTONIC, &startTime);
    long calls = 0;

    const long oldBackwards = run(0, seconds, &calls);
    printf("before the fix: %ld backward jumps in %.0f s (%.0f M calls)\n", oldBackwards, seconds, calls / 1e6);

    atomic_store(&millisLast, 0);
    atomic_store(&millisOut, 0);
    calls = 0;
    const long newBackwards = run(1, seconds, &calls);
    printf("with the fix   : %ld backward jumps in %.0f s (%.0f M calls)\n", newBackwards, seconds, calls / 1e6);

    if (newBackwards != 0) {
        printf("FAIL: the fixed clock went backwards\n");
        return 1;
    }
    printf("PASS\n");
    return 0;
}
