#!/usr/bin/env python3

from pathlib import Path
import subprocess
import tempfile

source = (
    Path(__file__).resolve().parent.parent / "ardupi.c"
).read_text()

# Extract the actual application implementation.
start = source.index("#define EVENT_ATTEMPT_MAX")
end = source.index("#define SUMP_CYCLE_FIELD", start)

# The environment scheduler has its own regression suite.
# Isolate it from interrupt and request dispatch tests.
scheduler_start = source.index(
    "static struct timespec environmentDeadline;", start
)
handler_start = source.index(
    "void handle_event(", scheduler_start
)

source = (
    source[:scheduler_start]
    + "static void processEnvironmentRequest(void) {}\n"
    + source[handler_start:]
)

end = source.index("#define SUMP_CYCLE_FIELD", start)

functions = source[start:end]

harness = r'''
#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>

#define ARDUINO_INT_PIO 7
#define GET_EVENT 2
#define GET_DISTANCE 3
#define GET_TEMP_HUMIDITY 4
#define GET_CURRENT 5
#define INIT 6

#define CURRENTPROBE 1
#define DISTSENSOR1 2
#define TEMP_HUMIDITY 3

struct request {
    int number;
    struct request *next;
};

static int pending;
static int failures;
static int stuckHigh;
static int eventCalls;
static int distanceCalls;
static int delayCalls;
static int passed;
static int failed;

/* Simulated GPIO. */
int digitalRead(int pin)
{
    (void)pin;
    return stuckHigh || pending > 0;
}

/* Simulated Arduino event retrieval. */
int GetEvent(void)
{
    eventCalls++;

    if (failures > 0) {
        failures--;
        return -1;
    }

    if (pending > 0)
        pending--;

    return 7;
}

/* Simulated sensor retrieval. */
int ReadSensorData(int sensorID)
{
    if (sensorID == DISTSENSOR1)
        distanceCalls++;

    return 5;
}

int initSensors(void)
{

    return 0;
}

/* Count retry delays without actually sleeping. */
static int mockDelay(unsigned int duration)
{
    (void)duration;
    delayCalls++;
    return 0;
}

#define usleep mockDelay
'''

tests = r'''
static void reset(int events, int errors, int stuck)
{
    pending = events;
    failures = errors;
    stuckHigh = stuck;
    eventCalls = 0;
    distanceCalls = 0;
    delayCalls = 0;
}

static void check(const char *name, int condition)
{
    printf("[%s] %s\n",
           condition ? "PASS" : "FAIL", name);

    if (condition)
        passed++;
    else
        failed++;
}

int main(void)
{
    struct request eventRequest = {GET_EVENT, NULL};
    struct request distanceRequest = {GET_DISTANCE, NULL};

    reset(0, 0, 0);
    handle_event(&eventRequest);
    check("No pending events",
          eventCalls == 0);

    reset(1, 0, 0);
    handle_event(&eventRequest);
    check("Single pending event",
          eventCalls == 1 && pending == 0);

    reset(3, 0, 0);
    handle_event(&eventRequest);
    check("Multiple pending events",
          eventCalls == 3 && pending == 0);

    reset(5, 0, 0);
    handle_event(&eventRequest);
    check("Exactly five pending events",
          eventCalls == 5 && pending == 0);

    reset(8, 0, 0);
    handle_event(&eventRequest);
    check("Event budget exhausted",
          eventCalls == 5 && pending == 3);

    reset(1, 2, 0);
    handle_event(&eventRequest);
    check("Transient failure followed by recovery",
          eventCalls == 3 && pending == 0 &&
          delayCalls == 2);

    reset(1, 100, 0);
    handle_event(&eventRequest);
    check("Persistent read failure",
          eventCalls == 5 && pending == 1 &&
          delayCalls == 5);

    reset(0, 0, 1);
    handle_event(&eventRequest);
    check("Permanently asserted interrupt",
          eventCalls == 5);

    reset(8, 0, 0);
    handle_event(&eventRequest);
    handle_event(&distanceRequest);
    check("Periodic recovery of remaining events",
          eventCalls == 8 && pending == 0 &&
          distanceCalls == 1);

    reset(0, 0, 0);
    handle_event(&distanceRequest);
    check("Normal distance polling",
          eventCalls == 0 && distanceCalls == 1);

    reset(1, 100, 1);
    handle_event(&distanceRequest);
    check("Distance polling despite persistent failure",
          eventCalls == 5 && distanceCalls == 1);

    reset(0, 0, 1);
    handle_event(&distanceRequest);
    check("Distance polling despite stuck interrupt",
          eventCalls == 5 && distanceCalls == 1);

    printf("\nResults: %d passed, %d failed\n",
           passed, failed);

    return failed ? EXIT_FAILURE : EXIT_SUCCESS;
}
'''

with tempfile.TemporaryDirectory() as directory:
    directory = Path(directory)
    testSource = directory / "test_interrupt_handling.c"
    executable = directory / "test_interrupt_handling"

    testSource.write_text(harness + functions + tests)

    subprocess.run([
        "gcc",
        "-std=gnu11",
        "-Wall",
        "-Wextra",
        "-Werror",
        "-O2",
        str(testSource),
        "-o",
        str(executable)
    ], check=True)

    # A timeout detects regressions involving infinite loops.
    subprocess.run(
        [str(executable)],
        check=True,
        timeout=5
    )
