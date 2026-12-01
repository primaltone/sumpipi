import subprocess
import tempfile

from pathlib import Path

source = Path("ardupi.c").read_text()

definitions = "\n".join(
    line for line in source.splitlines()
    if line.startswith("#define TEMP_HUMIDITY_")
    and not line.startswith("#define TEMP_HUMIDITY_LOG")
)

start = source.index(
    "static struct timespec environmentDeadline;"
)

end = source.index(
    "\nvoid handle_event(", start
)

scheduler = source[start:end]

harness = r'''
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <time.h>
#include <assert.h>
#include <errno.h>

#define TEMP_HUMIDITY 3

static struct timespec simulatedTime;
static int readCount;
static int readResult;
static int transactionDuration;

static int simulated_clock(
    clockid_t clock,
    struct timespec *now)
{
    assert(clock == CLOCK_MONOTONIC);
    *now = simulatedTime;
    return 0;
}

static int ReadSensorData(int sensor)
{
    assert(sensor == TEMP_HUMIDITY);

    readCount++;
    simulatedTime.tv_sec += transactionDuration;

    return readResult;
}

static void errno_abort(char *message)
{
    perror(message);
    exit(EXIT_FAILURE);
}

#define clock_gettime simulated_clock
'''

tests = r'''
#undef clock_gettime

static int passed;

static void check(int condition, const char *name)
{
    if (!condition) {
        fprintf(stderr, "FAIL: %s\n", name);
        exit(EXIT_FAILURE);
    }

    printf("PASS: %s\n", name);
    passed++;
}

static void reset_scheduler(void)
{
    environmentScheduleInitialized = 0;
    environmentRetries = 0;
    environmentDeadline = (struct timespec){0};

    simulatedTime = (struct timespec){0};

    readCount = 0;
    readResult = 7;
    transactionDuration = 0;
}

static void tick(time_t seconds, long nanoseconds)
{
    simulatedTime.tv_sec = seconds;
    simulatedTime.tv_nsec = nanoseconds;

    processEnvironmentRequest();
}

int main(void)
{
    reset_scheduler();

    tick(0, 0);
    check(readCount == 0,
          "No sensor read during initialization");

    tick(59, 999999999);
    check(readCount == 0,
          "No read before 60-second deadline");

    tick(60, 0);
    check(readCount == 1,
          "Read at 60-second deadline");

    tick(60, 0);
    check(readCount == 1,
          "Duplicate request ignored");

    tick(119, 999999999);
    check(readCount == 1,
          "Normal polling cannot occur early");

    tick(120, 0);
    check(readCount == 2,
          "Second normal poll");

    reset_scheduler();
    readResult = -1;

    tick(0, 0);
    tick(60, 0);

    check(readCount == 1,
          "Initial failed read");

    check(environmentRetries == 1,
          "First retry scheduled");

    tick(64, 999999999);
    check(readCount == 1,
          "Retry prohibited before five seconds");

    tick(65, 0);
    check(readCount == 2,
          "Retry permitted after five seconds");

    tick(65, 0);
    check(readCount == 2,
          "Duplicate retry request ignored");

    tick(70, 0);
    tick(75, 0);
    tick(80, 0);
    tick(85, 0);

    check(readCount == 6,
          "Initial attempt plus five retries");

    check(environmentRetries == 0,
          "Retry budget reset after exhaustion");

    tick(90, 0);
    check(readCount == 6,
          "No sixth retry");

    tick(144, 999999999);
    check(readCount == 6,
          "Full polling delay after exhaustion");

    tick(145, 0);
    check(readCount == 7,
          "Normal polling resumes");

    reset_scheduler();
    readResult = -1;

    tick(0, 0);
    tick(60, 0);

    readResult = 7;
    tick(65, 0);

    check(readCount == 2,
          "Successful retry");

    check(environmentRetries == 0,
          "Success clears retry budget");

    tick(70, 0);
    check(readCount == 2,
          "Success cancels further retries");

    tick(125, 0);
    check(readCount == 3,
          "Normal interval after recovery");

    reset_scheduler();
    transactionDuration = 3;
    readResult = -1;

    tick(0, 0);
    tick(60, 0);

    check(environmentDeadline.tv_sec == 68,
          "Retry delay measured from completion");

    tick(67, 999999999);
    check(readCount == 1,
          "Slow transaction cannot shorten delay");

    tick(68, 0);
    check(readCount == 2,
          "Retry after slow transaction");

    reset_scheduler();

    tick(0, 750000000);
    tick(60, 749999999);

    check(readCount == 0,
          "Nanosecond deadline enforced");

    tick(60, 750000000);

    check(readCount == 1,
          "Exact fractional deadline accepted");

    reset_scheduler();

    tick(0, 0);
    tick(300, 0);

    check(readCount == 1,
          "Delayed scheduler performs only one read");

    tick(300, 0);

    check(readCount == 1,
          "No burst of catch-up polls");

    printf("\n%d scheduler tests passed\n", passed);

    return EXIT_SUCCESS;
}
'''

with tempfile.TemporaryDirectory() as directory:
    directory = Path(directory)

    test_source = directory / "scheduler.c"
    executable = directory / "scheduler"

    test_source.write_text(
        harness + "\n"
        + definitions + "\n"
        + scheduler + "\n"
        + tests
    )

    subprocess.run(
        [
            "gcc",
            "-std=gnu11",
            "-Wall",
            "-Wextra",
            "-Werror",
            "-fsanitize=undefined",
            "-fno-sanitize-recover=undefined",
            str(test_source),
            "-o",
            str(executable),
            "-latomic",
        ],
        check=True,
    )

    subprocess.run(
        [str(executable)],
        check=True,
        timeout=5,
    )
