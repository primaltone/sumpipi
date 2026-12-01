#!/usr/bin/env python3

from pathlib import Path
import subprocess
import tempfile

source = (
    Path(__file__).resolve().parent.parent / "ardupi.c"
).read_text()

start = source.index("static int accumulate_sump_event(")
end = source.index("\n}", start) + 2

function = source[start:end]

harness = r'''
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <inttypes.h>

static int passed;
static int failed;
'''

tests = r'''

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
    uint64_t cycles;
    uint64_t runtime;

    cycles = 0;
    runtime = 0;

    check("First pump event",
          accumulate_sump_event(
              &cycles, &runtime, 5000) == 0 &&
          cycles == 1 &&
          runtime == 5000);

    cycles = 180303;
    runtime = 1180740909;

    check("Existing production counters",
          accumulate_sump_event(
              &cycles, &runtime, 5000) == 0 &&
          cycles == 180304 &&
          runtime == 1180745909);

    cycles = UINT32_MAX;
    runtime = 1000;

    check("Cycle count crosses 32-bit boundary",
          accumulate_sump_event(
              &cycles, &runtime, 5000) == 0 &&
          cycles == UINT64_C(4294967296) &&
          runtime == 6000);

    cycles = 100;
    runtime = UINT32_MAX;

    check("Runtime crosses 32-bit boundary",
          accumulate_sump_event(
              &cycles, &runtime, 1) == 0 &&
          cycles == 101 &&
          runtime == UINT64_C(4294967296));

    cycles = UINT32_MAX;
    runtime = UINT32_MAX;

    check("Both counters cross 32-bit boundary",
          accumulate_sump_event(
              &cycles, &runtime, 1) == 0 &&
          cycles == UINT64_C(4294967296) &&
          runtime == UINT64_C(4294967296));

    cycles = 100;
    runtime = 1000;

    check("Maximum 32-bit event duration",
          accumulate_sump_event(
              &cycles, &runtime, UINT32_MAX) == 0 &&
          cycles == 101 &&
          runtime == UINT64_C(4294968295));

    cycles = 100;
    runtime = 1000;

    check("Zero-duration event preserves runtime",
          accumulate_sump_event(
              &cycles, &runtime, 0) == 0 &&
          cycles == 101 &&
          runtime == 1000);

    cycles = UINT64_MAX - 1;
    runtime = UINT64_MAX - 5000;

    check("Both counters reach exact 64-bit maximum",
          accumulate_sump_event(
              &cycles, &runtime, 5000) == 0 &&
          cycles == UINT64_MAX &&
          runtime == UINT64_MAX);

    cycles = UINT64_MAX;
    runtime = 1000;

    check("Cycle overflow rejected without mutation",
          accumulate_sump_event(
              &cycles, &runtime, 5000) < 0 &&
          cycles == UINT64_MAX &&
          runtime == 1000);

    cycles = 100;
    runtime = UINT64_MAX - 4999;

    check("Runtime overflow rejected without mutation",
          accumulate_sump_event(
              &cycles, &runtime, 5000) < 0 &&
          cycles == 100 &&
          runtime == UINT64_MAX - 4999);

    cycles = UINT64_MAX;
    runtime = UINT64_MAX;

    check("Simultaneous overflow rejected",
          accumulate_sump_event(
              &cycles, &runtime, 1) < 0 &&
          cycles == UINT64_MAX &&
          runtime == UINT64_MAX);

    cycles = 100;
    runtime = UINT64_MAX;

    check("Zero duration at maximum runtime",
          accumulate_sump_event(
              &cycles, &runtime, 0) == 0 &&
          cycles == 101 &&
          runtime == UINT64_MAX);

    cycles = 0;
    runtime = 0;

    int valid = 1;

    for (int i = 0; i < 100000; i++) {
        if (accumulate_sump_event(
                &cycles, &runtime, 5000) != 0) {
            valid = 0;
            break;
        }
    }

    check("Repeated event accumulation",
          valid &&
          cycles == UINT64_C(100000) &&
          runtime == UINT64_C(500000000));

    printf("\nResults: %d passed, %d failed\n",
           passed, failed);

    return failed ? EXIT_FAILURE : EXIT_SUCCESS;
}
'''

with tempfile.TemporaryDirectory() as directory:
    directory = Path(directory)
    testSource = directory / "test_counter_arithmetic.c"
    executable = directory / "test_counter_arithmetic"

    testSource.write_text(
        harness + function + tests
    )

    subprocess.run([
        "gcc",
        "-std=gnu11",
        "-Wall",
        "-Wextra",
        "-Werror",
        "-O2",
        "-fsanitize=undefined",
        "-fno-sanitize-recover=undefined",
        str(testSource),
        "-o",
        str(executable),
        "-latomic"
    ], check=True)

    subprocess.run(
        [str(executable)],
        check=True,
        timeout=10
    )
