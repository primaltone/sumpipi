#!/usr/bin/env python3

from pathlib import Path
import subprocess
import tempfile

source = (
    Path(__file__).resolve().parent.parent / "ardupi.c"
).read_text()

start = source.index("static int join_path(")
end = source.index("\nint SaveSample(", start)

function = source[start:end]

harness = r'''
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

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
    char buf[128];
    char daily[128];

    check("Base with trailing slash",
          join_path(buf, sizeof(buf),
                    "/home/pi/logs/", "sample.txt") == 0 &&
          strcmp(buf, "/home/pi/logs/sample.txt") == 0);

    check("Base without trailing slash",
          join_path(buf, sizeof(buf),
                    "/home/pi/logs", "sample.txt") == 0 &&
          strcmp(buf, "/home/pi/logs/sample.txt") == 0);

    check("Root directory",
          join_path(buf, sizeof(buf), "/", "sample.txt") == 0 &&
          strcmp(buf, "/sample.txt") == 0);

    check("Relative base directory",
          join_path(buf, sizeof(buf), "logs", "sample.txt") == 0 &&
          strcmp(buf, "logs/sample.txt") == 0);

    check("Persistent counter path",
          join_path(buf, sizeof(buf),
                    "/home/pi/logs/", "sump_cycle_stat.txt") == 0 &&
          strcmp(buf, "/home/pi/logs/sump_cycle_stat.txt") == 0);

    check("Daily directory path",
          join_path(daily, sizeof(daily),
                    "/home/pi/logs/", "2026-11-30") == 0 &&
          strcmp(daily, "/home/pi/logs/2026-11-30") == 0);

    check("Complete historical log path",
          join_path(buf, sizeof(buf),
                    daily, "sump_distance.txt") == 0 &&
          strcmp(buf,
                 "/home/pi/logs/2026-11-30/sump_distance.txt") == 0);

    check("Exact buffer capacity",
          join_path(buf, 4, "a", "b") == 0 &&
          strcmp(buf, "a/b") == 0);

    check("Buffer one byte too small",
          join_path(buf, 3, "a", "b") < 0 &&
          buf[0] == '\0');

    check("One-byte buffer",
          join_path(buf, 1, "a", "b") < 0 &&
          buf[0] == '\0');

    check("Zero buffer capacity",
          join_path(buf, 0, "a", "b") < 0);

    check("NULL destination",
          join_path(NULL, sizeof(buf), "a", "b") < 0);

    check("NULL base",
          join_path(buf, sizeof(buf), NULL, "b") < 0);

    check("NULL component",
          join_path(buf, sizeof(buf), "a", NULL) < 0);

    check("Empty base",
          join_path(buf, sizeof(buf), "", "b") < 0);

    check("Empty component",
          join_path(buf, sizeof(buf), "a", "") < 0);

    check("Absolute component rejected",
          join_path(buf, sizeof(buf), "a", "/b") < 0);

    char longBase[256];
    memset(longBase, 'x', sizeof(longBase) - 1);
    longBase[sizeof(longBase) - 1] = '\0';

    check("Oversized base path",
          join_path(buf, sizeof(buf), longBase, "b") < 0 &&
          buf[0] == '\0');

    check("Oversized component",
          join_path(buf, sizeof(buf), "a", longBase) < 0 &&
          buf[0] == '\0');

    char boundary[126];
    memset(boundary, 'x', sizeof(boundary) - 1);
    boundary[sizeof(boundary) - 1] = '\0';

    check("Full 128-byte destination boundary",
          join_path(buf, sizeof(buf), boundary, "b") == 0 &&
          strlen(buf) == 127);

    printf("\nResults: %d passed, %d failed\n",
           passed, failed);

    return failed ? EXIT_FAILURE : EXIT_SUCCESS;
}
'''

with tempfile.TemporaryDirectory() as directory:
    directory = Path(directory)
    testSource = directory / "test_join_path.c"
    executable = directory / "test_join_path"

    testSource.write_text(harness + function + tests)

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
