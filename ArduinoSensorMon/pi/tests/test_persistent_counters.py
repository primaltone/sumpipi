#!/usr/bin/env python3

from pathlib import Path
import subprocess
import tempfile

source = (
    Path(__file__).resolve().parent.parent / "ardupi.c"
).read_text()

def extract(signature):
    start = source.index(signature)
    end = source.index("\n}", start) + 2
    return source[start:end] + "\n"

helpers = (
    extract("static int write_all(") +
    extract("static int join_path(")
)

start = source.index("#define SUMP_CYCLE_FIELD")
end = source.index("\nint setupLogDir(", start)

functions = source[start:end]

harness = r'''
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <limits.h>
#include <stdint.h>
#include <inttypes.h>
#include <unistd.h>
#include <fcntl.h>
#include <sys/stat.h>
#include <dirent.h>

#define SUMP_CYCLE_STAT_FILE "sump_cycle_stat.txt"

char *logFolder = ".";
uint64_t sumpRunCycles;
uint64_t sumpRunTime_ms;

static int passed;
static int failed;
static int writeMode;
static int syncMode;
static int renameFailure;
static int syncCalls;

static ssize_t simulated_write(int fd,
                               const void *buf,
                               size_t length)
{
    if (writeMode == 1 && length > 3)
        length = 3;

    if (writeMode == 2) {
        errno = EIO;
        return -1;
    }

    return write(fd, buf, length);
}

static int simulated_fsync(int fd)
{
    syncCalls++;

    if (syncMode == syncCalls) {
        errno = EIO;
        return -1;
    }

    return fsync(fd);
}

static int simulated_rename(const char *oldPath,
                             const char *newPath)
{
    if (renameFailure) {
        errno = EIO;
        return -1;
    }

    return rename(oldPath, newPath);
}

#define write simulated_write
#define fsync simulated_fsync
#define rename simulated_rename
'''

tests = r'''
#undef write
#undef fsync
#undef rename

static void check(const char *name, int condition)
{
    printf("[%s] %s\n",
           condition ? "PASS" : "FAIL", name);

    if (condition)
        passed++;
    else
        failed++;
}

static void put_file(const char *name,
                     const char *data,
                     size_t length)
{
    FILE *fp = fopen(name, "wb");

    if (!fp)
        exit(EXIT_FAILURE);

    if (fwrite(data, 1, length, fp) != length)
        exit(EXIT_FAILURE);

    if (fclose(fp) != 0)
        exit(EXIT_FAILURE);
}

static void put_text(const char *data)
{
    put_file(SUMP_CYCLE_STAT_FILE, data, strlen(data));
}

static int counters_equal(uint64_t cycles,
                          uint64_t runtime)
{
    uint64_t c = 0;
    uint64_t r = 0;

    return load_sump_counters(
               SUMP_CYCLE_STAT_FILE, &c, &r) == 0 &&
           c == cycles && r == runtime;
}

static int rejects(const char *data)
{
    uint64_t c = 123;
    uint64_t r = 456;

    put_text(data);

    return load_sump_counters(
               SUMP_CYCLE_STAT_FILE, &c, &r) == -1 &&
           c == 123 && r == 456;
}

static int file_equals(const char *expected)
{
    char data[512];
    FILE *fp = fopen(SUMP_CYCLE_STAT_FILE, "rb");

    if (!fp)
        return 0;

    size_t length = fread(data, 1, sizeof(data), fp);
    int error = ferror(fp);
    fclose(fp);

    return !error &&
           length == strlen(expected) &&
           memcmp(data, expected, length) == 0;
}

static int temporary_count(void)
{
    DIR *dir = opendir(".");
    struct dirent *entry;
    int count = 0;

    if (!dir)
        return -1;

    while ((entry = readdir(dir)) != NULL) {
        if (strstr(entry->d_name, ".tmp."))
            count++;
    }

    closedir(dir);
    return count;
}

int main(void)
{
    char record[256];
    char oversized[300];
    struct stat st;

    const char *original =
        "sump_cycle:\t180303\n"
        "sump_run_time:\t1180740909\n";

    put_text(original);

    check("Existing production-format counters",
          counters_equal(180303UL, 1180740909UL));

    put_text("sump_cycle: 0\nsump_run_time: 0\n");

    check("Zero counters accepted",
          counters_equal(0, 0));

    snprintf(record, sizeof(record),
             "sump_cycle: %" PRIu64 "\nsump_run_time: %" PRIu64 "\n",
             UINT64_MAX, UINT64_MAX);

    put_text(record);

    check("Maximum uint64_t counters",
          counters_equal(UINT64_MAX, UINT64_MAX));

    put_text("sump_run_time: 200\nsump_cycle: 100\n");

    check("Reversed field order accepted",
          counters_equal(100, 200));

    put_text("sump_cycle: 100\r\nsump_run_time: 200\r\n");

    check("CRLF line endings accepted",
          counters_equal(100, 200));

    put_text("sump_cycle: 100\nsump_run_time: 200");

    check("Missing final newline accepted",
          counters_equal(100, 200));

    check("Empty file rejected",
          rejects(""));

    check("Missing cycle field rejected",
          rejects("sump_run_time: 200\n"));

    check("Missing runtime field rejected",
          rejects("sump_cycle: 100\n"));

    check("Duplicate cycle field rejected",
          rejects("sump_cycle: 100\n"
                  "sump_cycle: 101\n"
                  "sump_run_time: 200\n"));

    check("Duplicate runtime field rejected",
          rejects("sump_cycle: 100\n"
                  "sump_run_time: 200\n"
                  "sump_run_time: 201\n"));

    check("Negative counter rejected",
          rejects("sump_cycle: -1\nsump_run_time: 200\n"));

    check("Explicit plus sign rejected",
          rejects("sump_cycle: +1\nsump_run_time: 200\n"));

    check("Non-numeric counter rejected",
          rejects("sump_cycle: abc\nsump_run_time: 200\n"));

    check("Numeric suffix rejected",
          rejects("sump_cycle: 100abc\nsump_run_time: 200\n"));

    check("Incorrect field name rejected",
          rejects("sump_cycles: 100\nsump_run_time: 200\n"));

    check("Missing colon rejected",
          rejects("sump_cycle 100\nsump_run_time: 200\n"));

    snprintf(record, sizeof(record),
             "sump_cycle: %" PRIu64 "0\nsump_run_time: 200\n",
             UINT64_MAX);

    check("Numeric overflow rejected",
          rejects(record));

    check("Unexpected third field rejected",
          rejects("sump_cycle: 100\n"
                  "sump_run_time: 200\n"
                  "unknown: 300\n"));

    check("Blank line cannot hide trailing corruption",
          rejects("sump_cycle: 100\n"
                  "sump_run_time: 200\n\n"
                  "corrupt data\n"));

    check("Blank line between fields rejected",
          rejects("sump_cycle: 100\n\n"
                  "sump_run_time: 200\n"));

    memset(oversized, 'x', sizeof(oversized));

    put_file(SUMP_CYCLE_STAT_FILE,
             oversized, sizeof(oversized));

    uint64_t c = 123;
    uint64_t r = 456;

    check("Oversized file rejected without changing outputs",
          load_sump_counters(
              SUMP_CYCLE_STAT_FILE, &c, &r) == -1 &&
          c == 123 && r == 456);

    const char embedded[] =
        "sump_cycle: 100\n"
        "sump_run_time: 200\n\0hidden";

    put_file(SUMP_CYCLE_STAT_FILE,
             embedded, sizeof(embedded) - 1);

    check("Embedded NUL rejected",
          load_sump_counters(
              SUMP_CYCLE_STAT_FILE, &c, &r) == -1 &&
          c == 123 && r == 456);

    unlink(SUMP_CYCLE_STAT_FILE);

    check("Missing file distinguished from corrupt file",
          load_sump_counters(
              SUMP_CYCLE_STAT_FILE, &c, &r) == 1 &&
          c == 123 && r == 456);

    syncCalls = 0;

    check("Create persistent counter file",
          store_sump_counters(".", 100, 200) == 0 &&
          counters_equal(100, 200));

    check("File and directory both synchronized",
          syncCalls == 2);

    check("Persistent file format preserved",
          file_equals(
              "sump_cycle:\t100\n"
              "sump_run_time:\t200\n"));

    check("Persistent file permissions",
          stat(SUMP_CYCLE_STAT_FILE, &st) == 0 &&
          (st.st_mode & 0777) == 0644);

    check("Replace existing counter file",
          store_sump_counters("./", 101, 300) == 0 &&
          counters_equal(101, 300));

    check("Maximum counters survive save and reload",
          store_sump_counters(
              ".", UINT64_MAX, UINT64_MAX) == 0 &&
          counters_equal(UINT64_MAX, UINT64_MAX));


    put_text("sump_cycle: 4294967296\n"
             "sump_run_time: 4294967297\n");

    check("Load counters beyond 32-bit boundary",
          counters_equal(
              UINT64_C(4294967296),
              UINT64_C(4294967297)));

    check("Save counters beyond 32-bit boundary",
          store_sump_counters(
              ".",
              UINT64_C(4294967296),
              UINT64_C(4294967297)) == 0 &&
          counters_equal(
              UINT64_C(4294967296),
              UINT64_C(4294967297)));

    check("Exact large-value persistent file format",
          file_equals(
              "sump_cycle:\t4294967296\n"
              "sump_run_time:\t4294967297\n"));

    check("Exact maximum 64-bit decimal file format",
          store_sump_counters(
              ".", UINT64_MAX, UINT64_MAX) == 0 &&
          file_equals(
              "sump_cycle:\t18446744073709551615\n"
              "sump_run_time:\t18446744073709551615\n"));

    check("UINT64_MAX plus one rejected",
          rejects(
              "sump_cycle: 18446744073709551616\n"
              "sump_run_time: 200\n"));

    check("Runtime overflow rejected independently",
          rejects(
              "sump_cycle: 100\n"
              "sump_run_time: 18446744073709551616\n"));

    writeMode = 1;

    check("Partial counter writes completed",
          store_sump_counters(".", 102, 400) == 0 &&
          counters_equal(102, 400));

    writeMode = 2;

    check("Write failure preserves previous counters",
          store_sump_counters(".", 103, 500) < 0 &&
          counters_equal(102, 400));

    writeMode = 0;
    syncMode = 1;
    syncCalls = 0;

    check("File fsync failure preserves previous counters",
          store_sump_counters(".", 103, 500) < 0 &&
          counters_equal(102, 400));

    syncMode = 0;
    renameFailure = 1;

    check("Rename failure preserves previous counters",
          store_sump_counters(".", 103, 500) < 0 &&
          counters_equal(102, 400));

    renameFailure = 0;
    syncMode = 2;
    syncCalls = 0;

    check("Directory fsync failure reported after replacement",
          store_sump_counters(".", 103, 500) < 0 &&
          counters_equal(103, 500));

    syncMode = 0;

    check("Missing destination directory rejected",
          store_sump_counters("missing", 100, 200) < 0);

    check("Temporary files cleaned after failures",
          temporary_count() == 0);

    put_text(original);

    setupSumpData();

    check("Valid startup enables persistent updates",
          sumpStatsWritable == 1 &&
          sumpRunCycles == 180303UL &&
          sumpRunTime_ms == 1180740909UL);

    sumpRunCycles++;
    sumpRunTime_ms += 5000;

    UpdateSumpStats();

    check("Pump event updates persistent counters",
          counters_equal(180304UL, 1180745909UL));

    put_text("corrupt counter file\n");

    setupSumpData();

    check("Corrupt startup disables persistent updates",
          sumpStatsWritable == 0);

    check("Corrupt startup leaves in-memory counters unchanged",
          sumpRunCycles == 180304UL &&
          sumpRunTime_ms == 1180745909UL);

    UpdateSumpStats();

    check("Corrupt original file preserved",
          file_equals("corrupt counter file\n"));

    unlink(SUMP_CYCLE_STAT_FILE);

    setupSumpData();

    check("Missing startup file disables persistent updates",
          sumpStatsWritable == 0);

    UpdateSumpStats();

    check("Missing file not silently recreated",
          access(SUMP_CYCLE_STAT_FILE, F_OK) != 0);

    put_text(original);
    setupSumpData();

    check("Restored valid file enables updates again",
          sumpStatsWritable == 1 &&
          sumpRunCycles == 180303UL &&
          sumpRunTime_ms == 1180740909UL);

    printf("\nResults: %d passed, %d failed\n",
           passed, failed);

    return failed ? EXIT_FAILURE : EXIT_SUCCESS;
}
'''

with tempfile.TemporaryDirectory() as directory:
    directory = Path(directory)
    testSource = directory / "test_persistent_counters.c"
    executable = directory / "test_persistent_counters"

    testSource.write_text(
        harness + helpers + functions + tests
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
        cwd=directory,
        check=True,
        timeout=30
    )
