#!/usr/bin/env python3

from pathlib import Path
import subprocess
import tempfile

source = (
    Path(__file__).resolve().parent.parent / "ardupi.c"
).read_text()

start = source.index("static int write_all(")
end = source.index("\nvoid err_abort(", start)

functions = source[start:end]

start = source.index("int writeToTempFile(")
end = source.index("\nint ReadSensorData(", start)

live_function = source[start:end]

harness = r'''
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <time.h>
#include <unistd.h>
#include <fcntl.h>
#include <sys/stat.h>
#include <dirent.h>

static int passed;
static int failed;
static int writeMode;
static int writeCalls;

static ssize_t simulated_write(int fd,
                               const void *buf,
                               size_t length)
{
    writeCalls++;

    if (writeMode == 1 && length > 3)
        length = 3;

    if (writeMode == 2 && writeCalls == 1) {
        errno = EINTR;
        return -1;
    }

    if (writeMode == 3) {
        errno = EIO;
        return -1;
    }

    if (writeMode == 4)
        return 0;

    return write(fd, buf, length);
}

#define write simulated_write
'''

tests = r'''
#undef write

static void check(const char *name, int condition)
{
    printf("[%s] %s\n",
           condition ? "PASS" : "FAIL", name);

    if (condition)
        passed++;
    else
        failed++;
}

static int file_equals(const char *path,
                       const char *expected)
{
    char buf[1024];
    FILE *fp = fopen(path, "rb");

    if (!fp)
        return 0;

    size_t length = fread(buf, 1, sizeof(buf), fp);
    int error = ferror(fp);
    fclose(fp);

    return !error &&
           length == strlen(expected) &&
           memcmp(buf, expected, length) == 0;
}

static int count_temporary_files(void)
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
    const time_t timestamp = 1704067200;
    char date[11];
    char timeBuf[32];
    char small[4];
    char sample[] = "water height: 10.48\"\n";
    char expected[1024];
    char longRecord[201];
    char oversized[241];
    struct stat st;

    setenv("TZ", "UTC", 1);
    tzset();

    check("Date formatting",
          FormatDate(timestamp, date, sizeof(date)) &&
          strcmp(date, "2024-01-01") == 0);

    check("Timestamp formatting",
          FormatTime(timestamp, timeBuf, sizeof(timeBuf)) &&
          strcmp(timeBuf, "2024-01-01 00:00:00") == 0);

    check("Undersized date buffer rejected",
          FormatDate(timestamp, small, sizeof(small)) == NULL);

    check("Undersized timestamp buffer rejected",
          FormatTime(timestamp, small, sizeof(small)) == NULL);

    check("NULL timestamp buffer rejected",
          FormatTime(timestamp, NULL, 32) == NULL);

    check("Zero timestamp capacity rejected",
          FormatTime(timestamp, timeBuf, 0) == NULL);

    check("Create historical log",
          SaveSample(timestamp, sample, strlen(sample),
                     ".", "sample.txt") > 0);

    check("Daily directory created",
          stat("2024-01-01", &st) == 0 &&
          S_ISDIR(st.st_mode));

    check("Exact historical record",
          file_equals("2024-01-01/sample.txt",
                      "2024-01-01 00:00:00 water height: 10.48\"\n"));

    check("Append second historical sample",
          SaveSample(timestamp, sample, strlen(sample),
                     "./", "sample.txt") > 0);

    check("Historical records preserved",
          file_equals("2024-01-01/sample.txt",
                      "2024-01-01 00:00:00 water height: 10.48\"\n"
                      "2024-01-01 00:00:00 water height: 10.48\"\n"));

    memset(longRecord, 'x', 199);
    longRecord[199] = '\n';
    longRecord[200] = '\0';

    snprintf(expected, sizeof(expected),
             "2024-01-01 00:00:00 %s", longRecord);

    check("Long historical record accepted",
          SaveSample(timestamp, longRecord, strlen(longRecord),
                     ".", "long.txt") == 220);

    check("Long historical record not truncated",
          file_equals("2024-01-01/long.txt", expected));

    check("Zero record length rejected",
          SaveSample(timestamp, sample, 0,
                     ".", "invalid.txt") < 0);

    check("Embedded terminator rejected",
          SaveSample(timestamp, sample, sizeof(sample),
                     ".", "invalid.txt") < 0);

    check("NULL historical record rejected",
          SaveSample(timestamp, NULL, 10,
                     ".", "invalid.txt") < 0);

    memset(oversized, 'x', 240);
    oversized[240] = '\0';

    check("Oversized historical record rejected",
          SaveSample(timestamp, oversized, strlen(oversized),
                     ".", "invalid.txt") < 0);

    check("Rejected records create no log",
          access("2024-01-01/invalid.txt", F_OK) != 0);

    check("Missing base directory rejected",
          SaveSample(timestamp, sample, strlen(sample),
                     "missing/base", "sample.txt") < 0);

    check("Create live statistics file",
          replace_live_file("live.txt", "first\n", 6) == 0 &&
          file_equals("live.txt", "first\n"));

    check("Live file permissions",
          stat("live.txt", &st) == 0 &&
          (st.st_mode & 0777) == 0644);

    int oldfd = open("live.txt", O_RDONLY);

    check("Replace live statistics file",
          replace_live_file("live.txt", "second\n", 7) == 0 &&
          file_equals("live.txt", "second\n"));

    char oldRecord[16] = {0};
    ssize_t oldLength = -1;

    if (oldfd >= 0) {
        oldLength = read(oldfd, oldRecord, sizeof(oldRecord));
        close(oldfd);
    }

    check("Existing reader retains original complete record",
          oldLength == 6 &&
          memcmp(oldRecord, "first\n", 6) == 0);

    writeMode = 1;
    writeCalls = 0;

    check("Partial writes completed",
          replace_live_file("live.txt", "partial write\n", 14) == 0 &&
          file_equals("live.txt", "partial write\n") &&
          writeCalls > 1);

    writeMode = 2;
    writeCalls = 0;

    check("Interrupted write retried",
          replace_live_file("live.txt", "retry\n", 6) == 0 &&
          file_equals("live.txt", "retry\n") &&
          writeCalls == 2);

    writeMode = 3;
    writeCalls = 0;

    check("Write failure reported",
          replace_live_file("live.txt", "failure\n", 8) < 0);

    check("Write failure preserves previous live file",
          file_equals("live.txt", "retry\n"));

    writeMode = 4;

    check("Zero-byte write rejected",
          replace_live_file("live.txt", "failure\n", 8) < 0 &&
          file_equals("live.txt", "retry\n"));

    writeMode = 0;

    if (mkdir("destination", 0755) != 0)
        return EXIT_FAILURE;

    check("Rename failure reported",
          replace_live_file("destination", "failure\n", 8) < 0);

    check("Rename failure preserves destination directory",
          stat("destination", &st) == 0 &&
          S_ISDIR(st.st_mode));

    check("Missing live directory rejected",
          replace_live_file("missing/live.txt", "data\n", 5) < 0);

    check("Temporary files cleaned up",
          count_temporary_files() == 0);

    check("Timestamped live update",
          writeToTempFile(sample, "timestamped.txt") == 0);

    FILE *fp = fopen("timestamped.txt", "r");
    char actual[256] = {0};
    int readOK = 0;

    if (fp) {
        readOK = fgets(actual, sizeof(actual), fp) != NULL;
        fclose(fp);
    }

    check("Timestamped live record format preserved",
          readOK && strlen(actual) == 20 + strlen(sample) &&
          actual[4] == '-' && actual[7] == '-' &&
          actual[10] == ' ' && actual[19] == ' ' &&
          strcmp(actual + 20, sample) == 0);

    check("Oversized live update rejected",
          writeToTempFile(oversized, "timestamped.txt") < 0);

    check("Rejected live update preserves previous contents",
          readOK && file_equals("timestamped.txt", actual));

    printf("\nResults: %d passed, %d failed\n",
           passed, failed);

    return failed ? EXIT_FAILURE : EXIT_SUCCESS;
}
'''

with tempfile.TemporaryDirectory() as directory:
    directory = Path(directory)
    testSource = directory / "test_logging.c"
    executable = directory / "test_logging"

    testSource.write_text(
        harness + functions + live_function + tests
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
        timeout=10
    )
