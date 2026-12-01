from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1]
source = (root / "ardupi.c").read_text()

start = source.index("static int format_sump_record(")
end = source.index("\n}", start) + 2

function = source[start:end]

harness = r'''
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <inttypes.h>
#include <string.h>
#include <locale.h>

static int passed;
static int failed;

static void check(const char *name, int condition)
{
    printf("[%s] %s\n",
           condition ? "PASS" : "FAIL", name);

    if (condition)
        passed++;
    else
        failed++;
}
''' + function + r'''

static void check_record(const char *name,
                         double height,
                         uint64_t runtime,
                         uint64_t cycles,
                         const char *expected)
{
    char buf[128];

    int length = format_sump_record(
        buf, sizeof(buf), height, runtime, cycles);

    check(name,
          length == (int)strlen(expected) &&
          strcmp(buf, expected) == 0);
}

static void check_runtime(const char *name,
                          uint64_t runtime,
                          const char *seconds)
{
    char expected[128];

    snprintf(expected, sizeof(expected),
             "water height: 10.55\" sump run time: "
             "%ss sump cycles: 180303\n",
             seconds);

    check_record(name, 10.55, runtime,
                 180303, expected);
}

int main(void)
{
    setlocale(LC_ALL, "C");

    check_record(
        "Exact existing production record",
        10.55, UINT64_C(1180740909), 180303,
        "water height: 10.55\" sump run time: "
        "1180740.91s sump cycles: 180303\n");

    check_record(
        "Zero lifetime counters",
        0.0, 0, 0,
        "water height: 0.00\" sump run time: "
        "0.00s sump cycles: 0\n");

    check_runtime("Zero milliseconds", 0, "0.00");
    check_runtime("One millisecond", 1, "0.00");
    check_runtime("Below rounding boundary", 4, "0.00");
    check_runtime("Exact rounding boundary", 5, "0.01");
    check_runtime("Nine milliseconds", 9, "0.01");
    check_runtime("Ten milliseconds", 10, "0.01");
    check_runtime("Leading fractional zero", 90, "0.09");
    check_runtime("One tenth of a second", 100, "0.10");
    check_runtime("Half second", 500, "0.50");
    check_runtime("Below second rollover", 994, "0.99");
    check_runtime("Second rollover boundary", 995, "1.00");
    check_runtime("999 milliseconds", 999, "1.00");
    check_runtime("Exact second", 1000, "1.00");
    check_runtime("Multiple-second rollover", 5995, "6.00");

    check_runtime(
        "Maximum 32-bit runtime",
        UINT32_MAX, "4294967.30");

    check_runtime(
        "Beyond 32-bit runtime",
        UINT64_C(4294967296), "4294967.30");

    check_runtime(
        "Beyond exact double integer precision",
        UINT64_C(9007199254740995),
        "9007199254741.00");

    check_runtime(
        "Maximum 64-bit runtime",
        UINT64_MAX,
        "18446744073709551.62");

    check_record(
        "Cycle count beyond 32-bit boundary",
        10.55, 1000, UINT64_C(4294967296),
        "water height: 10.55\" sump run time: "
        "1.00s sump cycles: 4294967296\n");

    check_record(
        "Both counters at maximum 64-bit values",
        10.55, UINT64_MAX, UINT64_MAX,
        "water height: 10.55\" sump run time: "
        "18446744073709551.62s sump cycles: "
        "18446744073709551615\n");

    check_record(
        "Negative water height format preserved",
        -1.25, 1000, 1,
        "water height: -1.25\" sump run time: "
        "1.00s sump cycles: 1\n");

    check_record(
        "Maximum normal water height",
        34.0, 1000, 1,
        "water height: 34.00\" sump run time: "
        "1.00s sump cycles: 1\n");

    char buf[128];

    int length = format_sump_record(
        buf, sizeof(buf), 10.55,
        UINT64_MAX, UINT64_MAX);

    check("Maximum record fits existing buffer",
          length > 0 &&
          (size_t)length < sizeof(buf));

    check("Returned length excludes terminator",
          length == (int)strlen(buf));

    check("Record ends with newline",
          length > 0 && buf[length - 1] == '\n');

    if (length <= 0)
        return EXIT_FAILURE;

    check("Exact buffer capacity accepted",
          format_sump_record(
              buf, (size_t)length + 1, 10.55,
              UINT64_MAX, UINT64_MAX) == length);

    check("One-byte-short buffer rejected",
          format_sump_record(
              buf, (size_t)length, 10.55,
              UINT64_MAX, UINT64_MAX) < 0 &&
          buf[0] == '\0');

    check("One-byte buffer rejected",
          format_sump_record(
              buf, 1, 10.55, 1000, 1) < 0 &&
          buf[0] == '\0');

    buf[0] = 'X';

    check("Zero capacity rejected without writing",
          format_sump_record(
              buf, 0, 10.55, 1000, 1) < 0 &&
          buf[0] == 'X');

    check("NULL output buffer rejected",
          format_sump_record(
              NULL, 128, 10.55, 1000, 1) < 0);

    printf("\nResults: %d passed, %d failed\n",
           passed, failed);

    return failed ? EXIT_FAILURE : EXIT_SUCCESS;
}
'''

with tempfile.TemporaryDirectory() as directory:
    directory = Path(directory)
    test_source = directory / "format_test.c"
    executable = directory / "format_test"

    test_source.write_text(harness)

    subprocess.run([
        "gcc",
        "-std=gnu11",
        "-Wall",
        "-Wextra",
        "-Werror",
        "-O2",
        "-fsanitize=undefined",
        "-fno-sanitize-recover=undefined",
        str(test_source),
        "-o", str(executable),
        "-latomic"
    ], check=True)

    subprocess.run(
        [str(executable)],
        check=True,
        timeout=10
    )
