#!/usr/bin/env python3

from pathlib import Path
import subprocess
import tempfile

source = (
    Path(__file__).resolve().parent.parent / "ardupi.c"
).read_text()

start = source.index("static uint16_t decode_u16_be(")
end = source.index("\nstatic int accumulate_sump_event(", start)

functions = source[start:end]

harness = r'''
#include <stdint.h>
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
    unsigned char raw[4];
    char buf[4];

    /* Exhaustively test every possible 16-bit value. */
    int unsignedOK = 1;
    int signedOK = 1;

    for (uint32_t value = 0; value <= UINT16_MAX; value++) {
        raw[0] = (uint8_t)(value >> 8);
        raw[1] = (uint8_t)value;

        memcpy(buf, raw, 2);

        int32_t expectedSigned =
            value <= INT16_MAX ?
            (int32_t)value : (int32_t)value - 65536;

        if (decode_u16_be(buf) != value)
            unsignedOK = 0;

        if (decode_i16_be(buf) != expectedSigned)
            signedOK = 0;
    }

    check("All 65,536 unsigned 16-bit values", unsignedOK);
    check("All 65,536 signed 16-bit values", signedOK);

    static const struct {
        const char *name;
        unsigned char bytes[4];
        uint32_t expected;
    } cases[] = {
        {"Zero",              {0x00,0x00,0x00,0x00}, 0},
        {"One",               {0x00,0x00,0x00,0x01}, 1},
        {"Byte order",        {0x12,0x34,0x56,0x78}, 0x12345678},
        {"Maximum 16-bit",    {0x00,0x00,0xFF,0xFF}, 65535},
        {"Signed 32-bit max", {0x7F,0xFF,0xFF,0xFF}, 0x7FFFFFFF},
        {"High bit set",      {0x80,0x00,0x00,0x00}, 0x80000000},
        {"High bytes set",    {0xFF,0x80,0xAA,0x55}, 0xFF80AA55},
        {"Maximum 32-bit",    {0xFF,0xFF,0xFF,0xFF}, UINT32_MAX},
        {"Pump duration 5000 ms",
                              {0x00,0x00,0x13,0x88}, 5000}
    };

    for (size_t i = 0; i < sizeof(cases)/sizeof(cases[0]); i++) {
        memcpy(buf, cases[i].bytes, 4);
        check(cases[i].name,
              decode_u32_be(buf) == cases[i].expected);
    }

    raw[0] = 0x09;
    raw[1] = 0x30;
    memcpy(buf, raw, 2);

    check("Distance 23.52 inches",
          decode_u16_be(buf) == 2352);

    raw[0] = 0x18;
    raw[1] = 0x74;
    memcpy(buf, raw, 2);

    check("Temperature 62.60 F",
          decode_i16_be(buf) == 6260);

    raw[0] = 0xFC;
    raw[1] = 0x18;
    memcpy(buf, raw, 2);

    check("Temperature -10.00 F",
          decode_i16_be(buf) == -1000);

    printf("\nResults: %d passed, %d failed\n",
           passed, failed);

    return failed ? EXIT_FAILURE : EXIT_SUCCESS;
}
'''

with tempfile.TemporaryDirectory() as directory:
    directory = Path(directory)
    testSource = directory / "test_protocol_decode.c"
    executable = directory / "test_protocol_decode"

    testSource.write_text(harness + functions + tests)

    for flag in ("-funsigned-char", "-fsigned-char"):
        print("\n========== DECODE TEST " + flag + " ==========",
              flush=True)

        subprocess.run([
            "gcc",
            "-std=gnu11",
            "-Wall",
            "-Wextra",
            "-Werror",
            "-O2",
            "-fsanitize=undefined",
            "-fno-sanitize-recover=undefined",
            flag,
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
