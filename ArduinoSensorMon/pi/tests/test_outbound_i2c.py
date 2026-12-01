from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1]
source = (root / "ardupi.c").read_text()

def extract(signature, offset=0):
    start = source.index(signature, offset)
    end = source.index("\n}", start) + 2
    return source[start:end]

write_block = extract("int i2cWriteBlock(")
checksum = extract("char xor_cs(")
send_cmd = extract(
    "int SendCmd(",
    source.index("int getResponse(char *buf, int bufSize) {")
)

harness = r'''
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <errno.h>
#include <limits.h>

#define START_BYTE 0xBD
#define printI2C(...) do {} while (0)

static uint8_t sequenceID;
static int arduinoI2Cfd = 42;

static uint8_t captured[512];
static int captured_count;
static int write_calls;
static int fail_at = -1;
static int last_fd;
static int passed;
static int failed;

static void check(int condition, const char *name)
{
    if (condition) {
        printf("[PASS] %s\n", name);
        passed++;
    } else {
        printf("[FAIL] %s\n", name);
        failed++;
    }
}

static void reset_mock(void)
{
    memset(captured, 0, sizeof(captured));
    captured_count = 0;
    write_calls = 0;
    fail_at = -1;
    last_fd = -1;
}

static int wiringPiI2CWrite(int fd, int value)
{
    last_fd = fd;

    if (write_calls++ == fail_at) {
        errno = EIO;
        return -1;
    }

    if (value < 0 || value > UINT8_MAX ||
        captured_count >= (int)sizeof(captured)) {
        fprintf(stderr, "Invalid mock I2C write\n");
        exit(EXIT_FAILURE);
    }

    captured[captured_count++] = (uint8_t)value;
    return 0;
}
'''

harness += "\n" + write_block + "\n"
harness += checksum + "\n"
harness += send_cmd + "\n"

harness += r'''
static int checksum_valid(void)
{
    uint8_t cs = 0;

    for (int i = 0; i < captured_count; i++)
        cs ^= captured[i];

    return captured_count > 0 && cs == 0;
}

int main(void)
{
    char bytes[] = {
        (char)0x00, (char)0x7F,
        (char)0x80, (char)0xFF
    };

    char payload[253];
    int rc;

    for (size_t i = 0; i < sizeof(payload); i++)
        payload[i] = (char)i;

    /* Low-level transmission tests. */

    reset_mock();
    rc = i2cWriteBlock(bytes, sizeof(bytes), 17);

    check(rc == 4, "Complete block returns byte count");
    check(last_fd == 17, "Supplied descriptor preserved");
    check(captured_count == 4 &&
          memcmp(captured, bytes, 4) == 0,
          "All byte values transmitted unchanged");

    reset_mock();
    check(i2cWriteBlock(NULL, 0, 17) == 0 &&
          write_calls == 0,
          "Empty block accepted without writes");

    reset_mock();
    check(i2cWriteBlock(NULL, 1, 17) < 0 &&
          write_calls == 0 && errno == EINVAL,
          "NULL nonempty block rejected");

    reset_mock();
    check(i2cWriteBlock(bytes, -1, 17) < 0 &&
          write_calls == 0 && errno == EINVAL,
          "Negative block length rejected");

    reset_mock();
    check(i2cWriteBlock(bytes, 4, -1) < 0 &&
          write_calls == 0 && errno == EINVAL,
          "Invalid descriptor rejected");

    reset_mock();
    fail_at = 0;
    check(i2cWriteBlock(bytes, 4, 17) < 0 &&
          write_calls == 1 && captured_count == 0,
          "First-byte failure propagated");

    reset_mock();
    fail_at = 2;
    check(i2cWriteBlock(bytes, 4, 17) < 0 &&
          write_calls == 3 && captured_count == 2,
          "Mid-block failure stops transmission");

    reset_mock();
    fail_at = 3;
    check(i2cWriteBlock(bytes, 4, 17) < 0 &&
          write_calls == 4 && captured_count == 3,
          "Final-byte failure propagated");

    /* Checksum tests. */

    check((uint8_t)xor_cs(bytes, 4) == 0,
          "Checksum across high-bit byte values");

    check((uint8_t)xor_cs(bytes, 0) == 0,
          "Empty checksum");

    /* Standard command packet tests. */

    reset_mock();
    sequenceID = 0;

    rc = SendCmd(1, 1, 2, NULL, 0);

    const uint8_t expected_read[] = {
        0xBD, 0x00, 0x03, 0x01,
        0x01, 0x02, 0xBC
    };

    check(rc == 7, "Read command packet length");
    check(captured_count == 7 &&
          memcmp(captured, expected_read, 7) == 0,
          "Exact read command wire format");
    check(checksum_valid(), "Read command checksum");
    check(last_fd == arduinoI2Cfd,
          "Command uses Arduino descriptor");
    check(sequenceID == 1,
          "Sequence advances after command");

    reset_mock();
    char timer[] = {0x02, (char)0xC6};

    rc = SendCmd(1, 3, 2, timer, 2);

    check(rc == 9 && captured_count == 9,
          "Enable sensor packet length");
    check(captured[0] == 0xBD &&
          captured[1] == 1 &&
          captured[2] == 5 &&
          captured[3] == 1 &&
          captured[4] == 3 &&
          captured[5] == 2 &&
          captured[6] == 0x02 &&
          captured[7] == 0xC6,
          "710 ms timer command wire format");
    check(checksum_valid(), "Timer command checksum");

    reset_mock();
    char thresholds[] = {
        0x00, 0x64, 0x03, (char)0xE8
    };

    rc = SendCmd(1, 6, 1, thresholds, 4);

    check(rc == 11 && captured_count == 11,
          "Threshold command packet length");
    check(captured[2] == 7 &&
          captured[3] == 1 &&
          captured[4] == 6 &&
          captured[5] == 1 &&
          memcmp(captured + 6, thresholds, 4) == 0,
          "100/1000 mA threshold wire format");
    check(checksum_valid(), "Threshold command checksum");

    reset_mock();
    sequenceID = 255;

    rc = SendCmd(1, 1, 2, NULL, 0);

    check(rc == 7 && captured[1] == 255 &&
          sequenceID == 0,
          "Sequence rolls over from 255 to zero");

    reset_mock();
    rc = SendCmd(1, 1, 2, NULL, 0);

    check(rc == 7 && captured[1] == 0 &&
          sequenceID == 1,
          "Sequence continues after rollover");

    reset_mock();
    rc = SendCmd(1, 3, 2, payload, 252);

    check(rc == 259 && captured_count == 259,
          "Maximum framing-size packet");
    check(captured[2] == 255,
          "Maximum payload length encoded correctly");
    check(memcmp(captured + 6, payload, 252) == 0,
          "Maximum payload preserved");
    check(checksum_valid(),
          "Maximum packet checksum");

    /* Invalid payloads must not consume sequence IDs. */

    reset_mock();
    sequenceID = 19;

    check(SendCmd(1, 3, 2, payload, 253) < 0 &&
          write_calls == 0 && sequenceID == 19,
          "Oversized payload rejected");

    check(SendCmd(1, 3, 2, payload, -1) < 0 &&
          write_calls == 0 && sequenceID == 19,
          "Negative payload rejected");

    check(SendCmd(1, 3, 2, NULL, 2) < 0 &&
          write_calls == 0 && sequenceID == 19,
          "Missing payload rejected");

    check(SendCmd(1, 3, 2, payload, INT_MAX) < 0 &&
          write_calls == 0 && sequenceID == 19,
          "Extreme payload length rejected");

    reset_mock();
    rc = SendCmd(1, 1, 2, payload, 0);

    check(rc == 7 && captured_count == 7,
          "Non-NULL zero-length payload accepted");

    /* Command-level failure propagation. */

    reset_mock();
    fail_at = 0;

    check(SendCmd(1, 1, 2, NULL, 0) < 0 &&
          write_calls == 1,
          "Command first-byte failure propagated");

    reset_mock();
    fail_at = 3;

    check(SendCmd(1, 1, 2, NULL, 0) < 0 &&
          write_calls == 4 && captured_count == 3,
          "Command partial transmission rejected");

    reset_mock();
    fail_at = 6;

    check(SendCmd(1, 1, 2, NULL, 0) < 0 &&
          captured_count == 6,
          "Command checksum write failure propagated");

    reset_mock();
    check(SendCmd(1, 1, 2, NULL, 0) == 7 &&
          checksum_valid(),
          "Subsequent command construction remains valid");

    printf("\nResults: %d passed, %d failed\n",
           passed, failed);

    return failed ? EXIT_FAILURE : EXIT_SUCCESS;
}
'''

with tempfile.TemporaryDirectory() as directory:
    directory = Path(directory)
    test_source = directory / "outbound_test.c"
    executable = directory / "outbound_test"

    test_source.write_text(harness)

    for char_mode in ("-funsigned-char", "-fsigned-char"):
        print(f"\n========== OUTBOUND TEST {char_mode} ==========",
              flush=True)

        subprocess.run([
            "gcc",
            "-std=gnu11",
            "-Wall",
            "-Wextra",
            "-Werror",
            "-O2",
            char_mode,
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
