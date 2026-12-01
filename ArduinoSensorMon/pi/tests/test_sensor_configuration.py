from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parent.parent
source = (root / "ardupi.c").read_text()

def extract(signature):
    start = source.index(signature)
    end = source.index("\n}", start) + 2
    return source[start:end]

functions = "\n\n".join([
    extract("int EnableSensor("),
    extract("int setupAlarmThreshold(char"),
    extract("int setupAlarmThresholds(void)\n{"),
    extract("int initSensors(void)"),
])

harness = r'''
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <unistd.h>

#define SENSOR 0x01
#define ENABLE_TIMER 0x03
#define SET_ALARM_THRESHOLD 0x06
#define CURRENTPROBE 0x01
#define DISTSENSOR1 0x02

static int passed;
static int failed;
static int calls;
static int fail_call;
static int delays;
static unsigned int delay_values[8];

struct command {
    uint8_t command;
    uint8_t subcommand;
    uint8_t sensor;
    uint8_t payload[8];
    int length;
};

static struct command commands[8];

static void check(int condition, const char *name)
{
    printf("[%s] %s\n",
           condition ? "PASS" : "FAIL", name);

    if (condition)
        passed++;
    else
        failed++;
}

static void reset_mock(void)
{
    calls = 0;
    fail_call = 0;
    delays = 0;
    memset(commands, 0, sizeof(commands));
    memset(delay_values, 0, sizeof(delay_values));
}

static int SendCmd(const char command,
                   const char subcommand,
                   const char type,
                   const char *dataBuf,
                   int dataSize)
{
    if (calls >= 8 || dataSize < 0 || dataSize > 8)
        abort();

    struct command *c = &commands[calls++];

    c->command = (uint8_t)command;
    c->subcommand = (uint8_t)subcommand;
    c->sensor = (uint8_t)type;
    c->length = dataSize;

    if (dataSize)
        memcpy(c->payload, dataBuf, dataSize);

    if (calls == fail_call)
        return -1;

    return dataSize + 7;
}

static int mock_usleep(unsigned int duration)
{
    if (delays >= 8)
        abort();

    delay_values[delays++] = duration;
    return 0;
}

#define usleep mock_usleep
''' + functions + r'''
#undef usleep

static int matches(int index, int subcommand,
                   int sensor, const uint8_t *payload,
                   int length)
{
    if (index >= calls)
        return 0;

    struct command *c = &commands[index];

    return c->command == SENSOR &&
           c->subcommand == subcommand &&
           c->sensor == sensor &&
           c->length == length &&
           memcmp(c->payload, payload, length) == 0;
}

int main(void)
{
    const uint8_t distance[] = {0x02, 0xC6};
    const uint8_t current[] = {0x00, 0xC8};
    const uint8_t thresholds[] = {
        0x00, 0x64, 0x03, 0xE8
    };
    const uint8_t zero[] = {0x00, 0x00};
    const uint8_t maximum[] = {0xFF, 0xFF};
    const uint8_t full_range[] = {
        0x00, 0x00, 0xFF, 0xFF
    };

    reset_mock();

    check(EnableSensor(DISTSENSOR1, 710) == 9,
          "Distance timer transmission succeeds");

    check(matches(0, ENABLE_TIMER, DISTSENSOR1,
                  distance, 2),
          "Exact 710 ms distance timer payload");

    check(EnableSensor(CURRENTPROBE, 200) == 9,
          "Current timer transmission succeeds");

    check(matches(1, ENABLE_TIMER, CURRENTPROBE,
                  current, 2),
          "Exact 200 ms current timer payload");

    reset_mock();

    check(EnableSensor(DISTSENSOR1, 0) == 9 &&
          matches(0, ENABLE_TIMER, DISTSENSOR1,
                  zero, 2),
          "Minimum timer encoding");

    check(EnableSensor(DISTSENSOR1, 65535) == 9 &&
          matches(1, ENABLE_TIMER, DISTSENSOR1,
                  maximum, 2),
          "Maximum timer encoding");

    reset_mock();

    check(EnableSensor(DISTSENSOR1, -1) < 0,
          "Negative timer rejected");

    check(EnableSensor(DISTSENSOR1, 65536) < 0,
          "Oversized timer rejected");

    check(EnableSensor(-1, 200) < 0,
          "Negative sensor ID rejected");

    check(EnableSensor(256, 200) < 0,
          "Oversized sensor ID rejected");

    check(calls == 0,
          "Invalid timers perform no transmission");

    reset_mock();

    check(EnableSensor(255, 200) == 9 &&
          matches(0, ENABLE_TIMER, 255,
                  current, 2),
          "Maximum sensor ID preserved");

    reset_mock();

    fail_call = 1;

    check(EnableSensor(DISTSENSOR1, 710) < 0,
          "Timer transmission failure propagated");

    reset_mock();

    check(setupAlarmThresholds() == 11,
          "Default threshold configuration succeeds");

    check(matches(0, SET_ALARM_THRESHOLD,
                  CURRENTPROBE, thresholds, 4),
          "Exact 100/1000 mA threshold payload");

    check(calls == 1,
          "Distance alarm remains disabled");

    reset_mock();

    check(setupAlarmThreshold(
              CURRENTPROBE, 0, 65535) == 11 &&
          matches(0, SET_ALARM_THRESHOLD,
                  CURRENTPROBE, full_range, 4),
          "Full 16-bit threshold range");

    check(setupAlarmThreshold(
              CURRENTPROBE, 100, 100) == 11,
          "Equal thresholds accepted");

    reset_mock();

    check(setupAlarmThreshold(
              CURRENTPROBE, 1000, 100) < 0,
          "Reversed thresholds rejected");

    check(setupAlarmThreshold(
              CURRENTPROBE, 65536, 65536) < 0,
          "Oversized low threshold rejected");

    check(setupAlarmThreshold(
              CURRENTPROBE, 0, 65536) < 0,
          "Oversized high threshold rejected");

    check(calls == 0,
          "Invalid thresholds perform no transmission");

    reset_mock();

    fail_call = 1;

    check(setupAlarmThresholds() < 0,
          "Threshold transmission failure propagated");

    reset_mock();

    check(initSensors() == 0,
          "Complete sensor initialization succeeds");

    check(calls == 3,
          "Exactly three configuration commands");

    check(matches(0, SET_ALARM_THRESHOLD,
                  CURRENTPROBE, thresholds, 4),
          "Initialization first configures thresholds");

    check(matches(1, ENABLE_TIMER,
                  DISTSENSOR1, distance, 2),
          "Initialization next enables distance");

    check(matches(2, ENABLE_TIMER,
                  CURRENTPROBE, current, 2),
          "Initialization finally enables current");

    check(delays == 2 &&
          delay_values[0] == 250000 &&
          delay_values[1] == 250000,
          "Original initialization delays preserved");

    reset_mock();

    fail_call = 1;

    check(initSensors() < 0,
          "Threshold failure aborts initialization");

    check(calls == 1 && delays == 0,
          "No subsequent commands after threshold failure");

    reset_mock();

    fail_call = 2;

    check(initSensors() < 0,
          "Distance timer failure aborts initialization");

    check(calls == 2 && delays == 0,
          "No current configuration after distance failure");

    reset_mock();

    fail_call = 3;

    check(initSensors() < 0,
          "Current timer failure aborts initialization");

    check(calls == 3 && delays == 1 &&
          delay_values[0] == 250000,
          "No final delay after current timer failure");

    printf("\nResults: %d passed, %d failed\n",
           passed, failed);

    return failed ? EXIT_FAILURE : EXIT_SUCCESS;
}
'''

with tempfile.TemporaryDirectory() as directory:
    directory = Path(directory)
    test_source = directory / "sensor_test.c"
    executable = directory / "sensor_test"

    test_source.write_text(harness)

    for char_mode in ("-funsigned-char", "-fsigned-char"):
        print("\n========== SENSOR CONFIGURATION TEST "
              + char_mode + " ==========", flush=True)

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
