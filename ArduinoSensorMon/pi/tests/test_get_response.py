#!/usr/bin/env python3

from pathlib import Path
import subprocess
import tempfile

# Extract the actual application function.
source = (
    Path(__file__).resolve().parent.parent / "ardupi.c"
).read_text()

start = source.index(
    "int getResponse(char *buf, int bufSize) {"
)
end = source.index("\nint SendCmd(", start)

function = source[start:end]

harness = r'''
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define START_BYTE 0xBD

int arduinoI2Cfd = -1;

static unsigned char packet[512];
static int packetSize;
static int packetOffset;
static int failOffset;
static int passed;
static int failed;

/* Simulated I2C transport. No hardware access. */
int getArduinoI2Cdata(char *buf, int size, const int fd)
{
    (void)fd;

    if (packetOffset == failOffset)
        return -1;

    int available = packetSize - packetOffset;

    if (available < size)
        size = available;

    memcpy(buf, packet + packetOffset, size);
    packetOffset += size;

    return size;
}
'''

tests = r'''
static void loadPacket(int size)
{
    unsigned char checksum;

    packet[0] = START_BYTE;
    packet[1] = 0xA5;
    packet[2] = size;

    checksum = packet[0] ^ packet[1] ^ packet[2];

    for (int i = 0; i < size; i++) {
        packet[i + 3] = (unsigned char)(0x80 + i);
        checksum ^= packet[i + 3];
    }

    packet[size + 3] = checksum;

    packetSize = size + 4;
    packetOffset = 0;
    failOffset = -1;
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
    char buf[32];

    loadPacket(5);
    check("Valid distance-sized packet",
          getResponse(buf, sizeof(buf)) == 5 &&
          memcmp(buf, packet + 3, 5) == 0);

    loadPacket(7);
    check("Valid current/temp-sized packet",
          getResponse(buf, sizeof(buf)) == 7);

    loadPacket(32);
    check("Maximum buffer-sized packet",
          getResponse(buf, sizeof(buf)) == 32);

    loadPacket(5);
    packet[0] = 0x00;
    check("Invalid start byte",
          getResponse(buf, sizeof(buf)) < 0);

    loadPacket(33);
    check("Oversized payload",
          getResponse(buf, sizeof(buf)) < 0);

    loadPacket(255);
    check("Maximum invalid payload length",
          getResponse(buf, sizeof(buf)) < 0);

    loadPacket(0);
    check("Empty payload",
          getResponse(buf, sizeof(buf)) < 0);

    loadPacket(5);
    packet[packetSize - 1] ^= 0x01;
    check("Invalid checksum",
          getResponse(buf, sizeof(buf)) < 0);

    loadPacket(5);
    packetSize = 0;
    check("Missing start byte",
          getResponse(buf, sizeof(buf)) < 0);

    loadPacket(5);
    packetSize = 1;
    check("Missing sequence byte",
          getResponse(buf, sizeof(buf)) < 0);

    loadPacket(5);
    packetSize = 2;
    check("Missing length byte",
          getResponse(buf, sizeof(buf)) < 0);

    loadPacket(5);
    packetSize = 5;
    check("Incomplete payload",
          getResponse(buf, sizeof(buf)) < 0);

    loadPacket(5);
    packetSize--;
    check("Missing checksum",
          getResponse(buf, sizeof(buf)) < 0);

    loadPacket(5);
    failOffset = 0;
    check("I2C start read failure",
          getResponse(buf, sizeof(buf)) < 0);

    loadPacket(5);
    failOffset = 3;
    check("I2C payload read failure",
          getResponse(buf, sizeof(buf)) < 0);

    loadPacket(5);
    check("NULL response buffer",
          getResponse(NULL, sizeof(buf)) < 0);

    loadPacket(5);
    check("Zero buffer capacity",
          getResponse(buf, 0) < 0);

    loadPacket(5);
    check("Negative buffer capacity",
          getResponse(buf, -1) < 0);

    printf("\nResults: %d passed, %d failed\n",
           passed, failed);

    return failed ? EXIT_FAILURE : EXIT_SUCCESS;
}
'''

with tempfile.TemporaryDirectory() as directory:
    directory = Path(directory)
    testSource = directory / "test_get_response.c"
    executable = directory / "test_get_response"

    testSource.write_text(harness + function + tests)

    # Test both compiler char signedness configurations.
    for flag in ("-funsigned-char", "-fsigned-char"):
        print("\n========== TEST " + flag + " ==========",
              flush=True)

        subprocess.run([
            "gcc",
            "-std=gnu11",
            "-Wall",
            "-Wextra",
            "-Werror",
            "-O2",
            flag,
            str(testSource),
            "-o",
            str(executable)
        ], check=True)

        subprocess.run([str(executable)], check=True)
