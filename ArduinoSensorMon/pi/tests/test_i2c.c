#define main acquisition_main
#include "ardupi.c"
#undef main

#include <assert.h>

static unsigned char stream[256];
static size_t stream_size;
static size_t stream_pos;

int __wrap_digitalRead(int pin)
{
    (void)pin;
    return 1;
}

int __wrap_wiringPiI2CRead(int fd)
{
    (void)fd;

    if (stream_pos >= stream_size) {
        errno = EIO;
        return -1;
    }

    return stream[stream_pos++];
}

static void load_frame(
    const unsigned char *payload,
    size_t length
)
{
    assert(length <= 250);

    stream_pos = 0;
    stream[0] = START_BYTE;
    stream[1] = 42;
    stream[2] = (unsigned char)length;

    unsigned char checksum =
        stream[0] ^ stream[1] ^ stream[2];

    for (size_t i = 0; i < length; i++) {
        stream[i + 3] = payload[i];
        checksum ^= payload[i];
    }

    stream[length + 3] = checksum;
    stream_size = length + 4;
}

int main(void)
{
    unsigned char payload[] = {
        1, 2, 3, 4, 5, 6, 7
    };

    char response[32];

    load_frame(payload, sizeof(payload));

    assert(getResponse(response, sizeof(response)) == 7);
    assert(memcmp(response, payload, 7) == 0);

    puts("PASS: Valid response");

    load_frame(payload, sizeof(payload));
    stream[0] ^= 1;

    assert(getResponse(response, sizeof(response)) < 0);

    puts("PASS: Invalid start byte");

    load_frame(payload, sizeof(payload));
    stream[stream_size - 1] ^= 1;

    assert(getResponse(response, sizeof(response)) < 0);

    puts("PASS: Invalid checksum");

    load_frame(payload, 0);

    assert(getResponse(response, sizeof(response)) < 0);

    puts("PASS: Zero-length payload");

    load_frame(payload, sizeof(payload));

    assert(getResponse(response, 4) < 0);

    puts("PASS: Oversized payload");

    for (size_t n = 0; n < sizeof(payload) + 4; n++) {
        load_frame(payload, sizeof(payload));
        stream_size = n;

        assert(getResponse(response, sizeof(response)) < 0);
    }

    puts("PASS: Truncated response at every byte boundary");

    load_frame(payload, sizeof(payload));

    assert(getResponse(response, sizeof(response)) == 7);

    puts("PASS: Valid response after previous errors");

    puts("ALL I2C PARSER TESTS PASSED");

    return 0;
}
