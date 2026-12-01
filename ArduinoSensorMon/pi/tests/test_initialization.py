#!/usr/bin/env python3

from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parent.parent
source = (root / "ardupi.c").read_text()

def extract(signature):
    start = source.index(signature)
    end = source.index("\n}", start) + 2
    return source[start:end]

parser_start = source.index("struct app_options {")
parser_end = source.index("\nint main(", parser_start)

harness = r'''
#define _GNU_SOURCE

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <unistd.h>
#include <fcntl.h>
#include <sys/stat.h>
#include <signal.h>
#include <time.h>
#include <pthread.h>

#define VERSION 1.0

static int passed;
static int failed;

static int reset_result = 32;
static int reset_fd;
static int reset_length;
static int reset_zero;
static int reset_calls;
static int sleep_calls;

static int i2cWriteBlock(char *buf, int length, int fd)
{
    reset_calls++;
    reset_fd = fd;
    reset_length = length;
    reset_zero = 1;

    for (int i = 0; i < length; i++)
        if (buf[i] != 0)
            reset_zero = 0;

    return reset_result;
}

static unsigned int mock_sleep(unsigned int seconds)
{
    sleep_calls += seconds;
    return 0;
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

static void err_abort(int status, char *message)
{
    fprintf(stderr, "%s\n", message);
    exit(status);
}

static void errno_abort(char *message)
{
    perror(message);
    exit(EXIT_FAILURE);
}

static int timer_failure;
static int timer_deleted;
static clockid_t timer_clock;
static struct sigevent timer_event;
static struct itimerspec timer_spec;

static int mock_timer_create(clockid_t clock,
                             struct sigevent *event,
                             timer_t *id)
{
    timer_clock = clock;
    timer_event = *event;

    if (timer_failure == 1) {
        errno = EAGAIN;
        return -1;
    }

    *id = (timer_t)0;
    return 0;
}

static int mock_timer_settime(
    timer_t id, int flags,
    const struct itimerspec *spec,
    struct itimerspec *old)
{
    (void)id;
    (void)flags;
    (void)old;

    timer_spec = *spec;

    if (timer_failure == 2) {
        errno = EINVAL;
        return -1;
    }

    return 0;
}

static int mock_timer_delete(timer_t id)
{
    (void)id;
    timer_deleted++;
    fprintf(stderr, "MOCK_TIMER_DELETED\n");
    return 0;
}

static void callback(union sigval arg)
{
    (void)arg;
}
'''

harness += "\n" + source[parser_start:parser_end]
harness += "\n" + extract("int setupLogDir(")

harness += "\n#define sleep mock_sleep\n"
harness += extract("int arduinoReset(")
harness += "\n#undef sleep\n"

harness += r'''
#define timer_create mock_timer_create
#define timer_settime mock_timer_settime
#define timer_delete mock_timer_delete
'''

harness += "\n" + extract("void create_timer(")

harness += r'''
#undef timer_create
#undef timer_settime
#undef timer_delete

#define PARSE(...) \
    parse_arguments( \
        sizeof((char *[]){ "ardupi", __VA_ARGS__ }) \
            / sizeof(char *), \
        (char *[]){ "ardupi", __VA_ARGS__ }, \
        &options)

static void test_arguments(void)
{
    struct app_options options;

    check("Missing arguments rejected",
          parse_arguments(1,
              (char *[]){ "ardupi" }, &options)
              == PARSE_ERROR);

    check("Required log directory accepted",
          PARSE("-l", "/tmp/logs") == PARSE_OK &&
          strcmp(options.log_directory,
                 "/tmp/logs") == 0);

    check("Verbose enabled by default",
          options.verbose == 1);

    check("Email optional",
          options.email_to == NULL &&
          options.email_from == NULL);

    check("Production argument format accepted",
          PARSE("-l", "/home/pi/logs/",
                "-t", "recipient@example.com",
                "-f", "sender@example.com")
              == PARSE_OK);

    check("Email addresses preserved",
          strcmp(options.email_to,
                 "recipient@example.com") == 0 &&
          strcmp(options.email_from,
                 "sender@example.com") == 0);

    check("Reordered arguments accepted",
          PARSE("-f", "sender@example.com",
                "-t", "recipient@example.com",
                "-l", "/tmp/logs") == PARSE_OK);

    check("Quiet mode",
          PARSE("-l", "/tmp/logs", "-q")
              == PARSE_OK &&
          options.verbose == 0);

    check("Explicit verbose mode",
          PARSE("-l", "/tmp/logs", "-v")
              == PARSE_OK &&
          options.verbose == 1);

    check("Last verbosity option wins",
          PARSE("-l", "/tmp/logs", "-q", "-v")
              == PARSE_OK &&
          options.verbose == 1);

    check("Short help", PARSE("-h") == PARSE_HELP);
    check("Long help", PARSE("--help") == PARSE_HELP);
    check("Legacy help", PARSE("-?") == PARSE_HELP);
    check("Slash help", PARSE("/?") == PARSE_HELP);

    check("Missing log directory value",
          PARSE("-l") == PARSE_ERROR);

    check("Missing recipient value",
          PARSE("-l", "/tmp/logs", "-t")
              == PARSE_ERROR);

    check("Missing sender value",
          PARSE("-l", "/tmp/logs", "-f")
              == PARSE_ERROR);

    check("Empty directory value",
          PARSE("-l", "") == PARSE_ERROR);

    check("Option cannot serve as missing value",
          PARSE("-l", "-v") == PARSE_ERROR);

    check("Recipient without sender rejected",
          PARSE("-l", "/tmp/logs",
                "-t", "recipient@example.com")
              == PARSE_ERROR);

    check("Sender without recipient rejected",
          PARSE("-l", "/tmp/logs",
                "-f", "sender@example.com")
              == PARSE_ERROR);

    check("Unknown option rejected",
          PARSE("-x") == PARSE_ERROR);

    check("Positional argument rejected",
          PARSE("unexpected") == PARSE_ERROR);

    check("Duplicate directory rejected",
          PARSE("-l", "/tmp/a", "-l", "/tmp/b")
              == PARSE_ERROR);

    check("Duplicate recipient rejected",
          PARSE("-l", "/tmp/logs",
                "-t", "a", "-t", "b", "-f", "c")
              == PARSE_ERROR);

    check("Duplicate sender rejected",
          PARSE("-l", "/tmp/logs",
                "-t", "a", "-f", "b", "-f", "c")
              == PARSE_ERROR);

    check("Email newline rejected",
          PARSE("-l", "/tmp/logs",
                "-t", "a\nb", "-f", "c")
              == PARSE_ERROR);

    check("Email carriage return rejected",
          PARSE("-l", "/tmp/logs",
                "-t", "a", "-f", "b\rc")
              == PARSE_ERROR);

    check("Directory containing spaces accepted",
          PARSE("-l", "/tmp/my logs")
              == PARSE_OK);
}

static void test_directories(void)
{
    struct stat st;

    check("NULL directory rejected",
          setupLogDir(NULL) == -1 &&
          errno == EINVAL);

    check("Empty directory rejected",
          setupLogDir("") == -1 &&
          errno == EINVAL);

    check("Missing directory created",
          setupLogDir("new-logs") == 0);

    check("Created path is a directory",
          stat("new-logs", &st) == 0 &&
          S_ISDIR(st.st_mode));

    check("Existing directory accepted",
          setupLogDir("new-logs") == 0);

    FILE *file = fopen("regular-file", "w");

    if (!file)
        exit(EXIT_FAILURE);

    fclose(file);

    check("Regular file rejected",
          setupLogDir("regular-file") == -1 &&
          errno == ENOTDIR);

    check("Missing parent rejected",
          setupLogDir("missing/child") == -1);

    if (symlink("new-logs", "linked-logs") != 0)
        exit(EXIT_FAILURE);

    check("Symlink to valid directory accepted",
          setupLogDir("linked-logs") == 0);

    if (symlink("regular-file", "linked-file") != 0)
        exit(EXIT_FAILURE);

    check("Symlink to regular file rejected",
          setupLogDir("linked-file") == -1 &&
          errno == ENOTDIR);
}

static void test_reset(void)
{
    check("Invalid reset descriptor rejected",
          arduinoReset(-1) == -1 &&
          errno == EBADF);

    check("Invalid descriptor performs no write",
          reset_calls == 0);

    check("Successful Arduino reset",
          arduinoReset(42) == 0);

    check("Supplied descriptor used",
          reset_fd == 42);

    check("Reset transmits exactly 32 bytes",
          reset_length == 32);

    check("Reset transmits only zero bytes",
          reset_zero == 1);

    check("Successful reset waits one second",
          sleep_calls == 1);

    reset_result = 31;

    check("Partial reset write rejected",
          arduinoReset(42) == -1);

    reset_result = -1;

    check("Failed reset write rejected",
          arduinoReset(42) == -1);

    reset_result = 0;

    check("Zero-byte reset write rejected",
          arduinoReset(42) == -1);

    check("Failed resets do not sleep",
          sleep_calls == 1);
}

static void test_timers(void)
{
    create_timer(5, callback);

    check("Timer uses monotonic clock",
          timer_clock == CLOCK_MONOTONIC);

    check("Timer uses thread notification",
          timer_event.sigev_notify == SIGEV_THREAD);

    check("Timer callback preserved",
          timer_event.sigev_notify_function == callback);

    check("No dangling timer identifier pointer",
          timer_event.sigev_value.sival_ptr == NULL);

    check("Default thread attributes",
          timer_event.sigev_notify_attributes == NULL);

    check("Initial expiration interval correct",
          timer_spec.it_value.tv_sec == 5 &&
          timer_spec.it_value.tv_nsec == 0);

    check("Recurring interval correct",
          timer_spec.it_interval.tv_sec == 5 &&
          timer_spec.it_interval.tv_nsec == 0);

    check("Successful timer not deleted",
          timer_deleted == 0);

    create_timer(1, callback);

    check("One-second distance timer supported",
          timer_spec.it_value.tv_sec == 1 &&
          timer_spec.it_interval.tv_sec == 1);
}
'''

# Mock the external dependencies of the actual main().
# No WiringPi library is linked into this test.

harness += r'''
#include "requests.h"

#define ARDUINO_I2C_READY 0
#define ARDUINO_INT_PIO 7
#define INPUT 0
#define INT_EDGE_RISING 1
#define GET_EVENT 2
#define INIT 6
#define DISTANCE_INTERVAL 1
#define TEMP_HUMIDITY_INTERVAL 60
#define TEMP_HUMIDITY_SCHEDULER_INTERVAL 1

static char *logFolder;
static char *emailAddressTo;
static char *emailAddressFrom;
static int verbose;
static int arduinoI2Cfd;
static struct request_list reqList;

static int startup_failure;
static int startup_stage;
static int queued_requests[2];
static int queued_count;
static int startup_timer_count;
static int startup_email_count;

static void setupSumpData(void)
{
    startup_stage = 1;
}

static int wiringPiSetup(void)
{
    startup_stage = 2;
    return startup_failure == 1 ? -1 : 0;
}

static int wiringPiI2CSetup(int address)
{
    startup_stage = 3;

    if (address != 0x04)
        exit(EXIT_FAILURE);

    return startup_failure == 2 ? -1 : 42;
}

static void pinMode(int pin, int mode)
{
    if (pin != ARDUINO_I2C_READY || mode != INPUT)
        exit(EXIT_FAILURE);

    startup_stage = 4;
}

static void handle_event(struct request *request)
{
    (void)request;
}

static void arduinoInterrupt(void)
{
}

static void mock_initRequestList(
    struct request_list *list,
    void (*handler)(struct request *))
{
    if (list != &reqList || handler != handle_event)
        exit(EXIT_FAILURE);

    startup_stage = 5;
}

void *handle_requests_loop(void *data)
{
    return data;
}

static int mock_pthread_create(
    pthread_t *thread,
    const pthread_attr_t *attr,
    void *(*handler)(void *),
    void *data)
{
    *thread = pthread_self();
    (void)attr;

    if (handler != handle_requests_loop ||
        data != &reqList)
        exit(EXIT_FAILURE);

    startup_stage = 6;

    return startup_failure == 4 ? EAGAIN : 0;
}

static int wiringPiISR(int pin, int edge,
                       void (*handler)(void))
{
    if (pin != ARDUINO_INT_PIO ||
        edge != INT_EDGE_RISING ||
        handler != arduinoInterrupt)
        exit(EXIT_FAILURE);

    startup_stage = 7;

    return startup_failure == 5 ? -1 : 0;
}

static void mock_add_request(
    struct request_list *list, int request)
{
    if (list != &reqList || queued_count >= 2)
        exit(EXIT_FAILURE);

    queued_requests[queued_count++] = request;
}

static void distance_thread(union sigval arg)
{
    (void)arg;
}

static void temp_humidity_thread(union sigval arg)
{
    (void)arg;
}

static void mock_create_timer(
    unsigned interval,
    void (*handler)(union sigval))
{
    if (startup_timer_count == 0 &&
        (interval != 1 || handler != distance_thread))
        exit(EXIT_FAILURE);

    if (startup_timer_count == 1 &&
        (interval != 1 || handler != temp_humidity_thread))
        exit(EXIT_FAILURE);

    startup_timer_count++;
}

static int sendmail(const char *to, const char *from,
                    const char *subject,
                    const char *message)
{
    if (!to || !from || !subject || !message)
        exit(EXIT_FAILURE);

    startup_email_count++;
    return 0;
}

static int mock_pthread_join(pthread_t thread, void **result)
{
    (void)thread;
    (void)result;

    startup_stage = 8;

    return startup_failure == 6 ? EINVAL : 0;
}

static int mock_close(int fd)
{
    if (fd != 42)
        exit(EXIT_FAILURE);

    return 0;
}

#define main application_main
#define initRequestList mock_initRequestList
#define pthread_create mock_pthread_create
#define pthread_join mock_pthread_join
#define add_request mock_add_request
#define create_timer mock_create_timer
#define close mock_close
'''

harness += "\n" + extract("int main(")

harness += r'''
#undef main
#undef initRequestList
#undef pthread_create
#undef pthread_join
#undef add_request
#undef create_timer
#undef close

static int run_startup(int failure)
{
    startup_failure = failure;
    startup_stage = 0;
    queued_count = 0;
    startup_timer_count = 0;
    startup_email_count = 0;

    reset_result = failure == 3 ? -1 : 32;

    return application_main(3,
        (char *[]){ "ardupi", "-l", "new-logs", NULL });
}

static void test_startup(void)
{
    startup_stage = 0;

    check("Help exits without hardware initialization",
          application_main(2,
              (char *[]){ "ardupi", "--help", NULL })
              == EXIT_SUCCESS &&
          startup_stage == 0);

    check("Invalid arguments exit before hardware access",
          application_main(1,
              (char *[]){ "ardupi", NULL })
              == EXIT_FAILURE &&
          startup_stage == 0);

    check("Invalid directory exits before hardware access",
          application_main(3,
              (char *[]){ "ardupi", "-l",
                          "regular-file", NULL })
              == EXIT_FAILURE &&
          startup_stage == 0);

    check("GPIO failure prevents I2C initialization",
          run_startup(1) == EXIT_FAILURE &&
          startup_stage == 2);

    check("I2C failure prevents Arduino reset",
          run_startup(2) == EXIT_FAILURE &&
          startup_stage == 3);

    check("Reset failure prevents worker initialization",
          run_startup(3) == EXIT_FAILURE &&
          startup_stage == 4);

    check("Worker creation failure prevents ISR registration",
          run_startup(4) == EXIT_FAILURE &&
          startup_stage == 6);

    check("ISR failure prevents initial requests and timers",
          run_startup(5) == EXIT_FAILURE &&
          startup_stage == 7 &&
          queued_count == 0 &&
          startup_timer_count == 0);

    check("Worker join failure propagates",
          run_startup(6) == EXIT_FAILURE &&
          startup_stage == 8);

    check("Unexpected worker termination propagates",
          run_startup(0) == EXIT_FAILURE &&
          startup_stage == 8);

    check("Initial request ordering preserved",
          queued_count == 2 &&
          queued_requests[0] == GET_EVENT &&
          queued_requests[1] == INIT);

    check("Only distance and environment scheduler timers started",
          startup_timer_count == 2);

    check("Optional email does not invoke sendmail",
          startup_email_count == 0);
}

int main(int argc, char *argv[])
{
    setvbuf(stdout, NULL, _IONBF, 0);

    if (argc == 2) {
        if (strcmp(argv[1], "zero-timer") == 0)
            create_timer(0, callback);

        else if (strcmp(argv[1], "null-callback") == 0)
            create_timer(1, NULL);

        else if (strcmp(argv[1], "create-failure") == 0) {
            timer_failure = 1;
            create_timer(1, callback);
        }

        else if (strcmp(argv[1], "settime-failure") == 0) {
            timer_failure = 2;
            create_timer(1, callback);
        }

        return EXIT_SUCCESS;
    }

    test_arguments();
    test_directories();
    test_reset();
    test_timers();
    test_startup();

    printf("\nResults: %d passed, %d failed\n",
           passed, failed);

    return failed ? EXIT_FAILURE : EXIT_SUCCESS;
}
'''

with tempfile.TemporaryDirectory() as directory:
    directory = Path(directory)
    test_source = directory / "test_initialization.c"
    executable = directory / "test_initialization"

    test_source.write_text(harness)

    subprocess.run([
        "gcc",
        "-std=gnu11",
        "-Wall",
        "-Wextra",
        "-Werror",
        "-O2",
        "-pthread",
        "-fsanitize=undefined",
        "-fno-sanitize-recover=undefined",
        "-I", str(root),
        str(test_source),
        "-o", str(executable),
        "-latomic"
    ], check=True)

    subprocess.run(
        [str(executable)],
        cwd=directory,
        check=True,
        timeout=20
    )

    failure_cases = [
        ("zero-timer", "Invalid timer configuration"),
        ("null-callback", "Invalid timer configuration"),
        ("create-failure", "Create timer"),
        ("settime-failure", "Set timer")
    ]

    for case, expected in failure_cases:
        result = subprocess.run(
            [str(executable), case],
            cwd=directory,
            capture_output=True,
            text=True,
            timeout=5
        )

        assert result.returncode == 1, result
        assert expected in result.stderr, result.stderr

        if case == "settime-failure":
            assert "MOCK_TIMER_DELETED" in result.stderr

        print(f"[PASS] {case}")

    print("Timer failure tests: 4 passed, 0 failed")
