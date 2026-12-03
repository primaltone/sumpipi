#define main acquisition_main
#include "ardupi.c"
#undef main

#include <assert.h>

int main(int argc, char **argv)
{
    assert(argc == 2);

    char *root = argv[1];
    char date[11];
    char stamp[32];
    char path[512];
    char expected[256];
    char actual[256];

    time_t now = time(NULL);

    assert(FormatDate(now, date, sizeof(date)));
    assert(FormatTime(now, stamp, sizeof(stamp)));

    char sample[] =
        "water height: 9.30\" sump run time: "
        "1180799.58s sump cycles: 180312\n";

    int rc = SaveSample(
        now, sample, strlen(sample),
        root, "test_water.txt"
    );

    assert(rc > 0);

    snprintf(path, sizeof(path),
             "%s/%s/test_water.txt", root, date);

    snprintf(expected, sizeof(expected),
             "%s %s", stamp, sample);

    FILE *fp = fopen(path, "r");
    assert(fp);
    assert(fgets(actual, sizeof(actual), fp));
    assert(strcmp(actual, expected) == 0);
    assert(fgetc(fp) == EOF);
    fclose(fp);

    puts("PASS: Historical record format");

    assert(SaveSample(
        now, sample, strlen(sample),
        root, "test_water.txt"
    ) > 0);

    fp = fopen(path, "r");
    assert(fp);
    assert(fgets(actual, sizeof(actual), fp));
    assert(strcmp(actual, expected) == 0);
    assert(fgets(actual, sizeof(actual), fp));
    assert(strcmp(actual, expected) == 0);
    assert(fgetc(fp) == EOF);
    fclose(fp);

    puts("PASS: Append without overwriting");

    assert(SaveSample(
        now, sample, 0, root, "invalid.txt"
    ) < 0);

    assert(SaveSample(
        now, sample, strlen(sample) - 1,
        root, "invalid.txt"
    ) < 0);

    assert(SaveSample(
        now, sample, strlen(sample),
        NULL, "invalid.txt"
    ) < 0);

    puts("PASS: Invalid sample arguments");

    char long_path[600];
    memset(long_path, 'x', sizeof(long_path) - 1);
    long_path[sizeof(long_path) - 1] = '\0';

    assert(SaveSample(
        now, sample, strlen(sample),
        long_path, "invalid.txt"
    ) < 0);

    puts("PASS: Oversized path rejected");

    logFolder = root;

    sumpRunCycles = 180312;
    sumpRunTime_ms = 1180799580UL;

    UpdateSumpStats();

    sumpRunCycles = 0;
    sumpRunTime_ms = 0;

    setupSumpData();

    assert(sumpRunCycles == 180312);
    assert(sumpRunTime_ms == 1180799580UL);

    puts("PASS: Pump statistics round trip");

    assert(sumpStatsPath(path, sizeof(path)) == 0);

    fp = fopen(path, "r");
    assert(fp);

    assert(fgets(actual, sizeof(actual), fp));
    assert(strcmp(actual, "sump_cycle:\t180312\n") == 0);

    assert(fgets(actual, sizeof(actual), fp));
    assert(strcmp(actual,
                  "sump_run_time:\t1180799580\n") == 0);

    fclose(fp);

    puts("PASS: Pump statistics file compatibility");

    struct request_list list;

    initRequestList(&list, NULL);

    assert(list.num_requests == 0);

    add_request(&list, 10,
                &list.request_mutex, &list.got_request);

    add_request(&list, 20,
                &list.request_mutex, &list.got_request);

    assert(list.num_requests == 2);

    struct request *req;

    req = get_request(&list, &list.request_mutex);
    assert(req && req->number == 10);
    free(req);

    req = get_request(&list, &list.request_mutex);
    assert(req && req->number == 20);
    free(req);

    assert(list.num_requests == 0);
    assert(get_request(&list, &list.request_mutex) == NULL);

    assert(pthread_cond_destroy(&list.got_request) == 0);
    assert(pthread_mutex_destroy(&list.request_mutex) == 0);

    puts("PASS: Request queue FIFO and empty state");

    puts("ALL FUNCTIONAL TESTS PASSED");

    return 0;
}
