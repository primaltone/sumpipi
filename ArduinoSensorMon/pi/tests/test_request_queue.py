#!/usr/bin/env python3

from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parent.parent

harness = r'''
#include <stdio.h>
#include <stdlib.h>
#include <pthread.h>
#include <unistd.h>
#include "requests.h"

#define DISTANCE 3
#define TEMPERATURE 4
#define CURRENT 5
#define EVENT 2
#define INIT 6

#define PRODUCERS 4
#define REQUESTS_PER_PRODUCER 1000

static int passed;
static int failed;

static struct request_list queue;

static pthread_mutex_t test_mutex =
    PTHREAD_MUTEX_INITIALIZER;

static pthread_cond_t test_cond =
    PTHREAD_COND_INITIALIZER;

static int handler_entered;
static int release_handler;
static int handled_count;
static int handled[16];

static void check(const char *name, int condition)
{
    printf("[%s] %s\n",
           condition ? "PASS" : "FAIL", name);

    if (condition)
        passed++;
    else
        failed++;
}

static void require_pthread(int rc)
{
    if (rc != 0) {
        fprintf(stderr, "Test pthread failure: %d\n", rc);
        exit(EXIT_FAILURE);
    }
}

static int pop_number(struct request_list *list)
{
    struct request *request = get_request(list);

    if (request == NULL)
        return -1;

    int number = request->number;

    free(request);

    return number;
}

static int queue_count(struct request_list *list)
{
    int count;

    require_pthread(
        pthread_mutex_lock(&list->request_mutex));

    count = list->num_requests;

    require_pthread(
        pthread_mutex_unlock(&list->request_mutex));

    return count;
}

static void destroy_queue(struct request_list *list)
{
    struct request *request;

    while ((request = get_request(list)) != NULL)
        free(request);

    require_pthread(
        pthread_cond_destroy(&list->got_request));

    require_pthread(
        pthread_mutex_destroy(&list->request_mutex));
}

static void test_basic_queue(void)
{
    struct request_list list;

    initRequestList(&list, NULL);

    check("Queue initializes empty",
          list.requests == NULL &&
          list.last_request == NULL &&
          list.num_requests == 0);

    check("Empty dequeue returns NULL",
          get_request(&list) == NULL);

    add_request(&list, DISTANCE);
    add_request(&list, TEMPERATURE);
    add_request(&list, EVENT);

    check("Three requests queued",
          queue_count(&list) == 3);

    check("FIFO ordering",
          pop_number(&list) == DISTANCE &&
          pop_number(&list) == TEMPERATURE &&
          pop_number(&list) == EVENT);

    check("Queue head and tail reset after draining",
          list.requests == NULL &&
          list.last_request == NULL &&
          list.num_requests == 0);

    add_request(&list, INIT);

    check("Queue reusable after draining",
          pop_number(&list) == INIT &&
          queue_count(&list) == 0);

    add_request(&list, EVENT);

    struct request *request = get_request(&list);

    check("Dequeued request detached from list",
          request != NULL &&
          request->next == NULL);

    free(request);

    destroy_queue(&list);
}

static void test_coalescing(void)
{
    struct request_list list;

    initRequestList(&list, NULL);

    for (int i = 0; i < 10000; i++)
        add_unique_request(&list, DISTANCE);

    check("Repeated distance requests coalesced",
          queue_count(&list) == 1);

    for (int i = 0; i < 10000; i++) {
        add_unique_request(&list, TEMPERATURE);
        add_unique_request(&list, CURRENT);
    }

    check("Periodic queue bounded to three types",
          queue_count(&list) == 3);

    add_request(&list, EVENT);
    add_request(&list, EVENT);
    add_request(&list, INIT);
    add_request(&list, INIT);

    check("Interrupt and initialization duplicates retained",
          queue_count(&list) == 7);

    check("Coalescing preserves FIFO ordering",
          pop_number(&list) == DISTANCE &&
          pop_number(&list) == TEMPERATURE &&
          pop_number(&list) == CURRENT &&
          pop_number(&list) == EVENT &&
          pop_number(&list) == EVENT &&
          pop_number(&list) == INIT &&
          pop_number(&list) == INIT);

    add_unique_request(&list, DISTANCE);

    check("Periodic request accepted again after dequeue",
          queue_count(&list) == 1 &&
          pop_number(&list) == DISTANCE);

    destroy_queue(&list);
}

struct producer_args {
    struct request_list *list;
    int id;
    int unique;
};

static void *producer(void *data)
{
    struct producer_args *args = data;

    for (int i = 0; i < REQUESTS_PER_PRODUCER; i++) {
        if (args->unique) {
            add_unique_request(args->list, DISTANCE);
            add_unique_request(args->list, TEMPERATURE);
            add_unique_request(args->list, CURRENT);
        } else {
            add_request(
                args->list,
                args->id * REQUESTS_PER_PRODUCER + i);
        }
    }

    return NULL;
}

static void run_producers(struct request_list *list,
                          int unique)
{
    pthread_t threads[PRODUCERS];
    struct producer_args args[PRODUCERS];

    for (int i = 0; i < PRODUCERS; i++) {
        args[i].list = list;
        args[i].id = i;
        args[i].unique = unique;

        require_pthread(
            pthread_create(&threads[i], NULL,
                           producer, &args[i]));
    }

    for (int i = 0; i < PRODUCERS; i++)
        require_pthread(
            pthread_join(threads[i], NULL));
}

static void test_concurrent_producers(void)
{
    struct request_list list;

    initRequestList(&list, NULL);

    run_producers(&list, 0);

    check("Concurrent producers preserve all requests",
          queue_count(&list) ==
          PRODUCERS * REQUESTS_PER_PRODUCER);

    int seen[PRODUCERS * REQUESTS_PER_PRODUCER] = {0};
    int last[PRODUCERS];

    for (int i = 0; i < PRODUCERS; i++)
        last[i] = -1;

    int valid = 1;
    int ordered = 1;
    int count = 0;
    int number;

    while ((number = pop_number(&list)) != -1) {
        if (number < 0 ||
            number >= PRODUCERS * REQUESTS_PER_PRODUCER) {
            valid = 0;
            continue;
        }

        if (seen[number]++)
            valid = 0;

        int id = number / REQUESTS_PER_PRODUCER;
        int sequence = number % REQUESTS_PER_PRODUCER;

        if (sequence != last[id] + 1)
            ordered = 0;

        last[id] = sequence;
        count++;
    }

    check("No duplicate or corrupted concurrent requests",
          valid &&
          count == PRODUCERS * REQUESTS_PER_PRODUCER);

    check("FIFO ordering preserved within each producer",
          ordered);

    run_producers(&list, 1);

    check("Concurrent periodic coalescing remains bounded",
          queue_count(&list) == 3);

    destroy_queue(&list);
}

static void simulated_handler(struct request *request)
{
    require_pthread(
        pthread_mutex_lock(&test_mutex));

    if (handled_count == 0) {
        handler_entered = 1;

        require_pthread(
            pthread_cond_broadcast(&test_cond));

        while (!release_handler)
            require_pthread(
                pthread_cond_wait(
                    &test_cond, &test_mutex));
    }

    if (handled_count >= 16)
        exit(EXIT_FAILURE);

    handled[handled_count++] = request->number;

    require_pthread(
        pthread_cond_broadcast(&test_cond));

    require_pthread(
        pthread_mutex_unlock(&test_mutex));
}

static void test_live_worker(void)
{
    pthread_t worker;

    initRequestList(&queue, simulated_handler);

    require_pthread(
        pthread_create(&worker, NULL,
                       handle_requests_loop, &queue));

    add_unique_request(&queue, DISTANCE);

    require_pthread(
        pthread_mutex_lock(&test_mutex));

    while (!handler_entered)
        require_pthread(
            pthread_cond_wait(
                &test_cond, &test_mutex));

    require_pthread(
        pthread_mutex_unlock(&test_mutex));

    check("Worker receives queued request",
          handler_entered == 1);

    int rc = pthread_mutex_trylock(&queue.request_mutex);

    check("Queue mutex released during handler execution",
          rc == 0);

    if (rc != 0)
        exit(EXIT_FAILURE);

    require_pthread(
        pthread_mutex_unlock(&queue.request_mutex));

    add_unique_request(&queue, DISTANCE);
    add_unique_request(&queue, DISTANCE);
    add_unique_request(&queue, TEMPERATURE);
    add_request(&queue, EVENT);
    add_request(&queue, EVENT);

    check("Producers enqueue while handler is blocked",
          queue_count(&queue) == 4);

    require_pthread(
        pthread_mutex_lock(&test_mutex));

    check("Worker has not completed blocked transaction",
          handled_count == 0);

    release_handler = 1;

    require_pthread(
        pthread_cond_broadcast(&test_cond));

    while (handled_count < 5)
        require_pthread(
            pthread_cond_wait(
                &test_cond, &test_mutex));

    check("Worker processes pending requests in FIFO order",
          handled[0] == DISTANCE &&
          handled[1] == DISTANCE &&
          handled[2] == TEMPERATURE &&
          handled[3] == EVENT &&
          handled[4] == EVENT);

    require_pthread(
        pthread_mutex_unlock(&test_mutex));

    check("Worker drains all pending requests",
          queue_count(&queue) == 0);

    add_request(&queue, INIT);

    require_pthread(
        pthread_mutex_lock(&test_mutex));

    while (handled_count < 6)
        require_pthread(
            pthread_cond_wait(
                &test_cond, &test_mutex));

    check("Worker processes new request after draining",
          handled[5] == INIT);

    require_pthread(
        pthread_mutex_unlock(&test_mutex));

    /*
     * The production worker intentionally runs forever.
     * This standalone test process exits after testing it.
     * Do not cancel the worker or destroy its active queue.
     */
}

int main(void)
{
    setvbuf(stdout, NULL, _IONBF, 0);

    test_basic_queue();
    test_coalescing();
    test_concurrent_producers();
    test_live_worker();

    printf("\nResults: %d passed, %d failed\n",
           passed, failed);

    return failed ? EXIT_FAILURE : EXIT_SUCCESS;
}
'''

with tempfile.TemporaryDirectory() as directory:
    directory = Path(directory)

    test_source = directory / "test_request_queue.c"
    executable = directory / "test_request_queue"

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
        str(root / "requests.c"),
        "-o", str(executable),
        "-latomic"
    ], check=True)

    subprocess.run(
        [str(executable)],
        check=True,
        timeout=20
    )
