#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <limits.h>
#include <pthread.h>

#include "requests.h"

/*
 * Synchronization failures are unrecoverable because
 * queue consistency can no longer be guaranteed.
 */
static void check_pthread(int rc, const char *operation)
{
    if (rc != 0) {
        fprintf(stderr, "%s: %s\n",
                operation, strerror(rc));
        exit(EXIT_FAILURE);
    }
}

void initRequestList(
    struct request_list *list,
    void (*handler)(struct request *))
{
    list->requests = NULL;
    list->last_request = NULL;
    list->num_requests = 0;
    list->handler = handler;

    check_pthread(
        pthread_mutex_init(&list->request_mutex, NULL),
        "pthread_mutex_init"
    );

    check_pthread(
        pthread_cond_init(&list->got_request, NULL),
        "pthread_cond_init"
    );
}

/*
 * Internal helper. Caller must hold request_mutex.
 */
static struct request *dequeue_locked(
    struct request_list *list)
{
    struct request *request = list->requests;

    if (request == NULL)
        return NULL;

    list->requests = request->next;

    if (list->requests == NULL)
        list->last_request = NULL;

    list->num_requests--;
    request->next = NULL;

    return request;
}

static void enqueue_request(
    struct request_list *list,
    int request_num,
    int unique)
{
    struct request *request;

    check_pthread(
        pthread_mutex_lock(&list->request_mutex),
        "pthread_mutex_lock"
    );

    if (unique) {
        for (request = list->requests;
             request != NULL;
             request = request->next) {

            if (request->number == request_num) {
                check_pthread(
                    pthread_mutex_unlock(
                        &list->request_mutex),
                    "pthread_mutex_unlock"
                );

                return;
            }
        }
    }

    if (list->num_requests == INT_MAX) {
        fprintf(stderr, "Request queue count overflow\n");
        exit(EXIT_FAILURE);
    }

    request = malloc(sizeof(*request));

    if (request == NULL) {
        fprintf(stderr, "Request allocation failed\n");
        exit(EXIT_FAILURE);
    }

    request->number = request_num;
    request->next = NULL;

    if (list->last_request == NULL)
        list->requests = request;
    else
        list->last_request->next = request;

    list->last_request = request;
    list->num_requests++;

    check_pthread(
        pthread_cond_signal(&list->got_request),
        "pthread_cond_signal"
    );

    check_pthread(
        pthread_mutex_unlock(&list->request_mutex),
        "pthread_mutex_unlock"
    );
}

void add_request(
    struct request_list *list,
    int request_num)
{
    enqueue_request(list, request_num, 0);
}

void add_unique_request(
    struct request_list *list,
    int request_num)
{
    enqueue_request(list, request_num, 1);
}

struct request *get_request(
    struct request_list *list)
{
    struct request *request;

    check_pthread(
        pthread_mutex_lock(&list->request_mutex),
        "pthread_mutex_lock"
    );

    request = dequeue_locked(list);

    check_pthread(
        pthread_mutex_unlock(&list->request_mutex),
        "pthread_mutex_unlock"
    );

    return request;
}

void *handle_requests_loop(void *data)
{
    struct request_list *list = data;

    for (;;) {
        struct request *request;

        check_pthread(
            pthread_mutex_lock(&list->request_mutex),
            "pthread_mutex_lock"
        );

        /*
         * Recheck the predicate after every wakeup,
         * including spurious wakeups.
         */
        while (list->requests == NULL) {
            check_pthread(
                pthread_cond_wait(
                    &list->got_request,
                    &list->request_mutex),
                "pthread_cond_wait"
            );
        }

        request = dequeue_locked(list);

        /*
         * Release the queue mutex before executing
         * potentially slow sensor and filesystem work.
         */
        check_pthread(
            pthread_mutex_unlock(&list->request_mutex),
            "pthread_mutex_unlock"
        );

        if (list->handler != NULL)
            list->handler(request);

        free(request);
    }

    return NULL;
}
