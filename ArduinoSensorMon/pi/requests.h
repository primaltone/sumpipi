#ifndef REQUESTS_H
#define REQUESTS_H

#include <pthread.h>

struct request {
    int number;
    struct request *next;
};

struct request_list {
    struct request *requests;
    struct request *last_request;
    int num_requests;

    pthread_mutex_t request_mutex;
    pthread_cond_t got_request;

    void (*handler)(struct request *);
};

void initRequestList(
    struct request_list *list,
    void (*handler)(struct request *)
);

/* Always enqueue a request. */
void add_request(
    struct request_list *list,
    int request_num
);

/* Enqueue only if the same request is not already pending. */
void add_unique_request(
    struct request_list *list,
    int request_num
);

/* Remove a pending request. Caller owns the returned allocation. */
struct request *get_request(
    struct request_list *list
);

/* Run a single consumer for this queue. */
void *handle_requests_loop(void *data);

#endif
