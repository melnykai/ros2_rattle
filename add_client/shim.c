// A thin C shim over rcl for a ROS 2 service client: example_interfaces/srv/
// AddTwoInts on the service name "add_two_ints". Every ROS struct stays on the
// C side behind one opaque handle, and every shim function takes or returns
// only plain scalars. The handle owns a context, node, client, wait set, and
// one reusable request and response.
//
// The call is synchronous: ros_add_client_call sends a request and blocks for
// the matching response. The Rattle program (add_client/src/main.rt) chooses
// the operands and prints the results.

#include <stddef.h>
#include <stdlib.h>
#include <time.h>

#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rcl/graph.h>  // rcl_service_server_is_available
#include <example_interfaces/srv/add_two_ints.h>

struct add_client {
    rcl_allocator_t allocator;
    rcl_context_t context;
    rcl_node_t node;
    rcl_client_t client;
    rcl_wait_set_t wait_set;
    example_interfaces__srv__AddTwoInts_Request request;
    example_interfaces__srv__AddTwoInts_Response response;
    int64_t last_sum;
};

void *ros_add_client_create(void) {
    struct add_client *self = calloc(1, sizeof *self);
    if (self == NULL) {
        return NULL;
    }
    self->allocator = rcl_get_default_allocator();

    rcl_init_options_t init_options = rcl_get_zero_initialized_init_options();
    if (rcl_init_options_init(&init_options, self->allocator) != RCL_RET_OK) {
        goto free_self;
    }
    self->context = rcl_get_zero_initialized_context();
    rcl_ret_t started = rcl_init(0, NULL, &init_options, &self->context);
    rcl_init_options_fini(&init_options);
    if (started != RCL_RET_OK) {
        goto free_self;
    }

    self->node = rcl_get_zero_initialized_node();
    rcl_node_options_t node_options = rcl_node_get_default_options();
    if (rcl_node_init(&self->node, "rattle_add_client", "", &self->context,
                      &node_options) != RCL_RET_OK) {
        goto shutdown;
    }

    const rosidl_service_type_support_t *type_support =
        ROSIDL_GET_SRV_TYPE_SUPPORT(example_interfaces, srv, AddTwoInts);
    self->client = rcl_get_zero_initialized_client();
    rcl_client_options_t client_options = rcl_client_get_default_options();
    if (rcl_client_init(&self->client, &self->node, type_support,
                        "add_two_ints", &client_options) != RCL_RET_OK) {
        goto node_fini;
    }

    self->wait_set = rcl_get_zero_initialized_wait_set();
    if (rcl_wait_set_init(&self->wait_set, 0, 0, 0, 1, 0, 0, &self->context,
                          self->allocator) != RCL_RET_OK) {
        goto client_fini;
    }

    if (!example_interfaces__srv__AddTwoInts_Request__init(&self->request)) {
        goto wait_set_fini;
    }
    if (!example_interfaces__srv__AddTwoInts_Response__init(&self->response)) {
        goto request_fini;
    }
    return self;

request_fini:
    example_interfaces__srv__AddTwoInts_Request__fini(&self->request);
wait_set_fini:
    rcl_wait_set_fini(&self->wait_set);
client_fini:
    rcl_client_fini(&self->client, &self->node);
node_fini:
    rcl_node_fini(&self->node);
shutdown:
    rcl_shutdown(&self->context);
    rcl_context_fini(&self->context);
free_self:
    free(self);
    return NULL;
}

// Waits up to timeout_ms for a server to appear on "add_two_ints", polling
// every 100 ms. Returns 1 if available, 0 if it timed out, -1 on error.
long ros_add_client_wait_for_service(void *handle, unsigned long timeout_ms) {
    struct add_client *self = handle;
    unsigned long waited = 0;
    for (;;) {
        bool available = false;
        if (rcl_service_server_is_available(&self->node, &self->client,
                                            &available) != RCL_RET_OK) {
            return -1;
        }
        if (available) {
            return 1;
        }
        if (waited >= timeout_ms) {
            return 0;
        }
        struct timespec nap = {.tv_sec = 0, .tv_nsec = 100 * 1000 * 1000};
        nanosleep(&nap, NULL);
        waited += 100;
    }
}

// Sends a + b as a request and blocks up to timeout_ms for the response. On
// success stores the sum (read with ros_add_client_last_sum) and returns 1.
// Returns 0 on timeout, -1 on error.
long ros_add_client_call(void *handle, long long a, long long b,
                         unsigned long timeout_ms) {
    struct add_client *self = handle;

    self->request.a = (int64_t)a;
    self->request.b = (int64_t)b;
    int64_t sequence_number;
    if (rcl_send_request(&self->client, &self->request, &sequence_number)
        != RCL_RET_OK) {
        return -1;
    }

    if (rcl_wait_set_clear(&self->wait_set) != RCL_RET_OK) {
        return -1;
    }
    size_t index;
    if (rcl_wait_set_add_client(&self->wait_set, &self->client, &index)
        != RCL_RET_OK) {
        return -1;
    }

    rcl_ret_t waited = rcl_wait(&self->wait_set, (int64_t)timeout_ms * 1000000);
    if (waited == RCL_RET_TIMEOUT) {
        return 0;
    }
    if (waited != RCL_RET_OK) {
        return -1;
    }
    if (self->wait_set.clients[0] == NULL) {
        return 0;
    }

    rmw_request_id_t response_header;
    rcl_ret_t took =
        rcl_take_response(&self->client, &response_header, &self->response);
    if (took != RCL_RET_OK) {
        return -1;
    }
    self->last_sum = self->response.sum;
    return 1;
}

long long ros_add_client_last_sum(void *handle) {
    return (long long)((struct add_client *)handle)->last_sum;
}

void ros_add_client_destroy(void *handle) {
    struct add_client *self = handle;
    if (self == NULL) {
        return;
    }
    example_interfaces__srv__AddTwoInts_Response__fini(&self->response);
    example_interfaces__srv__AddTwoInts_Request__fini(&self->request);
    rcl_wait_set_fini(&self->wait_set);
    rcl_client_fini(&self->client, &self->node);
    rcl_node_fini(&self->node);
    rcl_shutdown(&self->context);
    rcl_context_fini(&self->context);
    free(self);
}
