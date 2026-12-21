// A thin C shim over rcl for a ROS 2 service server: example_interfaces/srv/
// AddTwoInts on the service name "add_two_ints". As with the talker and
// listener, every ROS struct stays on the C side behind one opaque handle, and
// every shim function takes or returns only plain scalars so the Rattle side
// needs no C structs. The handle owns a context, node, service, wait set, one
// reusable request and response, and the request header saved between taking a
// request and sending its response.
//
// The server loop lives in the Rattle program (add_server/src/main.rt): it
// calls ros_add_server_take, reads the two operands, and — crucially — does the
// addition itself before calling ros_add_server_respond. The arithmetic is the
// node's logic, so it belongs in Rattle, not here.

#include <stddef.h>
#include <stdlib.h>

#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <example_interfaces/srv/add_two_ints.h>

struct add_server {
    rcl_allocator_t allocator;
    rcl_context_t context;
    rcl_node_t node;
    rcl_service_t service;
    rcl_wait_set_t wait_set;
    example_interfaces__srv__AddTwoInts_Request request;
    example_interfaces__srv__AddTwoInts_Response response;
    rmw_request_id_t request_header;
};

void *ros_add_server_create(void) {
    struct add_server *self = calloc(1, sizeof *self);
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
    if (rcl_node_init(&self->node, "rattle_add_server", "", &self->context,
                      &node_options) != RCL_RET_OK) {
        goto shutdown;
    }

    const rosidl_service_type_support_t *type_support =
        ROSIDL_GET_SRV_TYPE_SUPPORT(example_interfaces, srv, AddTwoInts);
    self->service = rcl_get_zero_initialized_service();
    rcl_service_options_t service_options = rcl_service_get_default_options();
    if (rcl_service_init(&self->service, &self->node, type_support,
                         "add_two_ints", &service_options) != RCL_RET_OK) {
        goto node_fini;
    }

    self->wait_set = rcl_get_zero_initialized_wait_set();
    if (rcl_wait_set_init(&self->wait_set, 0, 0, 0, 0, 1, 0, &self->context,
                          self->allocator) != RCL_RET_OK) {
        goto service_fini;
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
service_fini:
    rcl_service_fini(&self->service, &self->node);
node_fini:
    rcl_node_fini(&self->node);
shutdown:
    rcl_shutdown(&self->context);
    rcl_context_fini(&self->context);
free_self:
    free(self);
    return NULL;
}

// Waits up to timeout_ms for a request. On one arriving, stores its operands
// and its request header in the handle and returns 1. Returns 0 on timeout and
// -1 on error.
long ros_add_server_take(void *handle, unsigned long timeout_ms) {
    struct add_server *self = handle;

    if (rcl_wait_set_clear(&self->wait_set) != RCL_RET_OK) {
        return -1;
    }
    size_t index;
    if (rcl_wait_set_add_service(&self->wait_set, &self->service, &index)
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
    if (self->wait_set.services[0] == NULL) {
        return 0;
    }

    rcl_ret_t took =
        rcl_take_request(&self->service, &self->request_header, &self->request);
    if (took == RCL_RET_SERVICE_TAKE_FAILED) {
        // Woken without an actual request to read — e.g. a client appearing or
        // disconnecting nudges the wait set. Not an error: keep serving.
        return 0;
    }
    if (took != RCL_RET_OK) {
        return -1;
    }
    return 1;
}

// The operands of the request last taken.
long long ros_add_server_request_a(void *handle) {
    return (long long)((struct add_server *)handle)->request.a;
}
long long ros_add_server_request_b(void *handle) {
    return (long long)((struct add_server *)handle)->request.b;
}

// Sends sum as the response to the request last taken. Returns 0 on success,
// -1 on error.
long ros_add_server_respond(void *handle, long long sum) {
    struct add_server *self = handle;
    self->response.sum = (int64_t)sum;
    if (rcl_send_response(&self->service, &self->request_header,
                          &self->response) != RCL_RET_OK) {
        return -1;
    }
    return 0;
}

void ros_add_server_destroy(void *handle) {
    struct add_server *self = handle;
    if (self == NULL) {
        return;
    }
    example_interfaces__srv__AddTwoInts_Response__fini(&self->response);
    example_interfaces__srv__AddTwoInts_Request__fini(&self->request);
    rcl_wait_set_fini(&self->wait_set);
    rcl_service_fini(&self->service, &self->node);
    rcl_node_fini(&self->node);
    rcl_shutdown(&self->context);
    rcl_context_fini(&self->context);
    free(self);
}
