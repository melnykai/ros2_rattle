// A Rattle port of the ROS 2 `demo_nodes_cpp` listener.
//
// Same topic (`chatter`) and message type (`example_interfaces/msg/String`) as
// the stock C++ listener, so it can receive from either the C++ talker or the
// Rattle cpp_talker. The shim is the same wait-set + rcl_take wrapper as
// ../listener/shim.c, only the message package differs.

#include <stddef.h>
#include <stdlib.h>
#include <string.h>

#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rosidl_runtime_c/string_functions.h>
#include <example_interfaces/msg/string.h>

struct listener {
    rcl_allocator_t allocator;
    rcl_context_t context;
    rcl_node_t node;
    rcl_subscription_t subscription;
    rcl_wait_set_t wait_set;
    example_interfaces__msg__String message;
};

void *ros_listener_create(void) {
    struct listener *self = calloc(1, sizeof *self);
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
    if (rcl_node_init(&self->node, "listener", "", &self->context,
                      &node_options) != RCL_RET_OK) {
        goto shutdown;
    }

    const rosidl_message_type_support_t *type_support =
        ROSIDL_GET_MSG_TYPE_SUPPORT(example_interfaces, msg, String);
    self->subscription = rcl_get_zero_initialized_subscription();
    rcl_subscription_options_t subscription_options =
        rcl_subscription_get_default_options();
    if (rcl_subscription_init(&self->subscription, &self->node, type_support,
                              "chatter", &subscription_options) != RCL_RET_OK) {
        goto node_fini;
    }

    self->wait_set = rcl_get_zero_initialized_wait_set();
    if (rcl_wait_set_init(&self->wait_set, 1, 0, 0, 0, 0, 0, &self->context,
                          self->allocator) != RCL_RET_OK) {
        goto subscription_fini;
    }

    if (!example_interfaces__msg__String__init(&self->message)) {
        goto wait_set_fini;
    }
    return self;

wait_set_fini:
    rcl_wait_set_fini(&self->wait_set);
subscription_fini:
    rcl_subscription_fini(&self->subscription, &self->node);
node_fini:
    rcl_node_fini(&self->node);
shutdown:
    rcl_shutdown(&self->context);
    rcl_context_fini(&self->context);
free_self:
    free(self);
    return NULL;
}

long ros_listener_take(void *handle, unsigned char *out, size_t cap,
                       unsigned long timeout_ms) {
    struct listener *self = handle;

    if (rcl_wait_set_clear(&self->wait_set) != RCL_RET_OK) {
        return -2;
    }
    size_t index;
    if (rcl_wait_set_add_subscription(&self->wait_set, &self->subscription,
                                      &index) != RCL_RET_OK) {
        return -2;
    }

    rcl_ret_t waited = rcl_wait(&self->wait_set, (int64_t)timeout_ms * 1000000);
    if (waited == RCL_RET_TIMEOUT) {
        return -1;
    }
    if (waited != RCL_RET_OK) {
        return -2;
    }
    if (self->wait_set.subscriptions[0] == NULL) {
        return -1;
    }

    rmw_message_info_t message_info;
    rcl_ret_t took =
        rcl_take(&self->subscription, &self->message, &message_info, NULL);
    if (took == RCL_RET_SUBSCRIPTION_TAKE_FAILED) {
        return -1;
    }
    if (took != RCL_RET_OK) {
        return -2;
    }

    size_t length = self->message.data.size;
    size_t copy = length < cap ? length : cap;
    if (copy != 0 && out != NULL) {
        memcpy(out, self->message.data.data, copy);
    }
    return (long)length;
}

void ros_listener_destroy(void *handle) {
    struct listener *self = handle;
    if (self == NULL) {
        return;
    }
    example_interfaces__msg__String__fini(&self->message);
    rcl_wait_set_fini(&self->wait_set);
    rcl_subscription_fini(&self->subscription, &self->node);
    rcl_node_fini(&self->node);
    rcl_shutdown(&self->context);
    rcl_context_fini(&self->context);
    free(self);
}
