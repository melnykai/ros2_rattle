// A thin C shim over rcl for a ROS 2 listener (subscriber) on "chatter".
//
// As with the talker, every ROS struct stays on the C side behind one opaque
// handle. The handle owns a context, a node, a subscription, a wait set and
// one reusable std_msgs/msg/String. The receive loop lives in the Rattle
// program (listener/src/main.rt): it calls ros_listener_take in a loop. The
// program also chooses the durability and passes it to ros_listener_create.

#include <stddef.h>
#include <stdlib.h>
#include <string.h>

#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rosidl_runtime_c/string_functions.h>
#include <std_msgs/msg/string.h>

struct listener {
    rcl_allocator_t allocator;
    rcl_context_t context;
    rcl_node_t node;
    rcl_subscription_t subscription;
    rcl_wait_set_t wait_set;
    std_msgs__msg__String message;
};

// With `transient_local` nonzero the subscription asks for TRANSIENT_LOCAL
// durability: it then also receives what a TRANSIENT_LOCAL publisher kept
// before they matched, and it does not match a VOLATILE publisher at all.
// With zero it is the default, VOLATILE.
void *ros_listener_create(int transient_local) {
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
    if (rcl_node_init(&self->node, "rattle_listener", "", &self->context,
                      &node_options) != RCL_RET_OK) {
        goto shutdown;
    }

    const rosidl_message_type_support_t *type_support =
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, String);
    self->subscription = rcl_get_zero_initialized_subscription();
    rcl_subscription_options_t subscription_options =
        rcl_subscription_get_default_options();
    if (transient_local) {
        subscription_options.qos.durability = RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL;
    }
    if (rcl_subscription_init(&self->subscription, &self->node, type_support,
                              "chatter", &subscription_options) != RCL_RET_OK) {
        goto node_fini;
    }

    self->wait_set = rcl_get_zero_initialized_wait_set();
    if (rcl_wait_set_init(&self->wait_set, 1, 0, 0, 0, 0, 0, &self->context,
                          self->allocator) != RCL_RET_OK) {
        goto subscription_fini;
    }

    if (!std_msgs__msg__String__init(&self->message)) {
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

// Waits up to timeout_ms for a message on "chatter". If one arrives, copies up
// to cap bytes of its text into out and returns the message's length in bytes
// (which may be larger than cap if out was too small). Returns -1 on timeout
// or an empty take, and -2 on error.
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
    std_msgs__msg__String__fini(&self->message);
    rcl_wait_set_fini(&self->wait_set);
    rcl_subscription_fini(&self->subscription, &self->node);
    rcl_node_fini(&self->node);
    rcl_shutdown(&self->context);
    rcl_context_fini(&self->context);
    free(self);
}
