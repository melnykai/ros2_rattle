// A thin C shim over the ROS 2 C client library (rcl).
//
// Every ROS struct stays on the C side, behind one opaque `void *` handle, so
// the Rattle program only ever passes that pointer and a byte string. The
// handle owns a context, a node, a publisher on the topic "chatter" and one
// reusable std_msgs/msg/String message.
//
// The functions are flat and few, as the FFI guide
// (rattle/rattle/compiler/backend/abi/ffi/README.md) advises: create, publish,
// destroy. The publish loop and the once-a-second cadence live in the Rattle
// program (talker/src/main.rt), and so does the choice of durability: the
// program passes it to ros_talker_create.

#include <stddef.h>
#include <stdlib.h>

#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rosidl_runtime_c/string_functions.h>
#include <std_msgs/msg/string.h>

struct talker {
    rcl_allocator_t allocator;
    rcl_context_t context;
    rcl_node_t node;
    rcl_publisher_t publisher;
    std_msgs__msg__String message;
};

// Starts ROS, makes a node "rattle_talker" and a publisher on "chatter".
// With `transient_local` nonzero the publisher's durability is
// TRANSIENT_LOCAL: it keeps the samples in its history (depth 10) for
// subscribers that match later and ask for the same. With zero it is the
// default, VOLATILE. Returns an opaque handle, or NULL if any step fails. On
// failure it undoes whatever it had already built, so the caller never has to
// clean up a NULL.
void *ros_talker_create(int transient_local) {
    struct talker *self = calloc(1, sizeof *self);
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
    if (rcl_node_init(&self->node, "rattle_talker", "", &self->context,
                      &node_options) != RCL_RET_OK) {
        goto shutdown;
    }

    const rosidl_message_type_support_t *type_support =
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, String);
    self->publisher = rcl_get_zero_initialized_publisher();
    rcl_publisher_options_t publisher_options = rcl_publisher_get_default_options();
    if (transient_local) {
        publisher_options.qos.durability = RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL;
    }
    if (rcl_publisher_init(&self->publisher, &self->node, type_support,
                           "chatter", &publisher_options) != RCL_RET_OK) {
        goto node_fini;
    }

    if (!std_msgs__msg__String__init(&self->message)) {
        goto publisher_fini;
    }
    return self;

publisher_fini:
    rcl_publisher_fini(&self->publisher, &self->node);
node_fini:
    rcl_node_fini(&self->node);
shutdown:
    rcl_shutdown(&self->context);
    rcl_context_fini(&self->context);
free_self:
    free(self);
    return NULL;
}

// Publishes one message carrying the `len` bytes at `data` (not NUL
// terminated). Returns 0 on success, -1 on failure.
int ros_talker_publish(void *handle, const unsigned char *data, size_t len) {
    struct talker *self = handle;
    if (!rosidl_runtime_c__String__assignn(&self->message.data,
                                           (const char *)data, len)) {
        return -1;
    }
    return rcl_publish(&self->publisher, &self->message, NULL) == RCL_RET_OK
               ? 0
               : -1;
}

// Shuts ROS down and frees the handle. Safe on NULL. The Rattle program calls
// this before `main` returns, because the process then exits through libc
// while ROS's own threads are still running (see the FFI guide).
void ros_talker_destroy(void *handle) {
    struct talker *self = handle;
    if (self == NULL) {
        return;
    }
    std_msgs__msg__String__fini(&self->message);
    rcl_publisher_fini(&self->publisher, &self->node);
    rcl_node_fini(&self->node);
    rcl_shutdown(&self->context);
    rcl_context_fini(&self->context);
    free(self);
}
