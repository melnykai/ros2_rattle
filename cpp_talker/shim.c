// A Rattle port of the ROS 2 `demo_nodes_cpp` talker, minus the timer.
//
// The stock C++ talker publishes example_interfaces/msg/String "Hello World: N"
// on /chatter, driven by a 1-second wall timer -- so its first publish lands
// after DDS discovery and nothing is dropped. This port keeps the same topic,
// message type and text, but the Rattle side drives it with a plain loop and
// no timer, so the first message goes out immediately (before the publisher
// has matched a subscriber) and is dropped under the default VOLATILE QoS.
//
// The shim is the same thin rcl wrapper as ../talker/shim.c, only the message
// package differs: example_interfaces/msg/String instead of std_msgs.

#include <stddef.h>
#include <stdlib.h>

#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rosidl_runtime_c/string_functions.h>
#include <example_interfaces/msg/string.h>

struct talker {
    rcl_allocator_t allocator;
    rcl_context_t context;
    rcl_node_t node;
    rcl_publisher_t publisher;
    example_interfaces__msg__String message;
};

void *ros_talker_create(void) {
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
    if (rcl_node_init(&self->node, "talker", "", &self->context,
                      &node_options) != RCL_RET_OK) {
        goto shutdown;
    }

    const rosidl_message_type_support_t *type_support =
        ROSIDL_GET_MSG_TYPE_SUPPORT(example_interfaces, msg, String);
    self->publisher = rcl_get_zero_initialized_publisher();
    rcl_publisher_options_t publisher_options = rcl_publisher_get_default_options();
    if (rcl_publisher_init(&self->publisher, &self->node, type_support,
                           "chatter", &publisher_options) != RCL_RET_OK) {
        goto node_fini;
    }

    if (!example_interfaces__msg__String__init(&self->message)) {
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

// How many subscribers this publisher has currently matched. The Rattle loop
// can poll this to wait for a subscriber before the first publish, the way the
// C++ demo's timer delay happens to -- it is 0 right after creation.
long ros_talker_subscription_count(void *handle) {
    struct talker *self = handle;
    size_t count = 0;
    if (rcl_publisher_get_subscription_count(&self->publisher, &count) != RCL_RET_OK) {
        return -1;
    }
    return (long)count;
}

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

void ros_talker_destroy(void *handle) {
    struct talker *self = handle;
    if (self == NULL) {
        return;
    }
    example_interfaces__msg__String__fini(&self->message);
    rcl_publisher_fini(&self->publisher, &self->node);
    rcl_node_fini(&self->node);
    rcl_shutdown(&self->context);
    rcl_context_fini(&self->context);
    free(self);
}
