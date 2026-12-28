// A thin C shim over rcl for the velocity limiter node.
//
// The node subscribes to geometry_msgs/msg/Twist on "cmd_vel_raw" and
// publishes geometry_msgs/msg/Twist on "cmd_vel". As in the other nodes, every
// ROS struct stays on the C side behind one opaque handle, and the decisions
// are made in Rattle (vel_limiter/src/main.rt), by the proved functions of
// ../vel_logic. This file does three things that are NOT proved:
//
//   - it keeps the time of a cycle (ros_vel_limiter_cycle waits until the
//     cycle's end and takes the commands that arrive meanwhile),
//   - it converts between the message's metres per second and radians per
//     second (double) and the whole millimetres per second and milliradians
//     per second that the proved functions work in, and
//   - it makes the ROS calls.

#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <time.h>

#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <geometry_msgs/msg/twist.h>

struct vel_limiter {
    rcl_allocator_t allocator;
    rcl_context_t context;
    rcl_node_t node;
    rcl_subscription_t subscription;
    rcl_publisher_t publisher;
    rcl_wait_set_t wait_set;
    geometry_msgs__msg__Twist incoming;
    geometry_msgs__msg__Twist outgoing;
    int64_t deadline_ns;    // end of the current cycle; 0 before the first one
    int64_t linear_mm;      // the last valid command taken, in mm/s
    int64_t angular_mrad;   // and in mrad/s
    int64_t rejected;       // commands refused in the last cycle
};

static int64_t now_ns(void) {
    struct timespec now;
    clock_gettime(CLOCK_MONOTONIC, &now);
    return (int64_t)now.tv_sec * 1000000000 + now.tv_nsec;
}

// Converts a speed to whole thousandths of its unit. Returns 0, and leaves
// *out alone, when the value is NaN or infinite. A finite value beyond
// +-1e12 is held there first, so the result always fits in an int64; the
// proved limiter accepts every int64.
static int to_milli(double value, int64_t *out) {
    if (!isfinite(value)) {
        return 0;
    }
    double scaled = value * 1000.0;
    if (scaled > 1e15) {
        scaled = 1e15;
    }
    if (scaled < -1e15) {
        scaled = -1e15;
    }
    *out = llround(scaled);
    return 1;
}

void *ros_vel_limiter_create(void) {
    struct vel_limiter *self = calloc(1, sizeof *self);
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
    if (rcl_node_init(&self->node, "rattle_vel_limiter", "", &self->context,
                      &node_options) != RCL_RET_OK) {
        goto shutdown;
    }

    const rosidl_message_type_support_t *type_support =
        ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist);

    self->subscription = rcl_get_zero_initialized_subscription();
    rcl_subscription_options_t subscription_options =
        rcl_subscription_get_default_options();
    if (rcl_subscription_init(&self->subscription, &self->node, type_support,
                              "cmd_vel_raw", &subscription_options) != RCL_RET_OK) {
        goto node_fini;
    }

    self->publisher = rcl_get_zero_initialized_publisher();
    rcl_publisher_options_t publisher_options = rcl_publisher_get_default_options();
    if (rcl_publisher_init(&self->publisher, &self->node, type_support,
                           "cmd_vel", &publisher_options) != RCL_RET_OK) {
        goto subscription_fini;
    }

    self->wait_set = rcl_get_zero_initialized_wait_set();
    if (rcl_wait_set_init(&self->wait_set, 1, 0, 0, 0, 0, 0, &self->context,
                          self->allocator) != RCL_RET_OK) {
        goto publisher_fini;
    }

    if (!geometry_msgs__msg__Twist__init(&self->incoming) ||
        !geometry_msgs__msg__Twist__init(&self->outgoing)) {
        goto wait_set_fini;
    }
    return self;

wait_set_fini:
    rcl_wait_set_fini(&self->wait_set);
publisher_fini:
    rcl_publisher_fini(&self->publisher, &self->node);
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

// Runs one cycle of period_ms: waits until the cycle's end and takes every
// command that arrives meanwhile. Cycles follow one another at a fixed rate;
// if the caller fell more than one period behind, the clock starts again.
//
// Returns 1 if at least one valid command arrived (the last one is then
// readable below), 0 if none did, -1 on a fatal error. A command whose
// linear.x or angular.z is NaN or infinite is not valid: it is counted in
// ros_vel_limiter_rejected and otherwise ignored.
long ros_vel_limiter_cycle(void *handle, unsigned long period_ms) {
    struct vel_limiter *self = handle;
    int64_t period_ns = (int64_t)period_ms * 1000000;
    int64_t started = now_ns();
    if (self->deadline_ns == 0 || started > self->deadline_ns + period_ns) {
        self->deadline_ns = started + period_ns;
    } else {
        self->deadline_ns += period_ns;
    }

    long got = 0;
    self->rejected = 0;
    for (;;) {
        int64_t remaining = self->deadline_ns - now_ns();
        if (remaining <= 0) {
            break;
        }
        if (rcl_wait_set_clear(&self->wait_set) != RCL_RET_OK) {
            return -1;
        }
        size_t index;
        if (rcl_wait_set_add_subscription(&self->wait_set, &self->subscription,
                                          &index) != RCL_RET_OK) {
            return -1;
        }
        rcl_ret_t waited = rcl_wait(&self->wait_set, remaining);
        if (waited == RCL_RET_TIMEOUT) {
            break;
        }
        if (waited != RCL_RET_OK) {
            return -1;
        }
        if (self->wait_set.subscriptions[0] == NULL) {
            continue;
        }

        rmw_message_info_t message_info;
        rcl_ret_t took =
            rcl_take(&self->subscription, &self->incoming, &message_info, NULL);
        if (took == RCL_RET_SUBSCRIPTION_TAKE_FAILED) {
            continue;
        }
        if (took != RCL_RET_OK) {
            return -1;
        }

        int64_t linear_mm;
        int64_t angular_mrad;
        if (to_milli(self->incoming.linear.x, &linear_mm) &&
            to_milli(self->incoming.angular.z, &angular_mrad)) {
            self->linear_mm = linear_mm;
            self->angular_mrad = angular_mrad;
            got = 1;
        } else {
            self->rejected += 1;
        }
    }
    return got;
}

// The last valid command taken: linear.x in mm/s and angular.z in mrad/s.
long ros_vel_limiter_cmd_linear(void *handle) {
    struct vel_limiter *self = handle;
    return (long)self->linear_mm;
}

long ros_vel_limiter_cmd_angular(void *handle) {
    struct vel_limiter *self = handle;
    return (long)self->angular_mrad;
}

// How many commands the last cycle refused because they were not finite.
long ros_vel_limiter_rejected(void *handle) {
    struct vel_limiter *self = handle;
    return (long)self->rejected;
}

// Publishes one Twist on "cmd_vel": linear.x from mm/s, angular.z from
// mrad/s, and zero in the four other fields. Returns 0 on success, -1 on
// error.
long ros_vel_limiter_publish(void *handle, long linear_mm, long angular_mrad) {
    struct vel_limiter *self = handle;
    self->outgoing.linear.x = (double)linear_mm / 1000.0;
    self->outgoing.linear.y = 0.0;
    self->outgoing.linear.z = 0.0;
    self->outgoing.angular.x = 0.0;
    self->outgoing.angular.y = 0.0;
    self->outgoing.angular.z = (double)angular_mrad / 1000.0;
    if (rcl_publish(&self->publisher, &self->outgoing, NULL) != RCL_RET_OK) {
        return -1;
    }
    return 0;
}

void ros_vel_limiter_destroy(void *handle) {
    struct vel_limiter *self = handle;
    if (self == NULL) {
        return;
    }
    geometry_msgs__msg__Twist__fini(&self->incoming);
    geometry_msgs__msg__Twist__fini(&self->outgoing);
    rcl_wait_set_fini(&self->wait_set);
    rcl_publisher_fini(&self->publisher, &self->node);
    rcl_subscription_fini(&self->subscription, &self->node);
    rcl_node_fini(&self->node);
    rcl_shutdown(&self->context);
    rcl_context_fini(&self->context);
    free(self);
}
