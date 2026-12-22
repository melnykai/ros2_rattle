// A thin C shim over rcl_action for a ROS 2 action client:
// example_interfaces/action/Fibonacci on the action name "fibonacci". Every ROS
// struct stays on the C side behind one opaque handle; the shim exposes plain
// scalars. The Rattle program (fib_client/src/main.rt) picks the goal order,
// drives the spin loop, and prints the feedback and the final result.
//
// Unlike the server (which points its sequences at a fixed buffer), the client
// RECEIVES variable-length sequences, so its feedback and result messages are
// rosidl-__init'd and the middleware allocates into them on take.

#include <stddef.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rcl_action/rcl_action.h>
#include <action_msgs/msg/goal_status_array.h>
#include <action_msgs/srv/cancel_goal.h>
#include <example_interfaces/action/fibonacci.h>

struct fib_client {
    rcl_allocator_t allocator;
    rcl_context_t context;
    rcl_node_t node;
    rcl_action_client_t action_client;
    rcl_wait_set_t wait_set;

    example_interfaces__action__Fibonacci_FeedbackMessage feedback_msg;
    example_interfaces__action__Fibonacci_GetResult_Response result_response;
    action_msgs__msg__GoalStatusArray status_array;
    action_msgs__srv__CancelGoal_Response cancel_response;

    uint8_t goal_id[16];
    long cancel_after;  // cancel after this many feedbacks; 0 = never
};

void *ros_fib_client_create(void) {
    struct fib_client *self = calloc(1, sizeof *self);
    if (self == NULL) {
        return NULL;
    }
    self->allocator = rcl_get_default_allocator();
    srand((unsigned)time(NULL));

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
    if (rcl_node_init(&self->node, "rattle_fibonacci_client", "", &self->context,
                      &node_options) != RCL_RET_OK) {
        goto shutdown;
    }

    const rosidl_action_type_support_t *type_support =
        ROSIDL_GET_ACTION_TYPE_SUPPORT(example_interfaces, Fibonacci);
    self->action_client = rcl_action_get_zero_initialized_client();
    rcl_action_client_options_t client_options =
        rcl_action_client_get_default_options();
    if (rcl_action_client_init(&self->action_client, &self->node, type_support,
                               "fibonacci", &client_options) != RCL_RET_OK) {
        goto node_fini;
    }

    size_t num_subs, num_guards, num_timers, num_clients, num_services;
    if (rcl_action_client_wait_set_get_num_entities(
            &self->action_client, &num_subs, &num_guards, &num_timers,
            &num_clients, &num_services) != RCL_RET_OK) {
        goto client_fini;
    }
    self->wait_set = rcl_get_zero_initialized_wait_set();
    if (rcl_wait_set_init(&self->wait_set, num_subs, num_guards, num_timers,
                          num_clients, num_services, 0, &self->context,
                          self->allocator) != RCL_RET_OK) {
        goto client_fini;
    }

    if (!example_interfaces__action__Fibonacci_FeedbackMessage__init(
            &self->feedback_msg)) {
        goto wait_set_fini;
    }
    if (!example_interfaces__action__Fibonacci_GetResult_Response__init(
            &self->result_response)) {
        goto feedback_fini;
    }
    if (!action_msgs__msg__GoalStatusArray__init(&self->status_array)) {
        goto result_fini;
    }
    if (!action_msgs__srv__CancelGoal_Response__init(&self->cancel_response)) {
        goto status_fini;
    }

    // Optional: cancel the goal after N feedback messages (for the cancel demo
    // and CI). Default 0 means run to completion, so the success path is
    // unchanged when the variable is unset.
    const char *after = getenv("FIB_CANCEL_AFTER");
    self->cancel_after = (after != NULL) ? atol(after) : 0;
    return self;

status_fini:
    action_msgs__msg__GoalStatusArray__fini(&self->status_array);
result_fini:
    example_interfaces__action__Fibonacci_GetResult_Response__fini(
        &self->result_response);
feedback_fini:
    example_interfaces__action__Fibonacci_FeedbackMessage__fini(
        &self->feedback_msg);
wait_set_fini:
    rcl_wait_set_fini(&self->wait_set);
client_fini:
    rcl_action_client_fini(&self->action_client, &self->node);
node_fini:
    rcl_node_fini(&self->node);
shutdown:
    rcl_shutdown(&self->context);
    rcl_context_fini(&self->context);
free_self:
    free(self);
    return NULL;
}

// Waits up to timeout_ms for the action server to appear, polling every 100 ms.
// Returns 1 if available, 0 on timeout, -1 on error.
long ros_fib_client_wait_for_server(void *handle, unsigned long timeout_ms) {
    struct fib_client *self = handle;
    unsigned long waited = 0;
    for (;;) {
        bool available = false;
        if (rcl_action_server_is_available(&self->node, &self->action_client,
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

static rcl_ret_t wait_once(struct fib_client *self, unsigned long timeout_ms) {
    if (rcl_wait_set_clear(&self->wait_set) != RCL_RET_OK) {
        return RCL_RET_ERROR;
    }
    size_t ci, si;
    if (rcl_action_wait_set_add_action_client(&self->wait_set,
                                              &self->action_client, &ci, &si)
        != RCL_RET_OK) {
        return RCL_RET_ERROR;
    }
    return rcl_wait(&self->wait_set, (int64_t)timeout_ms * 1000000);
}

// Sends a goal with the given order and waits up to timeout_ms for the server
// to accept it. On acceptance, immediately sends a result request so the server
// will reply when the goal finishes. Returns 1 if accepted, 0 if rejected or it
// timed out, -1 on error.
long ros_fib_client_send_goal(void *handle, long long order,
                              unsigned long timeout_ms) {
    struct fib_client *self = handle;

    example_interfaces__action__Fibonacci_SendGoal_Request request;
    memset(&request, 0, sizeof request);
    for (int i = 0; i < 16; i++) {
        self->goal_id[i] = (uint8_t)(rand() & 0xff);
    }
    memcpy(request.goal_id.uuid, self->goal_id, 16);
    request.goal.order = (int32_t)order;

    int64_t sequence_number;
    if (rcl_action_send_goal_request(&self->action_client, &request,
                                     &sequence_number) != RCL_RET_OK) {
        return -1;
    }

    unsigned long waited = 0;
    for (;;) {
        rcl_ret_t w = wait_once(self, 200);
        if (w == RCL_RET_OK) {
            bool fb, st, gr, cr, rr;
            if (rcl_action_client_wait_set_get_entities_ready(
                    &self->wait_set, &self->action_client, &fb, &st, &gr, &cr,
                    &rr) != RCL_RET_OK) {
                return -1;
            }
            if (gr) {
                rmw_request_id_t header;
                example_interfaces__action__Fibonacci_SendGoal_Response response;
                memset(&response, 0, sizeof response);
                if (rcl_action_take_goal_response(&self->action_client, &header,
                                                  &response) != RCL_RET_OK) {
                    return -1;
                }
                if (!response.accepted) {
                    return 0;
                }
                example_interfaces__action__Fibonacci_GetResult_Request rr_req;
                memset(&rr_req, 0, sizeof rr_req);
                memcpy(rr_req.goal_id.uuid, self->goal_id, 16);
                int64_t rr_seq;
                if (rcl_action_send_result_request(&self->action_client, &rr_req,
                                                   &rr_seq) != RCL_RET_OK) {
                    return -1;
                }
                return 1;
            }
        } else if (w != RCL_RET_TIMEOUT) {
            return -1;
        }
        waited += 200;
        if (waited >= timeout_ms) {
            return 0;
        }
    }
}

// Waits up to timeout_ms for the next event. Returns 2 if the final result
// arrived, 1 if feedback arrived, 0 on timeout, 3 for other traffic (status),
// -1 on error.
long ros_fib_client_spin(void *handle, unsigned long timeout_ms) {
    struct fib_client *self = handle;
    rcl_ret_t w = wait_once(self, timeout_ms);
    if (w == RCL_RET_TIMEOUT) {
        return 0;
    }
    if (w != RCL_RET_OK) {
        return -1;
    }
    bool fb, st, gr, cr, rr;
    if (rcl_action_client_wait_set_get_entities_ready(
            &self->wait_set, &self->action_client, &fb, &st, &gr, &cr, &rr)
        != RCL_RET_OK) {
        return -1;
    }
    if (rr) {
        rmw_request_id_t header;
        if (rcl_action_take_result_response(&self->action_client, &header,
                                            &self->result_response)
            != RCL_RET_OK) {
            return -1;
        }
        return 2;
    }
    if (fb) {
        if (rcl_action_take_feedback(&self->action_client, &self->feedback_msg)
            != RCL_RET_OK) {
            return -1;
        }
        return 1;
    }
    if (st) {
        // Drain status so it does not keep the wait set hot; we do not use it.
        rcl_action_take_status(&self->action_client, &self->status_array);
    }
    return 3;
}

long ros_fib_client_feedback_len(void *handle) {
    return (long)((struct fib_client *)handle)->feedback_msg.feedback.sequence.size;
}
long long ros_fib_client_feedback_at(void *handle, unsigned long i) {
    struct fib_client *self = handle;
    if (i >= self->feedback_msg.feedback.sequence.size) {
        return 0;
    }
    return (long long)self->feedback_msg.feedback.sequence.data[i];
}
long ros_fib_client_result_len(void *handle) {
    return (long)((struct fib_client *)handle)->result_response.result.sequence.size;
}
long long ros_fib_client_result_at(void *handle, unsigned long i) {
    struct fib_client *self = handle;
    if (i >= self->result_response.result.sequence.size) {
        return 0;
    }
    return (long long)self->result_response.result.sequence.data[i];
}

// The goal status carried on the final result response: 4 = SUCCEEDED,
// 5 = CANCELED, 6 = ABORTED (action_msgs/msg/GoalStatus constants).
long ros_fib_client_result_status(void *handle) {
    return (long)((struct fib_client *)handle)->result_response.status;
}

// How many feedbacks to receive before requesting a cancel (0 = never),
// from the FIB_CANCEL_AFTER environment variable read at create.
long ros_fib_client_cancel_after(void *handle) {
    return ((struct fib_client *)handle)->cancel_after;
}

// Requests cancellation of the goal in flight and waits up to timeout_ms for
// the cancel service's reply, servicing feedback/status/result meanwhile.
// Returns 1 if the server accepted the cancel, 0 if it rejected it or timed
// out, -1 on error.
long ros_fib_client_cancel(void *handle, unsigned long timeout_ms) {
    struct fib_client *self = handle;

    action_msgs__srv__CancelGoal_Request request;
    memset(&request, 0, sizeof request);
    memcpy(request.goal_info.goal_id.uuid, self->goal_id, 16);
    int64_t sequence_number;
    if (rcl_action_send_cancel_request(&self->action_client, &request,
                                       &sequence_number) != RCL_RET_OK) {
        return -1;
    }

    unsigned long waited = 0;
    for (;;) {
        rcl_ret_t w = wait_once(self, 200);
        if (w == RCL_RET_OK) {
            bool fb, st, gr, cr, rr;
            if (rcl_action_client_wait_set_get_entities_ready(
                    &self->wait_set, &self->action_client, &fb, &st, &gr, &cr,
                    &rr) != RCL_RET_OK) {
                return -1;
            }
            if (cr) {
                rmw_request_id_t header;
                if (rcl_action_take_cancel_response(
                        &self->action_client, &header, &self->cancel_response)
                    != RCL_RET_OK) {
                    return -1;
                }
                return self->cancel_response.goals_canceling.size > 0 ? 1 : 0;
            }
            // Keep the other channels drained so the wait set does not stay hot.
            if (fb) {
                rcl_action_take_feedback(&self->action_client,
                                         &self->feedback_msg);
            }
            if (st) {
                rcl_action_take_status(&self->action_client, &self->status_array);
            }
            if (rr) {
                rmw_request_id_t header;
                rcl_action_take_result_response(&self->action_client, &header,
                                                &self->result_response);
            }
        } else if (w != RCL_RET_TIMEOUT) {
            return -1;
        }
        waited += 200;
        if (waited >= timeout_ms) {
            return 0;
        }
    }
}

void ros_fib_client_destroy(void *handle) {
    struct fib_client *self = handle;
    if (self == NULL) {
        return;
    }
    action_msgs__srv__CancelGoal_Response__fini(&self->cancel_response);
    action_msgs__msg__GoalStatusArray__fini(&self->status_array);
    example_interfaces__action__Fibonacci_GetResult_Response__fini(
        &self->result_response);
    example_interfaces__action__Fibonacci_FeedbackMessage__fini(
        &self->feedback_msg);
    rcl_wait_set_fini(&self->wait_set);
    rcl_action_client_fini(&self->action_client, &self->node);
    rcl_node_fini(&self->node);
    rcl_shutdown(&self->context);
    rcl_context_fini(&self->context);
    free(self);
}
