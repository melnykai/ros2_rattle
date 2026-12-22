// A thin C shim over rcl_action for a ROS 2 action server:
// example_interfaces/action/Fibonacci on the action name "fibonacci". An
// action is ROS 2's pattern for a long-running goal with feedback and a final
// result, and it is the most involved: under one action name rcl_action runs a
// goal service, a result service, a cancel service, and feedback + status
// publishers. All of that stays on the C side behind one opaque handle; the
// shim exposes only plain-scalar steps.
//
// The split with Rattle (fib_server/src/main.rt): the shim does all the
// rcl_action plumbing, but the Fibonacci sequence itself is computed in Rattle,
// which pushes each value here one at a time (that publishes feedback) and then
// calls finish to complete the goal. The maths is the node's logic, so it lives
// in Rattle, not here.

#include <stddef.h>
#include <stdlib.h>
#include <string.h>

#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rcl_action/rcl_action.h>
#include <action_msgs/msg/goal_status.h>
#include <example_interfaces/action/fibonacci.h>

#define FIB_CAP 128

struct fib_server {
    rcl_allocator_t allocator;
    rcl_context_t context;
    rcl_node_t node;
    rcl_clock_t clock;
    rcl_action_server_t action_server;
    rcl_wait_set_t wait_set;

    example_interfaces__action__Fibonacci_SendGoal_Request goal_request;
    rcl_action_goal_info_t goal_info;
    rcl_action_goal_handle_t *goal_handle;

    int32_t seq[FIB_CAP];  // the growing sequence; feedback and result point here
    size_t seq_len;

    example_interfaces__action__Fibonacci_FeedbackMessage feedback_msg;
    example_interfaces__action__Fibonacci_GetResult_Response result_response;
    int result_ready;
    int8_t result_status;  // STATUS_SUCCEEDED or STATUS_CANCELED

    rmw_request_id_t pending_header;  // a result request taken before finish
    int have_pending;
};

static void publish_status(struct fib_server *self) {
    rcl_action_goal_status_array_t status =
        rcl_action_get_zero_initialized_goal_status_array();
    if (rcl_action_get_goal_status_array(&self->action_server, &status)
        == RCL_RET_OK) {
        rcl_action_publish_status(&self->action_server, &status.msg);
        rcl_action_goal_status_array_fini(&status);
    }
}

void *ros_fib_server_create(void) {
    struct fib_server *self = calloc(1, sizeof *self);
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
    if (rcl_node_init(&self->node, "rattle_fibonacci_server", "", &self->context,
                      &node_options) != RCL_RET_OK) {
        goto shutdown;
    }

    if (rcl_clock_init(RCL_STEADY_TIME, &self->clock, &self->allocator)
        != RCL_RET_OK) {
        goto node_fini;
    }

    const rosidl_action_type_support_t *type_support =
        ROSIDL_GET_ACTION_TYPE_SUPPORT(example_interfaces, Fibonacci);
    self->action_server = rcl_action_get_zero_initialized_server();
    rcl_action_server_options_t server_options =
        rcl_action_server_get_default_options();
    if (rcl_action_server_init(&self->action_server, &self->node, &self->clock,
                               type_support, "fibonacci", &server_options)
        != RCL_RET_OK) {
        goto clock_fini;
    }

    size_t num_subs, num_guards, num_timers, num_clients, num_services;
    if (rcl_action_server_wait_set_get_num_entities(
            &self->action_server, &num_subs, &num_guards, &num_timers,
            &num_clients, &num_services) != RCL_RET_OK) {
        goto server_fini;
    }
    self->wait_set = rcl_get_zero_initialized_wait_set();
    if (rcl_wait_set_init(&self->wait_set, num_subs, num_guards, num_timers,
                          num_clients, num_services, 0, &self->context,
                          self->allocator) != RCL_RET_OK) {
        goto server_fini;
    }

    // Point the feedback and result sequences at our fixed buffer. We manage it
    // ourselves and never call the rosidl __fini on these, so the buffer is
    // never freed as if it were heap.
    self->feedback_msg.feedback.sequence.data = self->seq;
    self->feedback_msg.feedback.sequence.capacity = FIB_CAP;
    self->result_response.result.sequence.data = self->seq;
    self->result_response.result.sequence.capacity = FIB_CAP;
    return self;

server_fini:
    rcl_action_server_fini(&self->action_server, &self->node);
clock_fini:
    rcl_clock_fini(&self->clock);
node_fini:
    rcl_node_fini(&self->node);
shutdown:
    rcl_shutdown(&self->context);
    rcl_context_fini(&self->context);
free_self:
    free(self);
    return NULL;
}

// Waits up to timeout_ms, servicing the action's traffic. If a new goal
// arrives it is accepted and its `order` (>= 0) is returned, meaning Rattle
// should now compute the sequence. Pending result requests are answered here
// too (immediately if the result is ready, else stashed for finish). Returns
// -1 when nothing needs the caller, -2 on error.
long ros_fib_server_take_goal(void *handle, unsigned long timeout_ms) {
    struct fib_server *self = handle;

    if (rcl_wait_set_clear(&self->wait_set) != RCL_RET_OK) {
        return -2;
    }
    size_t index;
    if (rcl_action_wait_set_add_action_server(&self->wait_set,
                                              &self->action_server, &index)
        != RCL_RET_OK) {
        return -2;
    }

    rcl_ret_t waited = rcl_wait(&self->wait_set, (int64_t)timeout_ms * 1000000);
    if (waited == RCL_RET_TIMEOUT) {
        return -1;
    }
    if (waited != RCL_RET_OK) {
        return -2;
    }

    bool goal_ready = false, cancel_ready = false, result_ready = false,
         goal_expired = false;
    if (rcl_action_server_wait_set_get_entities_ready(
            &self->wait_set, &self->action_server, &goal_ready, &cancel_ready,
            &result_ready, &goal_expired) != RCL_RET_OK) {
        return -2;
    }

    if (result_ready) {
        rmw_request_id_t header;
        example_interfaces__action__Fibonacci_GetResult_Request request;
        memset(&request, 0, sizeof request);
        if (rcl_action_take_result_request(&self->action_server, &header,
                                           &request) == RCL_RET_OK) {
            if (self->result_ready) {
                self->result_response.status = self->result_status;
                rcl_action_send_result_response(&self->action_server, &header,
                                                &self->result_response);
            } else {
                self->pending_header = header;
                self->have_pending = 1;
            }
        }
    }

    if (!goal_ready) {
        return -1;
    }

    rmw_request_id_t header;
    if (rcl_action_take_goal_request(&self->action_server, &header,
                                     &self->goal_request) != RCL_RET_OK) {
        return -1;
    }

    self->goal_info = rcl_action_get_zero_initialized_goal_info();
    memcpy(self->goal_info.goal_id.uuid, self->goal_request.goal_id.uuid, 16);

    example_interfaces__action__Fibonacci_SendGoal_Response response;
    memset(&response, 0, sizeof response);
    response.accepted = true;
    if (rcl_action_send_goal_response(&self->action_server, &header, &response)
        != RCL_RET_OK) {
        return -2;
    }

    self->goal_handle =
        rcl_action_accept_new_goal(&self->action_server, &self->goal_info);
    if (self->goal_handle == NULL) {
        return -2;
    }
    if (rcl_action_update_goal_state(self->goal_handle, GOAL_EVENT_EXECUTE)
        != RCL_RET_OK) {
        return -2;
    }
    publish_status(self);

    self->seq_len = 0;
    self->result_ready = 0;
    self->have_pending = 0;
    return self->goal_request.goal.order;
}

// Appends one value to the sequence and publishes it as feedback.
long ros_fib_server_push(void *handle, long long value) {
    struct fib_server *self = handle;
    if (self->seq_len >= FIB_CAP) {
        return -1;
    }
    self->seq[self->seq_len++] = (int32_t)value;
    self->feedback_msg.feedback.sequence.size = self->seq_len;
    memcpy(self->feedback_msg.goal_id.uuid, self->goal_info.goal_id.uuid, 16);
    if (rcl_action_publish_feedback(&self->action_server, &self->feedback_msg)
        != RCL_RET_OK) {
        return -1;
    }
    return 0;
}

// Marks the goal succeeded and caches its result (the whole sequence). If the
// client's result request already arrived, answers it now.
long ros_fib_server_finish(void *handle) {
    struct fib_server *self = handle;
    if (rcl_action_update_goal_state(self->goal_handle, GOAL_EVENT_SUCCEED)
        != RCL_RET_OK) {
        return -1;
    }
    publish_status(self);
    self->result_response.result.sequence.size = self->seq_len;
    self->result_ready = 1;
    self->result_status = action_msgs__msg__GoalStatus__STATUS_SUCCEEDED;
    if (self->have_pending) {
        self->result_response.status = self->result_status;
        rcl_action_send_result_response(&self->action_server,
                                        &self->pending_header,
                                        &self->result_response);
        self->have_pending = 0;
    }
    return 0;
}

// Non-blocking poll for a cancel request. If a client has asked to cancel this
// goal and rcl accepts it, moves the goal to CANCELING, answers the cancel
// service, republishes status, and returns 1 (Rattle should stop computing and
// call finish_canceled). A result request arriving in the same wake is stashed
// as usual. Returns 0 when there is no accepted cancel, -1 on error.
long ros_fib_server_check_cancel(void *handle) {
    struct fib_server *self = handle;

    if (rcl_wait_set_clear(&self->wait_set) != RCL_RET_OK) {
        return -1;
    }
    size_t index;
    if (rcl_action_wait_set_add_action_server(&self->wait_set,
                                              &self->action_server, &index)
        != RCL_RET_OK) {
        return -1;
    }
    rcl_ret_t waited = rcl_wait(&self->wait_set, 0);  // non-blocking poll
    if (waited == RCL_RET_TIMEOUT) {
        return 0;
    }
    if (waited != RCL_RET_OK) {
        return -1;
    }

    bool goal_ready = false, cancel_ready = false, result_ready = false,
         goal_expired = false;
    if (rcl_action_server_wait_set_get_entities_ready(
            &self->wait_set, &self->action_server, &goal_ready, &cancel_ready,
            &result_ready, &goal_expired) != RCL_RET_OK) {
        return -1;
    }

    // Stash a result request that happens to arrive now, same as take_goal.
    if (result_ready) {
        rmw_request_id_t header;
        example_interfaces__action__Fibonacci_GetResult_Request request;
        memset(&request, 0, sizeof request);
        if (rcl_action_take_result_request(&self->action_server, &header,
                                           &request) == RCL_RET_OK) {
            if (self->result_ready) {
                self->result_response.status = self->result_status;
                rcl_action_send_result_response(&self->action_server, &header,
                                                &self->result_response);
            } else {
                self->pending_header = header;
                self->have_pending = 1;
            }
        }
    }

    if (!cancel_ready) {
        return 0;
    }

    rmw_request_id_t header;
    rcl_action_cancel_request_t cancel_request;
    memset(&cancel_request, 0, sizeof cancel_request);
    if (rcl_action_take_cancel_request(&self->action_server, &header,
                                       &cancel_request) != RCL_RET_OK) {
        return 0;
    }

    rcl_action_cancel_response_t cancel_response =
        rcl_action_get_zero_initialized_cancel_response();
    if (rcl_action_process_cancel_request(&self->action_server, &cancel_request,
                                          &cancel_response) != RCL_RET_OK) {
        rcl_action_cancel_response_fini(&cancel_response);
        return -1;
    }
    // process_cancel_request lists the goals it is willing to cancel, but it
    // does not move the state machine: we must transition the goal ourselves
    // (EXECUTING -> CANCELING) before acknowledging the cancel service.
    int accepted = cancel_response.msg.goals_canceling.size > 0;
    if (accepted) {
        if (rcl_action_update_goal_state(self->goal_handle,
                                         GOAL_EVENT_CANCEL_GOAL) != RCL_RET_OK) {
            rcl_action_cancel_response_fini(&cancel_response);
            return -1;
        }
    }
    rcl_action_send_cancel_response(&self->action_server, &header,
                                    &cancel_response);
    rcl_action_cancel_response_fini(&cancel_response);

    if (accepted) {
        publish_status(self);
        return 1;
    }
    return 0;
}

// Marks a CANCELING goal CANCELED and caches the partial sequence as its
// result with status CANCELED. Mirrors finish, but for the cancel path.
long ros_fib_server_finish_canceled(void *handle) {
    struct fib_server *self = handle;
    if (rcl_action_update_goal_state(self->goal_handle, GOAL_EVENT_CANCELED)
        != RCL_RET_OK) {
        return -1;
    }
    publish_status(self);
    self->result_response.result.sequence.size = self->seq_len;
    self->result_ready = 1;
    self->result_status = action_msgs__msg__GoalStatus__STATUS_CANCELED;
    if (self->have_pending) {
        self->result_response.status = self->result_status;
        rcl_action_send_result_response(&self->action_server,
                                        &self->pending_header,
                                        &self->result_response);
        self->have_pending = 0;
    }
    return 0;
}

void ros_fib_server_destroy(void *handle) {
    struct fib_server *self = handle;
    if (self == NULL) {
        return;
    }
    // The feedback/result sequences point at self->seq, not heap, so do not
    // rosidl-__fini them; just drop the rcl entities and the handle.
    rcl_wait_set_fini(&self->wait_set);
    rcl_action_server_fini(&self->action_server, &self->node);
    rcl_clock_fini(&self->clock);
    rcl_node_fini(&self->node);
    rcl_shutdown(&self->context);
    rcl_context_fini(&self->context);
    free(self);
}
