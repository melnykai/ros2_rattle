# A ROS 2 talker (and listener) node in Rattle

[![License: Apache 2.0](https://img.shields.io/badge/License-Apache_2.0-blue.svg)](LICENSE)

A minimal ROS 2 **talker**: it publishes a `std_msgs/msg/String` on the topic
`chatter` once a second. "Done" means that, with the node running,
`ros2 topic echo /chatter` in a second terminal shows its messages. A matching
**listener** (subscriber) is the stretch goal. Both work (confirmed
2026-12-21).

Nobody has done this before. This folder is the first attempt.

![The Rattle talker and listener running: the talker publishes "Hello, Rattle! N" on /chatter once a second and the Rattle listener prints "I heard: Hello, Rattle! N".](demo.gif)

The GIF above is a real run of the two Rattle nodes (left: talker, right:
listener). To regenerate it: `python3 -I demo/capture.py` (with ROS sourced and
both binaries built) records their timestamped output, then
`python3 -I demo/render.py` draws `demo.gif`.

## How it is built

Rattle has no `#[link]`, no C macros, and a narrow set of FFI types, so a ROS
node cannot talk to rcl directly. The work is split the same way for each node:

- **`talker/shim.c`** — a thin C shim over the ROS 2 C client library (rcl).
  Three flat functions: `ros_talker_create`, `ros_talker_publish`,
  `ros_talker_destroy`. Every ROS struct stays on the C side, behind one
  opaque `void *` handle. **`listener/shim.c`** is the mirror:
  `ros_listener_create`, `ros_listener_take` (wait on a wait set, then
  `rcl_take`), `ros_listener_destroy`.
- **`talker/src/main.rt`** — the Rattle program. It declares those functions
  in an `unsafe extern "C"` block and holds `main` and the publish loop (one
  message a second, built with `format!`, sent as a byte slice).
  **`listener/src/main.rt`** holds the receive loop (print each message).
- **`talker/BUILD.bazel`** — a `rattle_binary` with `cc_deps = [":shim"]` and
  `proved = False` (an unproved build). Bazel links the shim, the ROS
  libraries and libc into an image and joins the Rattle program to it, the
  same mechanism as `rattle/rattle/tests/ffi/called`. The shim itself is
  compiled in a **genrule** (into a static archive handed to `cc_import`),
  because Bazel's normal `cc_*` compile actions reject the absolute
  `/opt/ros/...` include paths as "outside the execution root".

This is an **unproved** build: it proves nothing, and `main` is
`#[unconfined]` (it prints and calls foreign code).

## Prerequisites

- The Rattle compiler, already built at `../rattle/rattle/build/rattle`.
- Bazel 9.3.1 (bazelisk is on `PATH` as set up for `tutorial/examples`).
- **ROS 2 Lyrical Luth**, the distribution for Ubuntu 26.04, installed under
  `/opt/ros/lyrical` (see "Installing ROS 2" below). `ros-lyrical-ros-base`
  is enough: it brings rcl, a default middleware (rmw) and `std_msgs`.

## Build

From this `ros/` folder:

```sh
bazel build //talker:talker //listener:listener \
            //cpp_talker:cpp_talker //cpp_listener:cpp_listener \
            //add_server:add_server //add_client:add_client \
            //fib_server:fib_server //fib_client:fib_client \
            //vel_limiter:vel_limiter
```

The built programs are at `bazel-bin/talker/talker`,
`bazel-bin/listener/listener`, the `cpp_*` ports under `bazel-bin/cpp_*/` (see
"A Rattle port of the C++ demo" below), the service pair under
`bazel-bin/add_server/` and `bazel-bin/add_client/` (see "A service" below),
the action pair under `bazel-bin/fib_server/` and `bazel-bin/fib_client/`
(see "An action" below), and the velocity limiter at
`bazel-bin/vel_limiter/vel_limiter` (see "A velocity limiter" below).

## Build status

[![build](https://github.com/melnykai/ros2_rattle/actions/workflows/build.yml/badge.svg)](https://github.com/melnykai/ros2_rattle/actions/workflows/build.yml)

CI runs on a **self-hosted runner**, because the build needs the prebuilt
Rattle compiler and a full ROS 2 install — neither is reproducible on a stock
GitHub-hosted runner. The [`build`](.github/workflows/build.yml) workflow builds
all nine nodes on every push to `main` (and on manual dispatch), then
**smoke-runs seven exchanges** — the `std_msgs` talker → listener, the same pair
with TRANSIENT_LOCAL durability and a **late listener**, the `cpp_*`
port talker → listener, the `AddTwoInts` service server → client, the
`Fibonacci` action server → client, that same action **cancelled mid-goal**,
and the velocity limiter driven by a stock `rclpy` node
— starting the nodes and confirming the far
end actually receives what the near end sent (each pinned to its own
`ROS_DOMAIN_ID` and to `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, so they cannot
disturb each other or other ROS traffic). The older `ROS_LOCALHOST_ONLY=1` has
no effect on ROS 2 Lyrical: a talker started with it was still heard from
another network address. It is deliberately **push-only**: there is no
`pull_request` trigger, and the repo
requires approval for all external contributors, so no fork can run code on the
runner's machine. See [Self-hosted CI](#self-hosted-ci) for how the runner is
set up.

The nine nodes are **unproved** builds (`proved = False`) — they compile and
link, and that proves nothing. Two small crates are proved separately and
outside CI: `add_logic` (see "The first proved function") and `vel_logic` (see
"A velocity limiter"). CI builds all nine nodes and smoke-runs the seven
exchanges above, each on its own ROS domain. Interop against the *stock* ROS 2 tooling was
additionally verified by hand (it depends on separately launched external nodes
and stays out of CI). Last manual interop verification **2026-12-22**:

| Target | CI build | Run |
| --- | --- | --- |
| `//talker:talker` | ✅ | ✅ CI: talker → listener round-trip |
| `//listener:listener` | ✅ | ✅ CI: talker → listener round-trip |
| `//cpp_talker:cpp_talker` | ✅ | ✅ CI round-trip; by hand vs stock C++ listener |
| `//cpp_listener:cpp_listener` | ✅ | ✅ CI round-trip; by hand vs stock C++ talker |
| `//add_server:add_server` | ✅ | ✅ CI service; by hand vs stock C++ client |
| `//add_client:add_client` | ✅ | ✅ CI service; by hand vs stock C++ server |
| `//fib_server:fib_server` | ✅ | ✅ CI action + cancel; by hand vs `ros2 action send_goal` (incl. Ctrl-C cancel) |
| `//fib_client:fib_client` | ✅ | ✅ CI action: feedback + result, and cancel path |
| `//vel_limiter:vel_limiter` | ✅ | ✅ CI: 13 checks by a stock `rclpy` node; by hand vs `ros2 topic pub` and `echo` |

Toolchain: Rattle compiler at `../rattle/rattle/build/rattle`, Bazel 9.3.1,
ROS 2 Lyrical Luth on Ubuntu 26.04 (`x86_64`).

## Run

The ROS environment must be sourced in **both** terminals. The shim finds its
directly-linked libraries by rpath, but ROS loads the middleware (rmw) and the
message type support by `dlopen` at run time, and that needs the variables
`setup.bash` sets (`AMENT_PREFIX_PATH`, `LD_LIBRARY_PATH`, …).

Terminal 1 — the talker:

```sh
source /opt/ros/lyrical/setup.bash
./bazel-bin/talker/talker
```

Terminal 2 — watch the topic:

```sh
source /opt/ros/lyrical/setup.bash
ros2 topic echo /chatter
```

Expected: `data: Hello, Rattle! 0`, then `1`, `2`, … one a second. Confirmed
working on 2026-12-21 (see `../Memory/ros-talker.md` for the exact output).

The talker runs until Ctrl-C, as a normal ROS 2 talker does. To make it
publish a fixed number of messages and then shut ROS down cleanly and return,
set `LIMIT` in `talker/src/main.rt` to that number and rebuild.

### A note on the stack

`talker/BUILD.bazel` sets `foreign_stack = "2097152"` (2 MiB). Foreign code
(rcl and the DDS middleware) runs on the caller's stack, and for `main` that
room is carved from `ulimit -s` (8 MiB by default). The first version used
8 MiB, which left no room for Rattle's own frames, so the program trapped
(SIGTRAP) before `main`. 2 MiB runs fine at the default `ulimit -s`; if a
deeper ROS call ever faults at the stack guard, raise `foreign_stack` **and**
`ulimit -s` together.

## The listener

The listener subscribes to `chatter` and prints what it receives. To see the
two Rattle nodes talk to each other, run the talker in one terminal (as above)
and the listener in another:

```sh
source /opt/ros/lyrical/setup.bash
./bazel-bin/listener/listener
```

Expected, once the talker is running: `I heard: Hello, Rattle! 1`, then `2`,
`3`, … Because it speaks ordinary `std_msgs/msg/String` on `chatter`, it should
interoperate with any other ROS 2 talker (e.g. `ros2 topic pub /chatter
std_msgs/msg/String ...`), though only the Rattle-talker ↔ Rattle-listener pair
was tested here. Like the talker, it runs until Ctrl-C; set its own `LIMIT` to
stop after N messages.

## The first message, discovery and QoS

In the GIF the listener's first line is `Hello, Rattle! 1`, not `0`. Message 0
is published ~30 ms after start, before the publisher and subscriber have
finished DDS **discovery** (the matching handshake), and the default QoS
durability is **VOLATILE** — the publisher keeps nothing for a reader that
matches later — so message 0 is gone. This is not Rattle-specific: a stock
`ros2 topic echo` started at the same time misses it too.

The stock `demo_nodes_cpp` talker/listener do **not** drop their first message
— but only because that talker publishes on a 1-second timer, so its first
publish lands at t≈1 s, after discovery has completed:

![The stock demo_nodes_cpp talker and listener: the listener hears Hello World 1, 2, 3 with nothing dropped, because the talker's first publish is delayed ~1 s by its timer.](demo-stock.gif)

So the fix, if you want message 0 delivered, is any of: publish the first
message on a short delay / after a subscriber appears
(`rcl_publisher_get_subscription_count`); or use **TRANSIENT_LOCAL** durability
on both the publisher and the subscriber. The publisher then keeps the samples
in its history, and a subscriber that matches later still gets them. Both
sides have to ask for it: a subscriber left at the default VOLATILE gets
nothing old, even from a TRANSIENT_LOCAL publisher. By default this node
keeps the faithful minimal behaviour (immediate publish, default QoS); the
durability can be switched at start, see "Choosing durability" below. The stock
GIF is reproducible the same way as the Rattle one, with
`demo/capture_stock.py` and `demo/render_stock.py`.

A subtlety worth stating: starting the **subscriber first does not help**.
Matching only begins when the *publisher* is created, so a publisher that
publishes immediately drops its first sample even to a subscriber that has been
up for seconds. Only delaying the first publish (or TRANSIENT_LOCAL on both
sides) fixes it.

### Choosing durability: `CHATTER_DURABILITY`

The Rattle talker and listener read one environment variable at start. With
`CHATTER_DURABILITY=transient_local` the node asks for TRANSIENT_LOCAL
durability; with anything else, or nothing, it stays VOLATILE. The Rattle
program reads the variable and passes the choice to the C shim, which sets it
in the publisher's or subscription's QoS.

```sh
CHATTER_DURABILITY=transient_local ./bazel-bin/talker/talker
CHATTER_DURABILITY=transient_local ./bazel-bin/listener/listener   # even started later, hears from 0
```

What the listener hears first, for the four combinations (talker counts from 0,
one message a second; run on 2026-12-26):

| Talker | Listener | Listener started 2 s before | Listener started 3 s after |
| --- | --- | --- | --- |
| VOLATILE | VOLATILE | message 1 | message 4 |
| TRANSIENT_LOCAL | VOLATILE | message 1 | message 4 |
| TRANSIENT_LOCAL | TRANSIENT_LOCAL | **message 0** | **message 0** |
| VOLATILE | TRANSIENT_LOCAL | nothing, ever | nothing, ever |

Only TRANSIENT_LOCAL on both sides delivers message 0. The last row is the one
to watch for: a TRANSIENT_LOCAL subscription does not match a VOLATILE
publisher at all, so nothing arrives, and these nodes print no warning,
because bare rcl installs no handler for the QoS-mismatch event. The stock
tools do warn: `ros2 topic echo --qos-durability transient_local` against the
VOLATILE Rattle talker prints "New publisher discovered on topic '/chatter',
offering incompatible QoS. No messages will be received from it. Last
incompatible policy: DURABILITY".

The setting works against the stock tools in both directions: a late
`ros2 topic echo --qos-durability transient_local` gets the Rattle talker's
messages from 0, and a late Rattle listener gets the message that a
TRANSIENT_LOCAL `ros2 topic pub` kept. The publisher keeps up to 10 messages
(the default history depth), so a listener that joins much later gets the
last 10, not all of them. Only `talker` and `listener` have the switch; the
`cpp_*` port does not.

## A Rattle port of the C++ demo (no timer)

To make the comparison exact, `cpp_talker/` and `cpp_listener/` are a Rattle
re-implementation of the stock `demo_nodes_cpp` talker/listener: same topic
`chatter`, same message type `example_interfaces/msg/String`, same text
`Hello World: N` — so they are drop-in replacements and interoperate with the
C++ nodes in either direction. The one difference is that the C++ talker
publishes on a 1-second timer, while `cpp_talker` runs a plain loop with **no
timer** and publishes immediately. The result is the first-message drop:

![The Rattle port of demo_nodes_cpp with no timer: the talker publishes Hello World 1..5, the listener hears 2..5 — message 1 is dropped because it is sent before a subscriber is matched.](demo-cpp.gif)

For comparison, the stock C++ `demo_nodes_cpp` (same output, drawn the same
way) — its 1-second timer delays the first publish until after discovery, so
the listener starts at **1** and nothing is dropped:

![The stock C++ demo_nodes_cpp talker and listener: with the 1-second timer the listener hears Hello World 1, 2, 3, 4 — nothing dropped.](demo-cpp-stock.gif)

So the two GIFs differ only by the timer: `demo-cpp.gif` (Rattle, no timer)
starts at 2, `demo-cpp-stock.gif` (C++, timer) starts at 1.

```sh
source /opt/ros/lyrical/setup.bash
./bazel-bin/cpp_talker/cpp_talker        # publishes Hello World: 1, 2, 3, …
./bazel-bin/cpp_listener/cpp_listener    # in another terminal; hears 2, 3, 4, …
```

Verified both directions: `cpp_talker` → stock `ros2 run demo_nodes_cpp
listener` drops message 1 the same way, and stock `demo_nodes_cpp talker`
(timer) → `cpp_listener` drops nothing. `cpp_talker` has a
`WAIT_FOR_SUBSCRIBER` constant (default `false`) that, when `true`, waits for a
matched subscriber before the first publish — which is what the C++ timer buys,
and it delivers `Hello World: 1`. GIFs reproducible with `demo/capture_cpp.py`
+ `demo/render_cpp.py` (Rattle port) and `demo/capture_stock.py` +
`demo/render_cpp_stock.py` (the stock C++ counterpart).

## A service: AddTwoInts (request/reply)

Beyond topics, ROS 2's other everyday pattern is the **service** — a
request/reply call. `add_server` and `add_client` implement
`example_interfaces/srv/AddTwoInts` on the service name `add_two_ints`: the
client sends two integers, the server adds them and replies with the sum.

![The Rattle AddTwoInts service: add_client sends (2,3), (10,20), (-4,9) and prints 5, 30, 5; add_server prints each "add: a + b = sum".](demo-service.gif)

Same shape as the talker: the C shim (`add_server/shim.c`,
`add_client/shim.c`) wraps rcl's service and client APIs behind opaque handles
and plain-scalar functions, and the Rattle program holds the loop. The point of
the exercise is that the **server does the addition in Rattle** — the shim hands
it the two operands, Rattle computes the sum, and only then does the shim send
the reply. When the sum fits in an `int64`, the proved function `add_two`
computes it (see "The first proved function" below). When it does not, the
server uses `a.wrapping_add(b)`, wrapping to match the C service's `int64`
overflow rather than trapping. The client is synchronous: one call sends a
request and blocks for its response.

Run them in two terminals (ROS sourced in both):

```sh
./bazel-bin/add_server/add_server     # prints: rattle_add_server: ready on /add_two_ints
./bazel-bin/add_client/add_client     # prints: 2 + 3 = 5 / 10 + 20 = 30 / -4 + 9 = 5
```

Both are wire-compatible with the stock nodes, verified both directions:
`add_client` against `ros2 run demo_nodes_cpp add_two_ints_server`, and
`add_server` against `ros2 run demo_nodes_cpp add_two_ints_client`. You can also
call the Rattle server by hand:

```sh
ros2 service call /add_two_ints example_interfaces/srv/AddTwoInts "{a: 2, b: 3}"
```

GIF reproducible with `demo/capture_service.py` + `demo/render_service.py`.

### The first proved function: `add_two`

The crate `add_logic/` holds one function. It was the first proved code in
this repository (the second is the logic of the velocity limiter, below):

```rust
#[total]
pub fn add_two(a: i64, b: i64) -> i64
    requires { (pos (2 ^ 63) +ℤ a +ℤ b ≥ℤ pos 0) × (a +ℤ b ≤ℤ pos (2 ^ 63 - 1)) }
    ensures { result ≡ a +ℤ b }
{
    a + b
}
```

Read it as: given that the mathematical sum of `a` and `b` fits in an `i64`
(`requires`), the result is exactly that sum (`ensures`), and `#[total]` adds
that the function always finishes and never panics. Building the crate makes
the prover check this for every pair of inputs that meets the condition.
`add_server` calls `add_two` for every request whose sum fits.

What this does **not** cover:

- **The guard.** `sum_fits` in `add_server/src/main.rt` decides at run time
  whether the condition holds. It is ordinary unproved code, and the prover
  does not check that the call meets `add_two`'s `requires`, because
  `add_server` is an unproved build.
- **Everything else in the node:** the serve loop, the wrap-around path, the C
  shim, rcl and the middleware.
- **CI.** The workflow builds `add_server`, which links `add_logic`'s code and
  runs no proof. An unproved program never proves the crates below it.

To run the proof yourself:

```sh
bazel build //add_logic      # proves add_two; do not use //... on a small machine
```

The first proved build on a machine compiles the prover's own support code and
wanted most of 32 GiB of memory here, so the proof was run by hand on a second
machine with that support already built, on 2026-12-23, against the same two
files (`add_logic/src/lib.rt`, `add_logic/proofs/Lib.antt`). There the build
passed, and a control with the contract changed to `a +ℤ b +ℤ 1` failed, as it
should.

## An action: Fibonacci (long-running goal)

ROS 2's third core pattern is the **action** — a long-running goal that streams
feedback and ends with a result. It is the most involved: under one action name,
`rcl_action` runs a goal service, a result service and a cancel service, plus
feedback and status publishers. `fib_server` and `fib_client` implement
`example_interfaces/action/Fibonacci` on the action name `fibonacci`: the client
asks for an `order`, the server produces that many Fibonacci numbers, publishing
the growing sequence as feedback and returning it as the result.

![The Rattle Fibonacci action: fib_client requests order 10, prints feedback growing 0, 0 1, 0 1 1, ... up to the full sequence, then the result 0 1 1 2 3 5 8 13 21 34.](demo-fib.gif)

As before, the C shim (`fib_server/shim.c`, `fib_client/shim.c`) wraps all of
`rcl_action` behind opaque handles and plain-scalar steps, and the Rattle
program holds the loop. The server **computes the sequence in Rattle**, pushing
each value (which publishes feedback) 300 ms apart so the goal behaves like real
work, then completing the goal with the result. The client sends a goal, waits
for it to be accepted, then spins — printing each feedback and finally the
result.

Run them in two terminals (ROS sourced in both):

```sh
./bazel-bin/fib_server/fib_server     # prints: rattle_fibonacci_server: ready on /fibonacci
./bazel-bin/fib_client/fib_client     # feedback growing, then: result (SUCCEEDED): 0 1 1 2 3 ...
```

The server is wire-compatible with the stock tooling — a plain
`ros2 action send_goal` drives it and reports `SUCCEEDED`:

```sh
ros2 action send_goal /fibonacci example_interfaces/action/Fibonacci "{order: 10}" --feedback
```

### Cancelling a goal

An action goal can be stopped partway. Between Fibonacci steps the server polls
for a cancel request (non-blocking); if it accepts one, it moves the goal
`EXECUTING → CANCELING → CANCELED` and returns the **partial** sequence with a
`CANCELED` status instead of `SUCCEEDED`. The client can ask to cancel after a
set number of feedback messages by setting `FIB_CANCEL_AFTER`:

```sh
FIB_CANCEL_AFTER=5 ./bazel-bin/fib_client/fib_client
# feedback grows to five, then:
#   requesting cancel after 5 feedback messages
#   cancel accepted by server
#   result (CANCELED): 0 1 1 2 3
# and the server prints: goal canceled: returned 5 numbers
```

![The Rattle Fibonacci action cancelled mid-goal: feedback grows to 0 1 1 2 3, the client requests a cancel, the server accepts it, and the client prints result (CANCELED): 0 1 1 2 3.](demo-fib-cancel.gif)

This is wire-compatible too: interrupting a stock `ros2 action send_goal
--feedback` (Ctrl-C) issues a real cancel that the Rattle server honours,
returning the partial sequence it had produced so far.

GIFs reproducible with `demo/capture_fib.py` + `demo/render_fib.py` (set
`FIB_CANCEL_AFTER` for the cancel one).

## A velocity limiter: the logic is proved

`vel_limiter` is the first node here whose decisions are made by proved code.
It reads `geometry_msgs/msg/Twist` commands on `cmd_vel_raw` and publishes a
`Twist` on `cmd_vel` ten times a second, as a node between a planner or a
joystick and a motor driver would. Four requirements:

| | Requirement |
| --- | --- |
| **VL-1** | The speed sent never exceeds the limit, in either direction: 0.5 m/s for `linear.x`, 1 rad/s for `angular.z`. |
| **VL-2** | A command inside the limit is sent unchanged. |
| **VL-3** | When no valid command has arrived for more than 5 cycles (0.5 s), the speed sent is zero. |
| **VL-4** | Once the limiter has timed out, it stays timed out until a valid command arrives. |

The crate `vel_logic/` states them as contracts on three functions. They work
in whole numbers: millimetres per second, milliradians per second, and an
`age` counted in cycles since the last valid command. This is the one for the
linear speed:

```rust
#[total]
pub fn safe_linear(cmd: i64, age: i64) -> i64
    ensures {
        (result ≤ℤ pos 500)
        × (result +ℤ pos 500 ≥ℤ pos 0)
        × ((pos 5 <ℤ age) → (result ≡ pos 0))
        × ((age ≤ℤ pos 5) → (cmd ≤ℤ pos 500) → (cmd +ℤ pos 500 ≥ℤ pos 0) → (result ≡ cmd))
    }
{
    if age > MAX_AGE {
        0
    } else {
        clamp(cmd, LIMIT_LINEAR)
    }
}
```

Read the four lines of `ensures` as: the result is at most 500; it is at least
-500; if the age is more than 5 the result is 0; and if the age is at most 5
and the command is between -500 and 500, the result is the command.
`safe_angular` is the same with 1000, and `next_age` counts the cycles: it
returns 0 when a command arrived, one more when none did, and stops counting
once it is past 5, so it cannot overflow however long the node runs.

Unlike `add_two`, these three functions have **no `requires` clause**. Their
contracts hold for every `i64` the caller can pass, so there is no run-time
guard that the proof depends on, and the unproved node cannot call them
wrongly.

### What is proved, and what isn't

| | |
| --- | --- |
| **Proved** | For every command and every age, as whole numbers: `safe_linear` and `safe_angular` return a value inside the limit (VL-1), return an in-limit command unchanged while the age is at most 5 (VL-2), and return 0 once the age is more than 5 (VL-3). `next_age` keeps a timed-out age timed out until a command arrives (VL-4). None of the three overflows, panics or fails to return. |
| **Tested** | The node as a whole, by a stock `rclpy` node that sends commands and checks every `Twist` published: 13 checks, among them commands of 0.8 m/s, `1e300`, NaN and infinity, and one single command followed by silence. |
| **Not proved** | That the node calls the three functions on every cycle and publishes what they return: `main` and its loop are an unproved build. |
| **Not proved** | The conversion between metres per second (`double`) and whole millimetres per second, in the C shim. A NaN or an infinite command is refused there and counts as no command. |
| **Not proved** | Time. A cycle is 100 ms by the shim's clock, and nothing proves that it is, or that a command arrives at the motor in time. |
| **Not proved** | The C shim, rcl, the middleware, and whatever listens on `cmd_vel`. |

Only `linear.x` and `angular.z` are used. The four other fields of the `Twist`
are published as zero.

### Run it

```sh
source /opt/ros/lyrical/setup.bash
./bazel-bin/vel_limiter/vel_limiter
```

In a second terminal, send a command that is too fast, twenty times:

```sh
ros2 topic pub -r 10 --times 20 /cmd_vel_raw geometry_msgs/msg/Twist \
    "{linear: {x: 0.8}, angular: {z: -2.5}}"
```

The limiter prints, for each command and then once when they stop:

```
in: 800 mm/s, -2500 mrad/s -> out: 500 mm/s, -1000 mrad/s (limited)
no command for more than 5 cycles: sending zero
```

`ros2 topic echo /cmd_vel` in a third terminal shows `x: 0.5` and `z: -1.0`
while the commands arrive, and zeros before and after.

The scripted check starts the node and runs all 13 checks (it needs `rclpy`,
which a ROS 2 desktop install has):

```sh
vel_limiter/test/run.sh /tmp/vel-limiter-check
```

### Run the proof

```sh
bazel build //vel_logic      # proves the three contracts; do not use //... on a small machine
```

As for `add_two`, the proof was run by hand on a second machine that already
had the prover's support code built, on 2026-12-28, against the same two files
(`vel_logic/src/lib.rt`, `vel_logic/proofs/Lib.antt`, compared by SHA-256).
The build passed in 26 seconds; every goal was closed by the `auto` tactic.
Four controls, each with one deliberate fault, were refused, each with the
faulty function named:

| Fault put in | Refused in |
| --- | --- |
| The timeout check removed from `safe_linear` | `safe_linear` |
| `clamp` lets a command above the limit through | `clamp` |
| `next_age` always counts up, so it can overflow | `next_age` |
| The contract of `safe_angular` claims 999 where the code allows 1000 | `safe_angular` |

CI builds the node, which links `vel_logic`'s code and runs no proof.

## Installing ROS 2

Lyrical Luth ships Tier-1 debs for Ubuntu 26.04 (Resolute Raccoon). The
current method uses the `ros2-apt-source` helper package, which installs the
ROS apt key and sources. The `resolute` build is the one for 26.04. These
steps need `sudo`:

```sh
# The Universe repository must be enabled (it already is on this machine).
# The ros2-apt-source .deb (version 1.3.0, resolute) was downloaded to:
#   /tmp/.../scratchpad/ros-aptsrc/ros2-apt-source.deb
# (from github.com/ros-infrastructure/ros-apt-source/releases/tag/1.3.0)
sudo dpkg -i ros2-apt-source.deb
sudo apt update
sudo apt install -y ros-lyrical-ros-base
```

`ros-base` includes the `ros2` command-line tools, so `ros2 topic echo`
works without any extra package. To re-create the .deb if the scratch copy is
gone, download `ros2-apt-source_1.3.0.resolute_all.deb` from the release above.

## Self-hosted CI

The [`build`](.github/workflows/build.yml) workflow targets a self-hosted
runner labelled `self-hosted, linux, x64, ros2`. The runner lives on the
maintainer's machine (the only place the Rattle compiler and ROS 2 are
installed) and runs as an unprivileged user under systemd, started once with:

```sh
cd ~/actions-runner-ros2rattle
# register (one-off; token from the repo's Settings → Actions → Runners)
./config.sh --url https://github.com/melnykai/ros2_rattle \
            --labels self-hosted,linux,x64,ros2 --unattended
# install + start as a service (needs sudo once)
sudo ./svc.sh install && sudo ./svc.sh start
```

Two machine-specific paths are supplied to the job through a `.env` file in the
runner directory, so they stay out of this public repo:

```
RATTLE_DIR=/path/to/rattle/rattle     # the clone, holds build/rattle
ROS_SETUP=/opt/ros/lyrical/setup.bash # sourced before bazel
```

Safety: the runner only ever runs trusted code — the workflow has no
`pull_request` trigger, the repo requires approval for all external
contributors, and the default workflow token is read-only.

## Status

All three of ROS 2's core patterns in Rattle: **topics** (the talker and
listener, plus the timer-less `cpp_*` port of `demo_nodes_cpp`), a **service**
(the `AddTwoInts` `add_server`/`add_client`), and an **action** (the `Fibonacci`
`fib_server`/`fib_client`). All build and run on ROS 2 Lyrical (Ubuntu 26.04),
verified by running the nodes together and against the stock ROS 2 tooling.
A ninth node, the **velocity limiter**, puts proved logic between a command
and a motor driver.
Every node is an **unproved** build. Two crates are proved: `add_logic`
(`add_two`, the addition that `add_server` calls) and `vel_logic` (the three
functions that decide what the velocity limiter sends). Not covered here: QoS beyond durability,
parameters,
and a by-hand (non-Bazel) link.

## License

Licensed under the Apache License, Version 2.0 — see [LICENSE](LICENSE).
Copyright 2026 Artem Melnyk. This is an independent, unofficial project; Rattle
and ROS 2 are the work of their respective authors.
