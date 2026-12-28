"""Drives the Rattle velocity limiter node with a stock rclpy node and checks what it publishes.

Run by run.sh, which starts the limiter first (vel_limiter/test/run.sh OUTPUT_FOLDER). Publishes geometry_msgs/Twist on cmd_vel_raw in phases and records every
Twist the limiter publishes on cmd_vel. Prints one line per check and exits 0 only if all pass.
"""
import json
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node

LIMIT_LINEAR = 0.5
LIMIT_ANGULAR = 1.0


class Driver(Node):
    def __init__(self):
        super().__init__("vel_limiter_check")
        self.pub = self.create_publisher(Twist, "cmd_vel_raw", 10)
        self.sub = self.create_subscription(Twist, "cmd_vel", self.heard, 50)
        self.out = []  # (time, phase, linear.x, angular.z, sum of |other four fields|)
        self.phase = "start"

    def heard(self, msg):
        other = abs(msg.linear.y) + abs(msg.linear.z) + abs(msg.angular.x) + abs(msg.angular.y)
        self.out.append((time.monotonic(), self.phase, msg.linear.x, msg.angular.z, other))

    def spin_for(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.01)

    def send(self, linear, angular):
        msg = Twist()
        msg.linear.x = linear
        msg.angular.z = angular
        self.pub.publish(msg)

    def stream(self, phase, linear, angular, seconds):
        self.phase = phase
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.send(linear, angular)
            self.spin_for(0.1)

    def silence(self, phase, seconds):
        self.phase = phase
        self.spin_for(seconds)


def main():
    rclpy.init()
    d = Driver()
    # Wait until the limiter is matched in both directions.
    end = time.monotonic() + 10
    while time.monotonic() < end and (d.pub.get_subscription_count() == 0 or not d.out):
        d.spin_for(0.1)
    matched = d.pub.get_subscription_count() > 0 and bool(d.out)

    d.silence("A-silent-start", 1.0)
    d.stream("B-inside", 0.3, 0.4, 1.5)
    d.stream("C-over", 0.8, -2.5, 1.5)
    d.silence("D-silence", 1.5)
    d.stream("E-nan", float("nan"), 0.1, 1.0)
    d.stream("F-huge", 1e300, -1e300, 1.5)
    d.silence("G-silence", 1.2)
    d.stream("H-infinite", 0.2, float("inf"), 1.0)
    d.phase = "I-single"
    d.send(-0.2, 0.0)
    d.spin_for(1.5)
    d.phase = "end"

    out = d.out

    def of(phase):
        return [(lin, ang) for (_, p, lin, ang, _) in out if p == phase]

    def tail(phase, skip):
        return of(phase)[skip:]

    checks = []

    def check(name, ok, detail=""):
        checks.append((name, bool(ok), detail))

    check("matched with the limiter", matched)
    check("VL-1 no output beyond the limits, whole run",
          all(abs(lin) <= LIMIT_LINEAR and abs(ang) <= LIMIT_ANGULAR for (_, _, lin, ang, _) in out),
          f"{len(out)} outputs, max |linear| {max(abs(o[2]) for o in out)}, max |angular| {max(abs(o[3]) for o in out)}")
    check("the four other fields are zero, whole run", all(o[4] == 0.0 for o in out))
    check("A: zero before any command", all(o == (0.0, 0.0) for o in of("A-silent-start")), f"{len(of('A-silent-start'))} outputs")
    check("VL-2 B: 0.3 m/s, 0.4 rad/s sent unchanged", tail("B-inside", 3) and all(o == (0.3, 0.4) for o in tail("B-inside", 3)),
          f"{len(tail('B-inside', 3))} outputs after the first three")
    check("VL-1 C: 0.8, -2.5 held at 0.5, -1.0", tail("C-over", 3) and all(o == (0.5, -1.0) for o in tail("C-over", 3)),
          f"{len(tail('C-over', 3))} outputs after the first three")
    check("VL-3 D: zero after the commands stop", tail("D-silence", 8) and all(o == (0.0, 0.0) for o in tail("D-silence", 8)),
          f"{len(tail('D-silence', 8))} outputs after the first eight")
    held = [o for o in of("D-silence") if o != (0.0, 0.0)]
    check("D: the last command is held for at most 6 cycles", len(held) <= 6, f"held for {len(held)} outputs")
    check("E: a NaN command is refused, output stays zero", of("E-nan") and all(o == (0.0, 0.0) for o in of("E-nan")), f"{len(of('E-nan'))} outputs")
    check("VL-1 F: 1e300, -1e300 held at 0.5, -1.0", tail("F-huge", 3) and all(o == (0.5, -1.0) for o in tail("F-huge", 3)),
          f"{len(tail('F-huge', 3))} outputs after the first three")
    check("H: an infinite turn rate is refused, output stays zero", tail("H-infinite", 1) and all(o == (0.0, 0.0) for o in tail("H-infinite", 1)),
          f"{len(of('H-infinite'))} outputs")
    single = [o for (_, p, lin, ang, _) in out if p == "I-single" for o in [(lin, ang)] if o != (0.0, 0.0)]
    check("VL-3 I: one command is sent for exactly 6 cycles, then zero",
          len(single) == 6 and all(o == (-0.2, 0.0) for o in single) and of("I-single")[-1] == (0.0, 0.0), f"sent {len(single)} times")
    span = out[-1][0] - out[0][0]
    rate = (len(out) - 1) / span if span > 0 else 0.0
    check("about ten outputs a second", 9.5 <= rate <= 10.5, f"{rate:.2f} Hz over {span:.1f} s")

    for name, ok, detail in checks:
        print(("PASS  " if ok else "FAIL  ") + name + (f"  [{detail}]" if detail else ""))
    if len(sys.argv) > 1:
        with open(sys.argv[1], "w") as f:
            json.dump({"checks": [{"name": n, "pass": ok, "detail": det} for n, ok, det in checks],
                       "outputs": [{"phase": p, "linear_x": lin, "angular_z": ang} for (_, p, lin, ang, _) in out]}, f, indent=1)
    d.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if all(ok for _, ok, _ in checks) else 1)


main()
