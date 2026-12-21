"""Capture the talker and listener output, timestamped, for the demo GIF.

Run from a shell that has sourced ROS, e.g. from the `ros/` folder:

    source /opt/ros/lyrical/setup.bash
    python3 -I demo/capture.py        # writes demo/pair_events.jsonl
    python3 -I demo/render.py         # writes demo.gif

Both binaries must already be built (bazel build //talker //listener).
"""
import json, os, subprocess, threading, time

HERE = os.path.dirname(os.path.abspath(__file__))
BASE = os.path.join(HERE, "..", "bazel-bin")
OUT = os.path.join(HERE, "pair_events.jsonl")
DURATION = 11.0

events = []
lock = threading.Lock()
t0 = time.monotonic()

def reader(proc, which):
    for raw in proc.stdout:
        with lock:
            events.append([round(time.monotonic() - t0, 3), which, raw.rstrip("\n")])

# stdbuf -oL forces line buffering: the nodes' stdout is a pipe here, which is
# otherwise block-buffered and would starve the timestamps.
def start(binary):
    return subprocess.Popen(["stdbuf", "-oL", os.path.join(BASE, binary, binary)],
                            stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                            text=True, bufsize=1)

talker, listener = start("talker"), start("listener")
for p, w in ((talker, "talker"), (listener, "listener")):
    threading.Thread(target=reader, args=(p, w), daemon=True).start()

time.sleep(DURATION)
for p in (talker, listener):
    p.terminate()
for p in (talker, listener):
    try:
        p.wait(2)
    except Exception:
        p.kill()

with lock:
    events.sort(key=lambda e: e[0])
    with open(OUT, "w") as f:
        for e in events:
            f.write(json.dumps(e) + "\n")
print(f"captured {len(events)} events -> {OUT}")
