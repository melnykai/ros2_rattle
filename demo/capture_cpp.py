"""Capture the Rattle cpp_talker + cpp_listener (the no-timer port of
demo_nodes_cpp) for demo-cpp.gif. Run with ROS sourced, from ros/:

    python3 -I demo/capture_cpp.py && python3 -I demo/render_cpp.py
"""
import json, os, subprocess, threading, time

HERE = os.path.dirname(os.path.abspath(__file__))
BASE = os.path.join(HERE, "..", "bazel-bin")
OUT = os.path.join(HERE, "cpp_events.jsonl")
DURATION = 11.0

events = []
lock = threading.Lock()
t0 = time.monotonic()

def reader(proc, which):
    for raw in proc.stdout:
        with lock:
            events.append([round(time.monotonic() - t0, 3), which, raw.rstrip("\n")])

def start(pkg):
    return subprocess.Popen(["stdbuf", "-oL", os.path.join(BASE, pkg, pkg)],
                            stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                            text=True, bufsize=1)

talker, listener = start("cpp_talker"), start("cpp_listener")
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
