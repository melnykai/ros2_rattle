"""Capture the Rattle fib_server + fib_client (the Fibonacci action) for
demo-fib.gif. Run with ROS sourced, from ros/:

    python3 -I demo/capture_fib.py && python3 -I demo/render_fib.py

Set FIB_CANCEL_AFTER=N to instead capture the cancel path (the client requests
a cancel after N feedbacks); that writes fib_cancel_events.jsonl, which
render_fib.py turns into demo-fib-cancel.gif:

    FIB_CANCEL_AFTER=5 python3 -I demo/capture_fib.py && FIB_CANCEL_AFTER=5 python3 -I demo/render_fib.py
"""
import json, os, subprocess, threading, time

HERE = os.path.dirname(os.path.abspath(__file__))
BASE = os.path.join(HERE, "..", "bazel-bin")
CANCEL = os.environ.get("FIB_CANCEL_AFTER")
OUT = os.path.join(HERE, "fib_cancel_events.jsonl" if CANCEL else "fib_events.jsonl")

events = []
lock = threading.Lock()
t0 = time.monotonic()

def reader(proc, which):
    for raw in proc.stdout:
        with lock:
            events.append([round(time.monotonic() - t0, 3), which, raw.rstrip("\n")])

def start(pkg, extra_env=None):
    env = dict(os.environ)
    if extra_env:
        env.update(extra_env)
    return subprocess.Popen(["stdbuf", "-oL", os.path.join(BASE, pkg, pkg)],
                            stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                            text=True, bufsize=1, env=env)

server = start("fib_server")
threading.Thread(target=reader, args=(server, "server"), daemon=True).start()
time.sleep(1.5)  # let the server come up and be discoverable

client = start("fib_client", {"FIB_CANCEL_AFTER": CANCEL} if CANCEL else None)
threading.Thread(target=reader, args=(client, "client"), daemon=True).start()
client.wait()           # the client exits after it prints the result
time.sleep(0.4)

server.terminate()
try:
    server.wait(2)
except Exception:
    server.kill()

with lock:
    events.sort(key=lambda e: e[0])
    with open(OUT, "w") as f:
        for e in events:
            f.write(json.dumps(e) + "\n")
print(f"captured {len(events)} events -> {OUT}")
