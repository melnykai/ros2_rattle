import json, subprocess, threading, time

LIB = "/opt/ros/lyrical/lib/demo_nodes_cpp"
import os
OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "stock_events.jsonl")
DURATION = 11.0

events = []
lock = threading.Lock()
t0 = time.monotonic()

def reader(proc, which):
    for raw in proc.stdout:
        with lock:
            events.append([round(time.monotonic() - t0, 3), which, raw.rstrip("\n")])

def start(exe):
    return subprocess.Popen(["stdbuf", "-oL", "-eL", f"{LIB}/{exe}"],
                            stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                            text=True, bufsize=1)

talker = start("talker")
listener = start("listener")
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
    for e in events[:6]:
        print(e)
