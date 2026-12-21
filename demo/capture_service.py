"""Capture the Rattle add_server + add_client (the AddTwoInts service) for
demo-service.gif. Run with ROS sourced, from ros/:

    python3 -I demo/capture_service.py && python3 -I demo/render_service.py
"""
import json, os, subprocess, threading, time

HERE = os.path.dirname(os.path.abspath(__file__))
BASE = os.path.join(HERE, "..", "bazel-bin")
OUT = os.path.join(HERE, "service_events.jsonl")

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

server = start("add_server")
threading.Thread(target=reader, args=(server, "server"), daemon=True).start()
time.sleep(1.5)  # let the server come up and be discoverable

client = start("add_client")
threading.Thread(target=reader, args=(client, "client"), daemon=True).start()
client.wait()           # the client exits after its three calls
time.sleep(0.6)         # let the server's last reply line land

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
