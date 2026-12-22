"""Render demo/fib_events.jsonl into ros/demo-fib.gif.

With FIB_CANCEL_AFTER set, renders demo/fib_cancel_events.jsonl into
ros/demo-fib-cancel.gif with a cancel-path caption instead.
"""
import json, os
from PIL import Image, ImageDraw, ImageFont

HERE = os.path.dirname(os.path.abspath(__file__))
CANCEL = os.environ.get("FIB_CANCEL_AFTER")
EVENTS = os.path.join(HERE, "fib_cancel_events.jsonl" if CANCEL else "fib_events.jsonl")
OUT = os.path.join(HERE, "..", "demo-fib-cancel.gif" if CANCEL else "demo-fib.gif")
FONT_PATH = "/usr/share/fonts/truetype/dejavu/DejaVuSansMono.ttf"

events = [json.loads(l) for l in open(EVENTS)]
tmax = max(e[0] for e in events)

font = ImageFont.truetype(FONT_PATH, 15)
small = ImageFont.truetype(FONT_PATH, 12)
bb = font.getbbox("M")
CW = bb[2] - bb[0] + 1
LH = 21

COLS = 46
ROWS = 13
PAD = 12
TITLE_H = 26
GAP = 16
MARGIN = 16
CAP_H = 30

PANE_W = COLS * CW + 2 * PAD
PANE_H = TITLE_H + ROWS * LH + PAD
W = MARGIN * 2 + 2 * PANE_W + GAP
H = MARGIN + PANE_H + CAP_H + MARGIN

BG = (16, 16, 22)
PANE_BG = (26, 26, 34)
TITLE_BG = (44, 46, 60)
TITLE_FG = (236, 236, 240)
PROMPT = (150, 152, 165)
SERVE = (128, 222, 140)
CALL = (124, 196, 255)
CAP_FG = (176, 178, 192)
DOTS = [(237, 106, 94), (245, 191, 79), (98, 197, 84)]

def lines_for(which, cmd, color, T):
    out = [(PROMPT, "$ " + cmd)]
    for t, w, text in events:
        if w == which and t <= T + 1e-6:
            out.append((color, text[:COLS]))
    return out[-ROWS:]

def draw_pane(d, x, y, title, body, cursor_on):
    d.rounded_rectangle([x, y, x + PANE_W, y + PANE_H], radius=8, fill=PANE_BG)
    d.rounded_rectangle([x, y, x + PANE_W, y + TITLE_H], radius=8, fill=TITLE_BG)
    d.rectangle([x, y + TITLE_H - 8, x + PANE_W, y + TITLE_H], fill=TITLE_BG)
    for i, c in enumerate(DOTS):
        d.ellipse([x + 12 + i * 16, y + 9, x + 20 + i * 16, y + 17], fill=c)
    d.text((x + 70, y + 7), title, font=small, fill=TITLE_FG)
    ty = y + TITLE_H + 6
    for i, (color, text) in enumerate(body):
        d.text((x + PAD, ty + i * LH), text, font=font, fill=color)
        if cursor_on and i == len(body) - 1:
            cx = x + PAD + len(text) * CW + 1
            d.rectangle([cx, ty + i * LH + 2, cx + CW - 2, ty + i * LH + LH - 4],
                        fill=(210, 210, 215))

times = []
T = 0.0
while T <= tmax + 0.4:
    times.append(round(T, 2))
    T += 0.3
times += [times[-1]] * 6

frames = []
for k, T in enumerate(times):
    img = Image.new("RGB", (W, H), BG)
    d = ImageDraw.Draw(img)
    cursor = (k % 2 == 0)
    draw_pane(d, MARGIN, MARGIN, "fib_server  —  Rattle action",
              lines_for("server", "./bazel-bin/fib_server/fib_server", SERVE, T), cursor)
    draw_pane(d, MARGIN + PANE_W + GAP, MARGIN, "fib_client  —  Rattle",
              lines_for("client", "./bazel-bin/fib_client/fib_client", CALL, T), cursor)
    cap = (("Cancelling a goal: the client requests a cancel mid-sequence; the "
            "server stops and returns the partial result as CANCELED") if CANCEL else
           ("Fibonacci action: the server publishes the sequence as feedback while "
            "it computes, then returns it as the result"))
    d.text((MARGIN, MARGIN + PANE_H + 8), cap, font=small, fill=CAP_FG)
    frames.append(img.convert("P", palette=Image.ADAPTIVE, colors=64))

frames[0].save(OUT, save_all=True, append_images=frames[1:],
               duration=300, loop=0, optimize=True, disposal=2)
print(f"wrote {OUT}  ({W}x{H}, {len(frames)} frames)")
