"""Render demo/pair_events.jsonl (from capture.py) into ros/demo.gif."""
import json, os
from PIL import Image, ImageDraw, ImageFont

HERE = os.path.dirname(os.path.abspath(__file__))
EVENTS = os.path.join(HERE, "pair_events.jsonl")
OUT = os.path.join(HERE, "..", "demo.gif")
FONT_PATH = "/usr/share/fonts/truetype/dejavu/DejaVuSansMono.ttf"

events = [json.loads(l) for l in open(EVENTS)]
tmax = max(e[0] for e in events)

font = ImageFont.truetype(FONT_PATH, 15)
bold = ImageFont.truetype(FONT_PATH, 15)
small = ImageFont.truetype(FONT_PATH, 13)
bb = font.getbbox("M")
CW = bb[2] - bb[0] + 1
LH = 21

COLS = 40
ROWS = 13           # 1 command line + up to 12 output lines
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
TALK = (128, 222, 140)
HEAR = (124, 196, 255)
CAP_FG = (176, 178, 192)
DOTS = [(237, 106, 94), (245, 191, 79), (98, 197, 84)]

def lines_for(which, cmd, color, T):
    out = [(PROMPT, "$ " + cmd)]
    for t, w, text in events:
        if w == which and t <= T + 1e-6:
            out.append((color, text))
    return out[-ROWS:]

def draw_pane(d, x, y, title, body, cursor_on):
    d.rounded_rectangle([x, y, x + PANE_W, y + PANE_H], radius=8, fill=PANE_BG)
    d.rounded_rectangle([x, y, x + PANE_W, y + TITLE_H], radius=8, fill=TITLE_BG)
    d.rectangle([x, y + TITLE_H - 8, x + PANE_W, y + TITLE_H], fill=TITLE_BG)
    for i, c in enumerate(DOTS):
        d.ellipse([x + 12 + i * 16, y + 9, x + 20 + i * 16, y + 17], fill=c)
    d.text((x + 70, y + 6), title, font=small, fill=TITLE_FG)
    ty = y + TITLE_H + 6
    for i, (color, text) in enumerate(body):
        d.text((x + PAD, ty + i * LH), text, font=font, fill=color)
        if cursor_on and i == len(body) - 1:
            cx = x + PAD + len(text) * CW + 1
            d.rectangle([cx, ty + i * LH + 2, cx + CW - 2, ty + i * LH + LH - 4],
                        fill=(210, 210, 215))

frames = []
T = 0.0
STEP = 0.4
times = []
while T <= tmax + 0.4:
    times.append(round(T, 2))
    T += STEP
times += [times[-1]] * 6   # hold the final state before looping

for k, T in enumerate(times):
    img = Image.new("RGB", (W, H), BG)
    d = ImageDraw.Draw(img)
    cursor = (k % 2 == 0)
    draw_pane(d, MARGIN, MARGIN,
              "talker  —  Rattle node  →  /chatter",
              lines_for("talker", "./bazel-bin/talker/talker", TALK, T), cursor)
    draw_pane(d, MARGIN + PANE_W + GAP, MARGIN,
              "listener  —  Rattle node  ←  /chatter",
              lines_for("listener", "./bazel-bin/listener/listener", HEAR, T), cursor)
    cap = "ROS 2 talker & listener, written in Rattle   ·   topic /chatter   ·   std_msgs/msg/String   ·   1 Hz"
    d.text((MARGIN, MARGIN + PANE_H + 8), cap, font=small, fill=CAP_FG)
    frames.append(img.convert("P", palette=Image.ADAPTIVE, colors=64))

frames[0].save(OUT, save_all=True, append_images=frames[1:],
               duration=400, loop=0, optimize=True, disposal=2)
print(f"wrote {OUT}  ({W}x{H}, {len(frames)} frames)")
