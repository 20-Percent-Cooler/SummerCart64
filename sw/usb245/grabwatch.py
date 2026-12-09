#!/usr/bin/env python3
"""Screen grab on a controller button: keeps the HDMI capture card open, watches the stream log for the
controller lines stream.py prints ("N64: JOY xxxx"), and on a press of the chosen button saves the captured
frames around that moment as PNGs.

  grabwatch.py <stream.log> [--button Z] [--out ~/Movies/grabs]

Saves 3 frames: as the press arrived, +100 ms, +200 ms (the capture card lags the screen by ~50-100 ms,
so the 2nd one is usually the moment you saw). Prints the paths on stdout.
"""
import argparse, collections, os, subprocess, threading, time
import numpy as np
from PIL import Image

BITS = {"A": 0x8000, "B": 0x4000, "Z": 0x2000, "START": 0x1000, "L": 0x0020, "R": 0x0010,
        "CU": 0x0008, "CD": 0x0004, "CL": 0x0002, "CR": 0x0001}
W, H = 1920, 1080

ap = argparse.ArgumentParser()
ap.add_argument("log")
ap.add_argument("--button", default="Z", choices=BITS)
ap.add_argument("--out", default=os.path.expanduser("~/Movies/grabs"))
ap.add_argument("--fps", type=int, default=20, help="frames kept per second (ring of 2 s)")
a = ap.parse_args()
os.makedirs(a.out, exist_ok=True)
bit = BITS[a.button]

ring = collections.deque(maxlen=a.fps * 2)   # (arrival time, uyvy bytes)
lock = threading.Lock()

def capture():
    cmd = ["ffmpeg", "-v", "error", "-f", "avfoundation", "-video_size", f"{W}x{H}", "-framerate", "60",
           "-pixel_format", "uyvy422", "-i", "USB3.0 Capture:none", "-vf", f"fps={a.fps}",
           "-f", "rawvideo", "-pix_fmt", "uyvy422", "-"]
    p = subprocess.Popen(cmd, stdout=subprocess.PIPE, bufsize=W * H * 2)
    n = W * H * 2
    while True:
        buf = p.stdout.read(n)
        if len(buf) < n:
            print("grab: capture ended", flush=True); os._exit(1)
        with lock: ring.append((time.perf_counter(), buf))

def to_png(buf, path):
    u = np.frombuffer(buf, np.uint8).reshape(H, W // 2, 4).astype(np.float32)
    U, Y0, V, Y1 = u[..., 0] - 128, u[..., 1] - 16, u[..., 2] - 128, u[..., 3] - 16
    Y = np.empty((H, W), np.float32); Y[:, 0::2] = Y0; Y[:, 1::2] = Y1
    Uf = np.repeat(U, 2, axis=1); Vf = np.repeat(V, 2, axis=1)
    Y *= 1.164
    rgb = np.stack([Y + 1.793 * Vf, Y - 0.213 * Uf - 0.533 * Vf, Y + 2.112 * Uf], -1)   # BT.709
    Image.fromarray(np.clip(rgb, 0, 255).astype(np.uint8)).save(path)

def grab(t_press):
    time.sleep(0.35)
    with lock: frames = list(ring)
    stamp = time.strftime("%H%M%S")
    paths = []
    for k, dt in enumerate((0.0, 0.1, 0.2)):
        tt, buf = min(frames, key=lambda f: abs(f[0] - (t_press + dt)))
        path = os.path.join(a.out, f"grab-{stamp}-{k}.png")
        to_png(buf, path); paths.append(path)
    print("GRAB", " ".join(paths), flush=True)

threading.Thread(target=capture, daemon=True).start()
print(f"grab: watching {a.log} for {a.button}, saving to {a.out}", flush=True)
f = open(a.log); f.seek(0, 2)
prev = 0
while True:
    line = f.readline()
    if not line:
        time.sleep(0.005); continue
    if "N64: JOY " not in line: continue
    keys = int(line.split("JOY ")[1].split()[0], 16)
    if keys == 0xFFFF: keys = 0                          # no controller
    if keys & bit and not prev & bit:
        threading.Thread(target=grab, args=(time.perf_counter(),), daemon=True).start()
    prev = keys
