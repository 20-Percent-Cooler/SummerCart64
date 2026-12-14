#!/usr/bin/env python3
"""Stream a video to the N64 through the SummerCart64 (the sc64stream ROM must be running).

    stream.py INPUT [options]      INPUT: any ffmpeg input (file, URL, "testsrc"); --help lists the options

Each picture is scaled and letterboxed to 4:3 (or --anamorphic), then sent as whole frames (320x240) or, with
--tiles / --interlaced, as only the 16x8 tiles that changed, in the format the mode picks (16-bit, 24/32-bit, YUV or
DCT). Frames go to SDRAM slot seq % 4, then the header (layout and mode bits: main.c). With --record the stream goes
to a file for SD card playback instead (sdrec.py). The ROM's log (FPS, JOY) is printed as it arrives.
"""
import math, argparse, json
import re
import struct
import os
import subprocess
import sys
import threading
import time

import numpy as np

from sc64 import SC64
import dct

# --preset: tested option sets (values are argparse defaults, so an explicit option still overrides them)
PRESETS = {
    # 2026-12-10, a 60 fps 16:9 game clip through an external scaler (Motion Adaptive deinterlace, 1080p out):
    # 47-48 fields/s, ~1 frame in 300 skipped in the busiest scenes, 0 audio underruns, ~10.7 MB/s (~1.3 GB / 2 min).
    # Both fields of a frame are one moment, so Motion Adaptive weaves them: full 480 lines even in motion.
    # Add --anamorphic for 16:9 sources on a full-width (16:9) output.
    "480i24": dict(interlaced=True, yuv422=True, film_fps=23.976, scaler="lanczos",
                   _about="480i film at 23.976 fps (3:2 pulldown), raw YUV 4:2:2 tiles, lanczos scaling"),
}

HDR, SLOT0, STEP, SLOTS = 0x02000000, 0x02100000, 0x100000, 4
# --banked (Cart Cinema 64 only, mode bit 12): slot i in SDRAM bank i, for the sdram-banks gateware (a row open per
# bank: the USB writes into one slot and the N64's reads of another stop closing each other's rows)
BANKED_SLOTS = [0x00C00000, 0x01C00000, 0x02100000, 0x03100000]
AUD_RING, AUD_SIZE = 0x02010000, 0x40000      # 48 kHz stereo s16be ring; write position at HDR + 0x10


def input_matrix(path, choice):
    """the YUV matrix for the input's conversion to RGB (ffmpeg's in_color_matrix), None for RGB / unknown inputs"""
    if choice != "auto": return choice
    try:
        r = subprocess.run(["ffprobe", "-v", "error", "-select_streams", "v:0", "-show_entries",
                            "stream=pix_fmt,color_space,height", "-of", "json", path],
                           capture_output=True, text=True, timeout=20)
        st = json.loads(r.stdout)["streams"][0]
    except Exception:
        return None
    pf, cs, hgt = st.get("pix_fmt", ""), st.get("color_space", "unknown"), int(st.get("height") or 0)
    if not pf.startswith(("yuv", "yuvj", "nv", "p01", "uyvy", "yuyv")): return None   # RGB / palette input
    if cs in ("bt709",): return "bt709"
    if cs in ("smpte170m", "bt470bg", "bt601"): return "bt601"
    if cs.startswith("bt2020"): return "bt2020"
    if hgt >= 720: return "bt709"
    print(f"Mac: warning: {os.path.basename(path)} has no colour matrix tag and is {hgt} lines: BT.601 assumed "
          f"(--matrix bt709 if it was made from HD)", flush=True)
    return "bt601"


def detect_crop(src):
    """The picture area (W:H:X:Y) from ffmpeg cropdetect over 10 s a little way in; None if no borders / no file."""
    if src == "testsrc" or not os.path.exists(src): return None
    try:
        dur = float(subprocess.run(["ffprobe", "-v", "error", "-show_entries", "format=duration", "-of", "csv=p=0", src],
                                   capture_output=True, text=True, timeout=20).stdout.strip() or 0)
        r = subprocess.run(["ffmpeg", "-ss", str(min(30, dur / 4)), "-i", src, "-t", "10", "-an",
                            "-vf", "cropdetect=limit=24:round=2:reset=0", "-f", "null", "-"],
                           capture_output=True, text=True, timeout=120)
    except Exception:
        return None
    found = re.findall(r"crop=(\d+:\d+:\d+:\d+)", r.stderr)
    if not found: return None
    best = max(set(found), key=found.count)
    full = subprocess.run(["ffprobe", "-v", "error", "-select_streams", "v:0", "-show_entries", "stream=width,height",
                           "-of", "csv=p=0:s=x", src], capture_output=True, text=True).stdout.strip()
    cw, ch = best.split(":")[:2]
    return None if f"{cw}x{ch}" == full else best


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("input")
    ap.add_argument("--wide", action="store_true")
    ap.add_argument("--fps", type=float, default=None,
                    help="output rate (default the N64's NTSC VI rate, so the Mac's clock matches the vblanks: 59.826 "
                         "for 240p, 59.94 fields for 480i)")
    ap.add_argument("--loop", action="store_true")
    ap.add_argument("--rgb16", action="store_true", help="16-bit whole frames at 320x240 instead of 8-bit + palette")
    ap.add_argument("--tiles", action="store_true", help="16-bit, only the changed 16x8 tiles (exact; for 640x240 at 60 fps)")
    ap.add_argument("--rgb32", action="store_true",
                    help="32-bit tiles (implies --tiles): RGBA8888, twice the bytes of 16-bit (the N64's DAC shows 7 bits "
                         "per channel); --tol then counts 8-bit steps")
    ap.add_argument("--rgb24", action="store_true",
                    help="32-bit picture, sent as packed RGB (implies --rgb32): 25 %% less data, the N64's RSP expands it")
    ap.add_argument("--yuv", action="store_true",
                    help="32-bit picture, sent as YUV 4:2:0 (implies --rgb32): half the data of --rgb24, colour at "
                         "half resolution both ways (as in nearly every video file); the N64's RSP converts it")
    ap.add_argument("--yuv422", action="store_true",
                    help="as --yuv but 4:2:2: colour at full vertical resolution, 2/3 of --rgb24 (for clean sources "
                         "with sharp coloured edges)")
    ap.add_argument("--dct", choices=["L", "M", "S"],
                    help="as --yuv422, but each tile as fixed-length DCT blocks (dct.py): L = 176 bytes per tile (every "
                         "luma coefficient, ~52 dB luma on Switch game video), M = 96 bytes (~42 dB), S = 64 (~37 dB); "
                         "lossy. The RSP decodes it (rsp_dct.S). 480i: a field over the profile's budget goes as the next "
                         "cheaper one (L -> M -> S)")
    ap.add_argument("--hybrid", type=int, default=0, metavar="N",
                    help="480i --dct: a field of at most N changed tiles (no half tiles) goes as plain YUV 4:2:2 (256 bytes a "
                         "tile, lossless luma) instead of DCT: sharper in calm scenes, DCT keeps busy ones at 60 fps. 0: off")
    ap.add_argument("--refine", type=int, default=1, choices=(0, 1),
                    help="--hybrid: fill a YUV field's spare room (up to N tiles) with tiles still showing DCT content")
    ap.add_argument("--dither", type=int, default=1, choices=(0, 1),
                    help="16-bit 640-wide pictures: dither to 5 bits with the RDP's magic square and turn on the "
                         "N64 VI's de-dither filter, which rebuilds ~8-bit gradients from it (default 1)")
    ap.add_argument("--dither-field1", type=int, default=1, choices=(0, 1),
                    help="480i --dither: the odd field uses the inverted square (default 1)")
    ap.add_argument("--interlaced", action="store_true",
                    help="640x480i (implies --wide --tiles): the source at 480 lines, sent as alternating 640x240 "
                         "fields (frame i = field i %% 2); for films / hi-res sources (a 240-line game gains nothing)")
    ap.add_argument("--e2e", action="store_true",
                    help="latency test: paint a small white/black box top-left into the frame after each N64 event (the N64 "
                         "logs event -> screen times as E2E); off by default")
    ap.add_argument("--tol", type=int, default=None,
                    help="tiles: a tile counts as unchanged if no channel moved more than this many steps: 8-bit "
                         "steps for --rgb32 / --rgb24 / --yuv* / --dct, 5-bit steps for 16-bit tiles. Default 4 for "
                         "the 8-bit formats (a lossy recording's encoder noise touches every tile; 4 is well under "
                         "the DCT's own error), 0 (exact) for 16-bit")
    ap.add_argument("--crop", default="auto",
                    help="auto (ffmpeg cropdetect: cut black borders, e.g. a capture with the game in one corner), "
                         "none, or W:H:X:Y")
    ap.add_argument("--ahead", type=int, default=3, choices=(1, 2, 3),
                    help="tiles: frames the Mac may run ahead of the N64, also the N64's queue before vblank (latency "
                         "~1 frame each; 3 rides out USB hiccups, 1 for an emulator feed)")
    ap.add_argument("--matrix", choices=["auto", "bt601", "bt709"], default="auto",
                    help="the input's YUV colour matrix, for its conversion to RGB. auto: the input's tag; untagged: "
                         "BT.709 from 720 lines up, else BT.601 (with a warning: tag the file). ffmpeg on its own "
                         "used BT.601 for every untagged file, and didn't follow a BT.709 tag here (checked "
                         "2026-12-10, ffmpeg 9.0): HD films came out with shifted colours")
    ap.add_argument("--fmv", action="store_true",
                    help="game FMV (e.g. PS1 320x224 at 15 fps): 320-wide 240p, 24-bit RGB, every change sent (--tol 0), "
                         "not stretched; film mode holds each frame (15 fps: 4 vblanks)")
    ap.add_argument("--film", type=int, default=None, choices=(0, 1),
                    help="progressive tiles: send each source frame once with how many vblanks the N64 shows it (24 fps: "
                         "3, 2, 3, 2 ...), so a frame has 2-3 vblanks to come over USB + the cart bus. Default: on for "
                         "sources at 30 fps or less")
    ap.add_argument("--film-fps", type=float, default=None, metavar="F",
                    help="film mode at F frames a second whatever the source's rate (e.g. 30 from a 60 fps clip: each "
                         "frame held 2 vblanks, half the data a second)")
    ap.add_argument("--lock", type=float, default=None, metavar="MS",
                    help="phase-lock the sends to the N64's vblank: each frame ready MS ms before its placement "
                         "(default 2 for progressive tiles, 5 for 480i, 8 for 480i --dct L; film mode 20, or 30 for 480i; -1 = off)")
    ap.add_argument("--max-tiles", type=int, default=None, metavar="N",
                    help="tiles: at most N tiles a field / frame, the most changed first (a tile held back gains "
                         "priority each time); the rest follow in the next ones. Default for 480i --dct: L 880, M 1000, S 1200 (the "
                         "N64 draws ~1000 in a field), else no limit; 0 = no limit")
    ap.add_argument("--burst", type=int, default=0, metavar="N",
                    help="with --max-tiles: a scene cut may send up to N tiles over the limit (the whole new picture "
                         "instead of a patchwork for a field or two), paid back a quarter a field; quieter fields save "
                         "up to N. The long-run rate stays --max-tiles. For SD card recordings: the player reads 3 "
                         "records ahead")
    ap.add_argument("--rsp-speed", type=float, default=1.0, metavar="X",
                    help="480i --dct: the console's RSP is X times a stock N64's (M64 overclock 'Insane': 1.67): the "
                         "per-field DCT tile budgets scale with it (at most a whole field)")
    ap.add_argument("--max-tiles-s", type=int, default=1200, metavar="N",
                    help="480i --dct M: a field over --max-tiles goes as profile S instead (softer, decodes faster), "
                         "up to N tiles (default 1200: all of them, no blocks left behind on a flash / cut); 0 = off")
    ap.add_argument("--fast-tol", type=int, default=16, metavar="N",
                    help="480i --dct L/M, a field over budget: leave out tiles that changed by <= 8, 12 ... N steps "
                         "before dropping to a cheaper profile (default 16; 0 = off: straight to the cheaper profile)")
    ap.add_argument("--half", type=int, default=0, choices=(0, 1),
                    help="480i --dct: over the N64's budget, 2 x 2 tiles that all changed go as one half-resolution "
                         "tile (the N64 doubles it): about one tile's decode for four; they sharpen again once "
                         "the motion calms (default 0: in testing)")
    ap.add_argument("--half-cost", type=int, default=2, choices=(1, 2, 3),
                    help="--half: a half tile's share of the N64's per-field tile budget (decode + the RDP's 2x draw; "
                         "default 2)")
    ap.add_argument("--half-min", type=int, default=24,
                    help="--half: only 2 x 2 tiles whose every tile changed by more than this (largest channel step, "
                         "0-255) go half resolution (default 24: real motion, not small changes)")
    ap.add_argument("--copies", type=int, default=1, choices=(0, 1),
                    help="480i --dct: tiles that are the N64's last picture shifted (pans) go as copies (the RSP copies "
                         "4.7 us a tile vs ~15 for DCT); 0 = off")
    ap.add_argument("--copy-tol", type=float, default=3.0, help="tile copy: mean channel difference allowed (8-bit)")
    ap.add_argument("--copy-max", type=int, default=40, help="tile copy: largest channel difference allowed")
    ap.add_argument("--copy-range", type=int, default=64, help="tile copy: motion search, pixels across")
    ap.add_argument("--copy-range-y", type=int, default=32, help="tile copy: motion search, field lines")
    ap.add_argument("--scaler", default="bicubic", choices=("bicubic", "lanczos", "spline", "bilinear"),
                    help="ffmpeg's scaler for the picture (lanczos / spline keep more detail when shrinking)")
    ap.add_argument("--sharpen", type=float, default=0.0, metavar="AMOUNT",
                    help="unsharp mask on the scaled picture (5x5 luma; ~0.5 light, 1.0 strong; 0 = off). Sharper "
                         "edges change more tiles: watch the tiles %% and the fallbacks")
    ap.add_argument("--anamorphic", action="store_true",
                    help="16:9 squeezed into the full 4:3 frame (as the N64's widescreen games do): no letterbox, "
                         "the TV / scaler stretches it back (GBS-C: Full aspect on a 16:9 output)")
    ap.add_argument("--banked", action="store_true",
                    help="Cart Cinema 64 + sdram-banks gateware: the 4 frame slots in the 4 SDRAM banks (faster on both consoles)")
    ap.add_argument("--window", action="store_true",
                    help="Cart Cinema 64 + sdram-banks gateware: the console reads the slots through the domain 2 window "
                         "at 05/04/0D/02 (the ModRetro M64, whose cart bus is held at retail speed; use with --banked)")
    ap.add_argument("--record", metavar="FILE",
                    help="write the stream to FILE for SD card playback (sdrec.py) instead of sending it: no N64 "
                         "needed, runs as fast as the encoder")
    ap.add_argument("--dump", metavar="FILE",
                    help="tiles: per field sent or skipped, the source luma (uint8) and the record as sent, for offline "
                         "picture-quality scoring (psnr.py)")
    ap.add_argument("--record-secs", type=float, default=0, help="--record: stop after this many seconds (0: the input's end)")
    ap.add_argument("--audio-hz", type=int, default=48011,
                    help="the rate the sound is resampled to: what the N64 really plays when set to 48 kHz (NTSC VI "
                         "clock 48681812 / 1014 = 48010.7 Hz), so sound and picture keep step over a long film")
    ap.add_argument("--audio-ms", type=float, default=250,
                    help="sound kept queued on the N64, by its own read position (ROMs that report it at HDR + 0x2C; "
                         "older ROMs: paced by the Mac's clock)")
    ap.add_argument("--audio-lead", type=float, default=100,
                    help="--record: ms of audio each record carries ahead of its picture (the N64 queues 150 ms of "
                         "audio before playing; the card player runs ~3 fields ahead)")
    ap.add_argument("--port", default=None, help="'usb245' (245 FIFO mode), 'usb' (libusb, FT1248), 'tcp[:PORT]' (emulated SC64, localhost:9064); default the macOS serial driver")
    ap.add_argument("--preset", choices=sorted(PRESETS),
                    help="a tested set of options (explicit options still win): " +
                         "; ".join(f"{k}: {v['_about']}" for k, v in sorted(PRESETS.items())))
    pre, _ = ap.parse_known_args()
    if pre.preset:
        ap.set_defaults(**{k: v for k, v in PRESETS[pre.preset].items() if not k.startswith("_")})
    a = ap.parse_args()
    if a.preset: print(f"Mac: preset {a.preset}: {PRESETS[a.preset]['_about']}", flush=True)
    if a.interlaced: a.wide = a.tiles = True
    # 480i budgets: what the N64 decodes + draws in a field (fused, per 1200 tiles: L 19.6 ms, M 17.9, S 16.6)
    BUDGET = {k: min(1200, int(v * a.rsp_speed)) for k, v in {"L": 880, "M": 1000, "S": 1200}.items()}
    if a.max_tiles is None: a.max_tiles = BUDGET[a.dct] if (a.interlaced and a.dct) else 0
    if a.dct: a.yuv422 = True
    if a.fmv:
        if a.wide or a.interlaced or a.yuv or a.yuv422 or a.dct: ap.error("--fmv is 320-wide 24-bit RGB: drop --wide / --interlaced / --yuv* / --dct")
        a.tiles = a.rgb24 = True
        if a.tol is None: a.tol = 0
    if a.yuv422: a.yuv = True
    if a.yuv and a.rgb24: ap.error("--yuv and --rgb24 are different wire formats: pick one")
    if a.rgb24 or a.yuv: a.rgb32 = True
    if a.rgb32: a.tiles = True
    if a.tol is None: a.tol = 4 if a.rgb32 else 0
    if a.fps is None: a.fps = 59.94 if a.interlaced else 59.826
    film = None   # --film: the source's frame rate (the N64 still runs at a.fps vblanks a second)
    if a.film != 0 and a.tiles:
        try:
            r = subprocess.run(["ffprobe", "-v", "error", "-select_streams", "v:0", "-show_entries", "stream=avg_frame_rate",
                                "-of", "csv=p=0", a.input], capture_output=True, text=True, timeout=20).stdout.strip().split("/")
            src_fps = float(r[0]) / float(r[1] if len(r) > 1 else 1)
        except Exception:
            src_fps = 0
        if 1 <= src_fps <= (a.fps if a.film else 30.5): film = src_fps
        if a.film_fps: film = a.film_fps      # resampled to this rate by ffmpeg's fps filter
    if film:
        print(f"Mac: film {film:g} fps: each frame once" + (" as its two fields" if a.interlaced else "") +
              f", held {a.fps / film:.2f} vblanks on average", flush=True)
        # ready 20 ms before its zone on average: a frame's USB write + cart DMA varies ~5-40 ms with its size.
        # 480i 30: a field that misses its zone waits 2 for its parity, which reads as a long wait (send later):
        # at 20 ms 25-40 fields in 5 s missed, at 30 none
        if a.lock is None: a.lock = 30.0 if a.interlaced else 20.0
    # 480i: 5 ms ahead of the vblank, not 2: a field that misses its slot waits two fields (its lines come round
    # every other vblank), not one. 3 ms missed 5-15 % of the fields (the Mac's encode time varies), 5 ms ~none
    # --dct L: 8 ms (its DMA cart -> RDRAM takes 5-7.6 ms a field, M's 3-4: at 5 ms 7-17 fields in 5 s missed their
    # zone, at 8 ms 0-3; 10 ms was worse again)
    if a.lock is None and a.tiles: a.lock = (8.0 if a.dct == "L" else 5.0) if a.interlaced else 2.0
    if a.lock is not None and (a.lock < 0 or not a.tiles): a.lock = None
    w, h = (640, 240) if a.wide else (320, 240)
    sh = 480 if a.interlaced else h      # source lines from ffmpeg
    crop = a.crop
    if crop == "auto":
        crop = detect_crop(a.input)
    fill = False
    if crop and crop != "none":
        cw, chh = (int(x) for x in crop.split(":")[:2])
        fill = 0.9 <= cw / chh <= 1.5     # a 4:3 console picture (captures are often squashed): fill the screen
        print(f"Mac: crop {crop}" + (" (anamorphic 16:9)" if a.anamorphic else " (filling 4:3)" if fill else ""), flush=True)
        vf = f"crop={crop},"
    else:
        vf = ""
    if a.anamorphic: fill = True          # 16:9 squeezed into the full frame
    # 640x240 is a 4:3 picture with 2:1 pixels: scale to 640x480's shape, then squash the height
    sf = f":flags={a.scaler}"
    mx = input_matrix(a.input, a.matrix)
    if mx: print(f"Mac: colour matrix {mx}", flush=True)
    sf1 = sf + (f":in_color_matrix={mx}:out_color_matrix={mx}" if mx else "")   # the first scale: the rest follow its tag
    sharp = f",unsharp=5:5:{a.sharpen}:5:5:0" if a.sharpen > 0 else ""   # before the pad: the bars stay black
    if fill:
        vf += f"scale={w}:{sh}{sf1}{sharp}"
    else:
        vf += (f"scale={w}:{h * (2 if a.wide else 1)}:force_original_aspect_ratio=decrease{sf1}{sharp},"
               f"pad={w}:{h * (2 if a.wide else 1)}:(ow-iw)/2:(oh-ih)/2" + (f",scale={w}:{h}{sf}" if a.wide and not a.interlaced else ""))
    fps = a.fps                # the N64's vblank rate: the send schedule and the lock run on it
    vf += f",fps={film or fps}"     # a constant rate: the Mac paces frames on its own clock (frame i at t0 + i / fps)
    ci8 = not (a.rgb16 or a.tiles)
    if ci8:   # a 256-colour palette per frame, dithered
        vf += ",split[a][b];[a]palettegen=max_colors=256:stats_mode=single:reserve_transparent=0[p];[b][p]paletteuse=new=1:dither=bayer:bayer_scale=3"
    # 16-bit 640-wide tiles: the RDP's 4x4 "magic square" added before the >>3 (8 -> 5 bits), indexed by the line in
    # its field (480i: every other source line); the VI's de-dither filter (mode bit 2048) averages it back
    dith = bool(a.dither and a.tiles and a.wide and not a.rgb32)
    MAGIC = np.array([[0, 6, 1, 7], [4, 2, 5, 3], [3, 5, 2, 4], [7, 1, 6, 0]], np.uint16)
    fy = (np.arange(sh) // 2) if a.interlaced else np.arange(sh)
    DITH = MAGIC[(fy % 4)[:, None], (np.arange(w) % 4)[None, :]][..., None]
    if a.interlaced and a.dither_field1:   # the odd field gets the inverted square: screen-line pairs then average
        DITH[1::2] = 7 - DITH[1::2]          # flat, instead of both fields' rows lining up as a horizontal grid
    mode = (1 if a.wide else 0) | (2 if ci8 else 0) | (4 if a.tiles else 0) | (8 if a.interlaced else 0) | (16 if a.rgb32 else 0) | (32 if a.rgb24 else 0) | (64 if a.yuv else 0) | (128 if a.yuv422 else 0) | (256 if a.dct else 0) | (512 if a.dct == "S" else 0) | (1024 if a.dct == "L" else 0) | (2048 if dith else 0) | (4096 if a.banked else 0) | (8192 if a.window else 0)
    src = ["-f", "lavfi", "-i", "testsrc2=size=640x480:rate=60"] if a.input == "testsrc" else \
          (["-stream_loop", "-1"] if a.loop else []) + ["-i", a.input]
    # no -re: ffmpeg's own pacing stalled ~1 s every 2 s on a .mov and then delivered 60 frames at once; ffmpeg runs
    # ahead instead (held back by the frame queue) and the Mac sends on its clock
    if a.input == "testsrc":     # a 440 Hz tone with the test pattern
        src += ["-f", "lavfi", "-i", "sine=frequency=440:sample_rate=48000"]
    ar, aw = os.pipe()
    ff = subprocess.Popen(["ffmpeg", "-loglevel", "error", *src,
                           "-map", "0:v:0", "-vf", vf, "-pix_fmt", "pal8" if ci8 else "rgb24", "-f", "rawvideo", "pipe:1",
                           "-map", "1:a:0" if a.input == "testsrc" else "0:a:0?", "-ar", str(a.audio_hz), "-ac", "2",
                           "-f", "s16be", f"pipe:{aw}"], stdout=subprocess.PIPE, pass_fds=(aw,))
    os.close(aw)
    audio, lock = bytearray(), threading.Lock()

    def audio_reader():
        while True:
            d = os.read(ar, 65536)
            if not d: break
            with lock: audio.extend(d)
    threading.Thread(target=audio_reader, daemon=True).start()
    if a.record:
        from sdrec import Recorder
        if not a.tiles: ap.error("--record needs a tiles mode (--interlaced, --rgb32, --yuv ...)")
        if a.loop and not a.record_secs: ap.error("--record --loop needs --record-secs")
        if a.banked or a.window: ap.error("--record writes the card's own layout: no --banked / --window")
        c = Recorder(a.record, HDR, SLOT0, STEP, SLOTS, AUD_RING, AUD_SIZE, a.fps, film)
    else:
        c = SC64(a.port)
    rec_due = [0]   # --record: audio bytes due with the next record (by its vblanks, not the Mac's clock)
    c.write(HDR + 0x10, struct.pack(">I", 0))
    c.write(HDR + 0x2C, struct.pack(">I", 0))      # the N64's audio read position: none from an earlier session
    awr = 0

    clock = [None]   # t0 of the Mac's clock (set at the first frame)
    n64rd = [0, 0.0]  # the N64's audio read position (HDR + 0x2C, 0 = not playing / older ROM) and when it was read
    aud_lv = []       # ms of sound queued on the N64 when audio was sent (stats)
    vbk = [0]         # vblank of the latest picture taken (stats)
    aud_ff = []       # ms of sound ffmpeg has delivered beyond what was sent (stats)

    def take_audio():
        """The ring writes for the audio due by now on the Mac's clock (ffmpeg runs ahead; the write position goes
        out with the frame header, after them)."""
        nonlocal awr
        due = int((time.perf_counter() - clock[0]) * a.audio_hz * 4) if clock[0] is not None else 0
        if 0 < n64rd[0] <= awr:    # the N64's own read position (its crystal, not the Mac's clock): keep --audio-ms queued there
            now = time.perf_counter()
            due = n64rd[0] + int((a.audio_ms / 1000 + min(0.1, now - n64rd[1])) * a.audio_hz) * 4
            aud_lv.append((awr - n64rd[0]) / (a.audio_hz * 4) * 1000 - 1000 * min(0.1, now - n64rd[1]))
        with lock: aud_ff.append(len(audio) / (a.audio_hz * 4) * 1000)
        if a.record:    # whole sectors (the card reads them straight into the ring); wait for ffmpeg's audio
            due = rec_due[0]
            t_end = time.perf_counter() + 2
            while time.perf_counter() < t_end:
                with lock:
                    if len(audio) >= due - awr: break
                time.sleep(0.002)
        with lock:
            n = min(len(audio), max(0, due - awr)) & (~511 if a.record else ~7)
            d = bytes(audio[:n]); del audio[:n]
        out = []
        while d:
            off = awr % AUD_SIZE
            part = d[:AUD_SIZE - off]
            out.append((AUD_RING + off, part))
            awr += len(part); d = d[len(part):]
        return out
    log = b""
    ping_sent, ping_rtt, ping_n, ping_t = {}, [], [0], [0.0]
    echo = [0]          # pending end-to-end test event from the N64
    # controller -> Mac latency: the N64 stamps its tick (46.875 MHz, low 32 bits) on PONG and JOY lines. Each PONG
    # gives an offset estimate n64 - (sent + received) / 2, exact to half the difference between the two legs; the
    # quickest of the last 8 round trips (4 s) is used, so neither poll waits nor clock drift (~ppm) matter much.
    N64_HZ = 46_875_000
    sync = []           # (rtt, mac midpoint, n64 tick)
    joy_lat, joy_n64, joy_state = [], [], {"keys": None, "x": 0, "y": 0, "n": 0}

    def n64_to_mac(tick):
        if not sync: return None
        rtt, mid, ref = min(sync[-8:])
        d = (tick - ref) & 0xFFFFFFFF
        if d >= 0x80000000: d -= 0x100000000
        return mid + d / N64_HZ

    def on_pkt(kind, body):
        nonlocal log
        if kind == "U":
            log += body[4:] if len(body) > 4 else body
            *lines, log = log.split(b"\n")
            for l in lines:
                t = l.decode("ascii", "replace").strip()
                if t.startswith("NEEDPAK"):  # the ROM has 4 MB: this mode's buffers don't fit (main.c modeFits)
                    print("N64:", t, flush=True)
                    print("stream: this N64 has no Expansion Pak (4 MB). Without it the ROM streams 16-bit tiles only:\n"
                          "  no --rgb32 / --rgb24 tiles, --yuv, --yuv422 or --dct. Try --tiles --rgb16 (240p or 480i), or fit the Pak.",
                          file=sys.stderr, flush=True)
                    os._exit(3)
                if t.startswith("EV "):      # end-to-end test event: answer in the very next frame
                    if a.e2e: echo[0] = int(t[3:])
                    continue
                if t.startswith("PONG "):    # latency probe: round trip Mac -> SDRAM -> N64 -> USB log -> Mac
                    now = time.perf_counter()
                    f = t.split()
                    sent = ping_sent.pop(int(f[1]), None)
                    if sent is not None:
                        ping_rtt.append(now - sent)
                        if len(f) > 2:
                            sync.append((now - sent, (sent + now) / 2, int(f[2], 16)))
                            del sync[:-8]
                    continue
                if t.startswith("JOY "):     # controller: keys, stick x y, N64 tick of the reading
                    now = time.perf_counter()
                    f = t.split()
                    keys = int(f[1], 16)
                    if len(f) >= 5:
                        joy_state["x"], joy_state["y"] = int(f[2]), int(f[3])
                        tm = n64_to_mac(int(f[4], 16))
                        if tm is not None: joy_lat.append(now - tm)
                        if len(f) >= 6:   # inside the N64: reading -> line sent
                            joy_n64.append(((int(f[5], 16) - int(f[4], 16)) & 0xFFFFFFFF) / N64_HZ)
                    joy_state["n"] += 1
                    if keys != joy_state["keys"]:
                        joy_state["keys"] = keys
                        print(f"N64: JOY {keys:04X}", flush=True)
                    continue
                print("N64:", t, flush=True)
    c.on_pkt = on_pkt
    c.start_reader()    # N64 log lines (controller, PONG) as they arrive, not at the next reply

    def rgba5551(px):   # px: N x 3 uint8 RGB
        px = px.astype(np.uint16)
        return (((px[:, 0] >> 3) << 11) | ((px[:, 1] >> 3) << 6) | ((px[:, 2] >> 3) << 1) | 1).astype(">u2").tobytes()

    TW, TH = 16, 8
    rows, cols = h // TH, w // TW
    mirror = [None, None]     # what the N64 has, per field (progressive: [0])
    lossy = [None, None]      # --hybrid: tiles the N64 shows as DCT (or half / copied) content, per field
    refine_pos = [0, 0]       # --hybrid: where the next refinement sweep starts, per field
    held = [np.zeros((rows, cols), np.int32), np.zeros((rows, cols), np.int32)]   # --max-tiles: times held back
    stale = [np.zeros((rows, cols), bool), np.zeros((rows, cols), bool)]          # --max-tiles: a key's tiles not sent yet
    bucket = [0]   # --burst: tiles saved (> 0) or borrowed (< 0) against --max-tiles
    cuts_n = [0]   # --burst: scene-cut fields that could borrow
    prev_src, prev_sd = [None, None], [0.0, 0.0]   # --burst: each field's last picture (green) and step, the cut test
    tiles_sent = 0
    prof_s = [0]; prof_m = [0]; fast_n = [0]; copies_n = [0]; half_n = [0]; hyb_n = [0]; refine_n = [0]   # 480i fields sent as S / M; fields with a raised tolerance
    last_ack = [0x80000000]

    # phase lock (--lock): the N64 reports, per frame placed, how long it sat ready before its placement zone
    # (header +0x24 seq, +0x28 slack us). The Mac's send schedule (due, period) is steered so that slack = --lock:
    # the frame lands just before its vblank instead of 0-16 ms early. Also follows the N64's clock (no drift skips).
    lk = {"due": None, "ph": 0.0, "per": 1 / fps, "seq": 0, "sl": [], "err": [], "miss": 0, "pw": 0, "cool": 0, "shift": 0}

    def lock_update(slack_us):
        T = lk["per"]
        if a.interlaced or film:
            # film: a frame waits out the one before's hold, so slack is plain wait (no wrap at a vblank)
            # 480i: the N64 places a field only at every other vblank (its own lines), behind the fields queued
            # before it. A long wait is NOT "just missed the slot before" (send earlier): the queued fields ahead
            # hold it back, so sending earlier only fills the queue (the old rule pinned the rate at its limit with
            # every field ~29 ms late). Sending later always works and drains the queue: steer by the plain wait.
            # The reports trail the sends by a few fields: steps are small.
            lk["sl"].append(slack_us / 1000)
            # 480i: sat over half a field = it missed its parity's slot. Film: the frame is MEANT to sit ~20 ms
            # (--lock) before its slot, so a long wait is the target, not a miss (the N64 holds the frame before)
            if not film and slack_us / 1e6 > T / 2: lk["miss"] += 1
            err = slack_us / 1e6 - a.lock / 1000
            # the phase moves within -1 .. +3 fields of the schedule only: frames that sit long before their slot
            # (film holds) kept pushing it later, ~10 ms a second unbounded: the picture ran ~1 % slow, behind the
            # sound (2 s after 3 minutes) and ffmpeg (held back by the picture queue) ran out of sound
            step = max(-0.0005, min(0.002, 0.25 * err))
            step = max(-T - lk["ph"], min(3 * T - lk["ph"], step))
            lk["ph"] += step; lk["due"] += step
            lk["per"] = max(0.995 / fps, min(1.005 / fps, lk["per"] + 0.0005 * max(-0.004, min(0.004, err))))
            lk["err"].append(err * 1000)
            return
        err = slack_us / 1e6 - a.lock / 1000
        while err > T / 2: err -= T          # sat almost a frame = missed the zone by a little: send earlier
        while err < -T / 2: err += T
        lk["due"] += max(-0.0015, min(0.0015, 0.25 * err))     # positive: frames wait too long -> send later
        lk["per"] = max(0.995 / fps, min(1.005 / fps, lk["per"] + 0.002 * err))
        lk["sl"].append(slack_us / 1000); lk["err"].append(err * 1000)
        if slack_us / 1e6 > T / 2: lk["miss"] += 1          # ready after its zone: shown a vblank late

    def read_ack():
        ack, sseq, slack, ard = struct.unpack(">IIII", c.read(HDR + 0x20, 16))
        n64rd[0], n64rd[1] = ard, time.perf_counter()
        if a.lock is not None and lk["due"] is not None and sseq != lk["seq"]:
            if lk["seq"]: lock_update(slack)
            lk["seq"] = sseq
        return ack

    def yuv_tiles(Tc, prof=None, raw=False):
        """Tc: n x 8 x 16 RGBA8888 -> per tile Y (8 x 16 bytes), then chroma rows of 8 (U-128, V-128) int8 pairs:
        4 rows averaged over 2 x 2 pixels (4:2:0) or 8 rows over 2 x 1 (4:2:2). Full-range BT.601 (JPEG)."""
        R = ((Tc >> 24) & 255).astype(np.float32); G = ((Tc >> 16) & 255).astype(np.float32); B = ((Tc >> 8) & 255).astype(np.float32)
        Y = 0.299 * R + 0.587 * G + 0.114 * B
        U = (B - Y) / 1.772; V = (R - Y) / 1.402
        nt = len(Tc)
        if nt == 0: return b""
        if a.dct and not raw:
            U = U.reshape(nt, 8, 8, 2).mean(3); V = V.reshape(nt, 8, 8, 2).mean(3)
            return dct.encode(np.clip(np.rint(Y), 0, 255), np.clip(np.rint(U), -128, 127), np.clip(np.rint(V), -128, 127), prof or a.dct)
        if a.yuv422 or raw: U = U.reshape(nt, 8, 8, 2).mean(3); V = V.reshape(nt, 8, 8, 2).mean(3)
        else: U = U.reshape(nt, 4, 2, 8, 2).mean((2, 4)); V = V.reshape(nt, 4, 2, 8, 2).mean((2, 4))
        C = np.clip(np.rint(np.stack([U, V], -1)), -128, 127).astype(np.int8).reshape(nt, -1).view(np.uint8)
        Yb = np.clip(np.rint(Y), 0, 255).astype(np.uint8).reshape(nt, 128)
        return np.hstack([Yb, C]).tobytes()

    def take_echo(v):
        """End-to-end test: if the N64 sent an event, paint a 32x16 box top-left (white for odd events, black for
        even) into this frame and return the event number to tag it with."""
        n = echo[0]
        if not n: return 0
        echo[0] = 0
        if a.rgb32: v[:16, :32] = 0xFFFFFFFF if n & 1 else 0x000000FF
        else: v[:16, :32] = 0xFFFF if n & 1 else 0x0001
        return n

    def luma(img):
        b = img.view(np.uint8).reshape(img.shape + (4,)).astype(np.float32)   # little-endian u32: R in byte 3
        return 0.299 * b[..., 3] + 0.587 * b[..., 2] + 0.114 * b[..., 1]

    dumpf = open(a.dump, "wb") if a.dump else None

    def dump_field(f, field, v, fr):
        y = np.clip(np.rint(luma(v)), 0, 255).astype(np.uint8)
        f.write(struct.pack("<IIII", 0x46444D50, field, y.shape[0] << 16 | y.shape[1], len(fr) if fr is not None else 0xFFFFFFFF))
        f.write(y.tobytes())
        if fr is not None: f.write(fr)

    def find_copies(v, Mi, ch):
        """480i tile copy (pans): the global motion between this field and the N64's last picture of it (Mi), by
        phase correlation on half-size luma, refined at full size (any dx: the RSP shifts odd x in DMEM).
        -> (copy mask, the shifted picture's tiles, dx, dy) or None. A copy reads (x + dx, y + dy) into (x, y)."""
        H_, W_ = v.shape
        Lc, Lm = luma(v), luma(Mi)
        hc = Lc.reshape(H_ // 2, 2, W_ // 2, 2).mean((1, 3)); hm = Lm.reshape(H_ // 2, 2, W_ // 2, 2).mean((1, 3))
        R = np.fft.rfft2(hc - hc.mean()) * np.conj(np.fft.rfft2(hm - hm.mean())); R /= np.abs(R) + 1e-6
        r = np.fft.irfft2(R, s=hc.shape)
        h2, w2 = hc.shape; ry, rx = a.copy_range_y // 2, a.copy_range // 2
        r[ry + 1:h2 - ry] = -1; r[:, rx + 1:w2 - rx] = -1
        py, px = np.unravel_index(np.argmax(r), r.shape)
        py = py - h2 if py > h2 // 2 else py; px = px - w2 if px > w2 // 2 else px
        best = None
        for ddy in range(-2 * py - 1, -2 * py + 2):     # cur(y, x) = mirror(y + dy, x + dx)
            for ddx in range(-2 * px - 1, -2 * px + 2):
                if (ddx, ddy) == (0, 0) or abs(ddy) > a.copy_range_y or abs(ddx) > a.copy_range: continue
                y0, y1 = max(0, -ddy), min(H_, H_ - ddy); x0, x1 = max(0, -ddx), min(W_, W_ - ddx)
                e = np.abs(Lc[y0:y1:2, x0:x1:2] - Lm[y0 + ddy:y1 + ddy:2, x0 + ddx:x1 + ddx:2]).mean()
                if best is None or e < best[0]: best = (e, ddx, ddy)
        if best is None: return None
        _, dx, dy = best
        ty, tx = np.mgrid[0:rows, 0:cols]
        ok = ch & (ty * TH + dy >= 0) & (ty * TH + dy + TH <= H_) & (tx * TW + dx >= 0) & (tx * TW + dx + TW <= W_)
        ys, xs = np.nonzero(ok)
        if not len(ys): return None
        # the candidate tiles only: source blocks gathered from the mirror at the shifted positions
        yy = (ys * TH + dy)[:, None, None] + np.arange(TH)[None, :, None]
        xx = (xs * TW + dx)[:, None, None] + np.arange(TW)[None, None, :]
        Sb = Mi[yy, xx]                                            # n x 8 x 16
        Tb = v.reshape(rows, TH, cols, TW).transpose(0, 2, 1, 3)[ys, xs]
        d = np.abs(Tb.view(np.uint8).reshape(-1, TH, TW, 4)[..., 1:].astype(np.int16)
                   - Sb.view(np.uint8).reshape(-1, TH, TW, 4)[..., 1:].astype(np.int16))
        good = (d.mean(axis=(1, 2, 3)) <= a.copy_tol) & (d.max(axis=(1, 2, 3)) <= a.copy_max)
        if not good.any(): return None
        cp = np.zeros((rows, cols), bool); cp[ys[good], xs[good]] = True
        St = np.zeros((rows, cols, TH, TW), Mi.dtype); St[ys[good], xs[good]] = Sb[good]
        return cp, St, dx, dy

    def tiles_frame(v, seq, field=0, tag=0, hold=1):
        """v: H x W uint16 (RGBA5551). Waits for the N64 (at most 3 frames ahead), returns the slot payload."""
        nonlocal mirror, tiles_sent
        # the ACK read is a USB round trip (and waits out N64 cart reads): skip it while the last one proves
        # the N64 is close enough
        ack = last_ack[0]
        if mirror[field] is None or (ack & 0x80000000) or seq - (ack & 0x7FFFFFFF) > a.ahead - 1 or seq % 8 == 0 \
                or a.lock is not None:
            ack = read_ack(); last_ack[0] = ack
        if mirror[field] is not None and not (ack & 0x80000000) and (ack & 0x7FFFFFFF) <= seq \
                and seq - (ack & 0x7FFFFFFF) > a.ahead:   # at most --ahead (<= 3: slot seq overwrites seq - 4)
            return None        # the N64 is behind: skip this picture (the next delta covers it), stay real-time
        key = mirror[field] is None or bool(ack & 0x80000000) or (ack & 0x7FFFFFFF) > seq
        if key and not a.interlaced: mirror[1] = None
        # 480i: the N64's key request (ACK bit 31) doesn't say which field. Read on one field's turn only, it got that
        # field a key while the other field's deltas kept being refused: one field black for 20-40 s at start-up.
        # A request makes the other field's next picture a key too.
        elif a.interlaced and (ack & 0x80000000) and mirror[field] is not None: mirror[field ^ 1] = None
        T = v.reshape(rows, TH, cols, TW).transpose(0, 2, 1, 3)            # rows x cols x 8 x 16
        lim = a.max_tiles      # the budget (480i split fields, 240p the N64's master copy: a partial key is fine)
        prof = a.dct
        tmag = None
        bscale = 1.0
        if key:
            ch = np.ones((rows, cols), bool)
            # --max-tiles: a keyframe goes out over the next fields too (all its tiles pending, top rows first):
            # sent whole, a 1200-tile key took longer than a field, the N64 fell behind and asked for the next key
            if lim: mirror[field] = v.copy(); stale[field][:] = True
        else:
            M = mirror[field].reshape(rows, TH, cols, TW).transpose(0, 2, 1, 3)
            if a.tol:
                d = np.zeros(T.shape, T.dtype)
                fields = ((24, 255), (16, 255), (8, 255)) if a.rgb32 else ((11, 31), (6, 31), (1, 31))
                for bit, mk in fields:   # per-channel difference (RGBA8888 or RGBA5551 fields)
                    x = (T >> bit) & mk; y = (M >> bit) & mk
                    d = np.maximum(d, np.where(x > y, x - y, y - x))
                ch = (d > a.tol).any(axis=(2, 3))
                tmag = d.max(axis=(2, 3))   # per tile: the largest channel step
            else:
                ch = (T != M).any(axis=(2, 3))
            if lim: ch |= stale[field]
        if lim and a.burst:
            # --burst: savings from quieter fields are spent; a scene cut may also borrow,
            # up to --burst in all, and send the whole picture instead of a patchwork; debt is paid back a quarter
            # a field (the long-run rate stays --max-tiles; the card player reads 3 records ahead)
            # A cut: this field's picture differs a lot from its last one (mean green step > 30) and suddenly (> 3x
            # the step before). Not "most tiles pending": a busy shot that never catches up has that every field
            # (BBB's forest: ~940 of ~960, which used the borrowing up before the real cut); a whip pan ramps up.
            g = ((v >> 16) & 255).astype(np.int16) if a.rgb32 else (((v >> 6) & 31) * 8).astype(np.int16)
            sd = float(np.abs(g - prev_src[field]).mean()) if prev_src[field] is not None else 0.0
            cut = not key and sd > 30 and sd > 3 * prev_sd[field]
            prev_src[field], prev_sd[field] = g, sd
            b = bucket[0]
            allow = lim + (b if b > 0 else -((-b + 3) // 4))
            if cut:
                allow = max(allow, lim + max(b, 0) + a.burst + min(b, 0)); cuts_n[0] += 1
            lim = max(1, min(rows * cols, allow))
        cpy = None
        if a.copies and a.interlaced and a.dct and not key and ch.any() and not stale[field].any():
            cpy = find_copies(v, mirror[field], ch)
            if cpy is not None:
                ch = ch & ~cpy[0]
                ncp = int(cpy[0].sum()); copies_n[0] += ncp
                # a copy costs the RSP 4.7 us against ~15 for a DCT tile: the DCT budgets shrink by that time
                bscale = max(0.0, 1 - ncp * 4.7 / 14300)
                lim = int(lim * bscale)
        hg, hk = None, 0
        t_hi = max([t for t in (8, 12) if a.tol < t <= a.fast_tol], default=None) if tmag is not None else None
        big = (ch & (tmag > t_hi)) if t_hi is not None else ch   # what the profile's own tolerance steps keep
        if a.half and lim and not key and tmag is not None and (big | stale[field]).sum() > lim and rows % 2 == 0 and cols % 2 == 0:
            # still over the budget: 2 x 2 tiles that all changed (most changed first) as one half-resolution tile
            # each (the N64 decodes one tile into a half-size picture and the RDP doubles it): ~1 tile's decode for
            # 4, so each saves ~3; they are blurred, so they differ from the source and sharpen again as it calms
            g4 = (big & (tmag > a.half_min)).reshape(rows // 2, 2, cols // 2, 2).all(axis=(1, 3)) & ~stale[field].reshape(rows // 2, 2, cols // 2, 2).any(axis=(1, 3))
            hk = min(int(g4.sum()), -(-(int((big | stale[field]).sum()) - lim) // (4 - a.half_cost)))
            if hk > 0:
                gm = np.where(g4, tmag.reshape(rows // 2, 2, cols // 2, 2).min(axis=(1, 3)).astype(np.int32), -1)
                hg = np.zeros(g4.size, bool); hg[np.argsort(gm.ravel(), kind="stable")[::-1][:hk]] = True
                hg = hg.reshape(g4.shape)
                cover = np.repeat(np.repeat(hg, 2, 0), 2, 1)
                held[field][cover] = 0
                ch = ch & ~cover; lim -= hk * a.half_cost; half_n[0] += hk
            else:
                hk = 0
        if lim and ch.sum() > lim and a.dct in ("L", "M") and tmag is not None and a.fast_tol > a.tol:
            # over the budget in motion: first leave out the tiles that changed least (a small step is invisible
            # while things move; they follow once the picture calms down), then a cheaper profile. The profile
            # barely changes the N64's cost a tile (fused: L 16.3 us, M 14.9, S 13.8), the tile count does.
            ts = [t for t in (8, 12, 16) if a.tol < t <= a.fast_tol]
            steps = [(a.dct, t) for t in ts[:2]] + ([("M", t) for t in ts[:2]] if a.dct == "L" else []) + [("S", t) for t in ts[1:]]
            for pf, t in steps:
                c2 = (ch & (tmag > t)) | stale[field]
                bud = max(lim, int(a.max_tiles_s * bscale) - hk * a.half_cost) if pf == "S" else int(BUDGET[pf] * bscale) - hk * a.half_cost
                if c2.sum() <= bud:
                    held[field][ch & ~c2] += 1
                    ch = c2; lim = bud; fast_n[0] += 1
                    if pf != prof:
                        prof = pf; (prof_m if pf == "M" else prof_s)[0] += 1
                    break
        if lim and ch.sum() > lim and a.dct in ("L", "M") and a.max_tiles_s:
            # over the budget: the whole field as the next cheaper profile that takes all of it (L -> M -> S)
            if a.dct == "L" and ch.sum() <= int(BUDGET["M"] * bscale):
                prof = "M"; lim = int(BUDGET["M"] * bscale) - hk * a.half_cost; prof_m[0] += 1
            else:
                prof = "S"; lim = max(lim, int(a.max_tiles_s * bscale) - hk * a.half_cost); prof_s[0] += 1
        if lim and ch.sum() > lim:
            # over the N64's budget: a key's pending tiles first (top rows first), then the most changed tiles
            # (largest channel step in the tile); a tile held back gains priority each time so none waits for long
            if key:
                mag = np.zeros((rows, cols), np.int64)
            else:
                mag = np.zeros((rows, cols), np.int32)
                fields = ((24, 255), (16, 255), (8, 255)) if a.rgb32 else ((11, 31), (6, 31), (1, 31))
                for bit, mk in fields:
                    x = ((T >> bit) & mk).astype(np.int32); y = ((M >> bit) & mk).astype(np.int32)
                    mag = np.maximum(mag, np.abs(x - y).max(axis=(2, 3)))
            pr = mag.astype(np.int64) * (1 + held[field])
            pr = np.where(stale[field], (1 << 40) - np.arange(rows * cols).reshape(rows, cols), pr)
            pr = np.where(ch, pr, -1)
            keep = np.argpartition(pr.ravel(), -lim)[-lim:]
            sel = np.zeros(rows * cols, bool); sel[keep] = True; sel = sel.reshape(rows, cols)
            held[field][ch & ~sel] += 1
            ch = sel
        if lim: held[field][ch] = 0; stale[field][ch] = False
        if a.max_tiles and a.burst: bucket[0] = min(a.burst, bucket[0] + a.max_tiles - int(ch.sum()))
        elig = bool(a.hybrid and a.interlaced and a.dct and not key and hg is None and ch.sum() <= a.hybrid)
        if a.hybrid and (key or lossy[field] is None): lossy[field] = np.ones((rows, cols), bool)
        if elig and a.refine:
            # a YUV field's spare room re-sends tiles still showing DCT content (unchanged since: the mirror says
            # they're right, but they carry the DCT's loss), losslessly; a sweep from where the last one stopped
            ex = lossy[field] & ~ch
            if cpy is not None: ex &= ~cpy[0]
            k = a.hybrid - int(ch.sum())
            if k > 0 and ex.any():
                fl = np.flatnonzero(ex); tot = rows * cols
                fl = fl[np.argsort((fl - refine_pos[field]) % tot, kind="stable")][:k]
                ch = ch.copy(); ch.ravel()[fl] = True; refine_n[0] += len(fl)
                refine_pos[field] = (int(fl[-1]) + 1) % tot
        yuvf = elig and bool(ch.any())
        if yuvf: hyb_n[0] += 1
        if a.hybrid:
            lossy[field][ch] = not yuvf
            if cpy is not None: lossy[field][cpy[0]] = True
            if hg is not None: lossy[field][np.repeat(np.repeat(hg, 2, 0), 2, 1)] = True
        idx = np.flatnonzero(ch).astype(">u2")
        Hs = None
        if hg is not None:   # half tiles last (top-left tile index | 0x8000, ascending), pixels 2 x 2 averaged
            gy, gx = np.nonzero(hg)
            idx = np.concatenate([idx, ((2 * gy * cols + 2 * gx) | 0x8000)]).astype(">u2")   # (concatenate: native order)
            q = v.reshape(rows // 2, TH, 2, cols // 2, TW, 2)[gy, :, :, gx].astype(np.uint32)   # k x 8 x 2 x 16 x 2
            q = q.transpose(0, 1, 3, 2, 4).reshape(len(gy), TH, TW, 4)
            ch8 = [np.rint(((q >> sh) & 255).mean(-1)).astype(np.uint32) for sh in (24, 16, 8)]
            Hs = (ch8[0] << 24) | (ch8[1] << 16) | (ch8[2] << 8) | 0xFF                        # k x 8 x 16
        n = len(idx)
        ib = idx.tobytes(); ib += bytes((-len(ib)) % 8)
        if key and not lim: mirror[field] = v.copy()
        elif not key:   # the N64's picture: only the tiles sent change (with --tol, unsent tiles keep their old pixels)
            mv = mirror[field].reshape(rows, TH, cols, TW).transpose(0, 2, 1, 3)
            if cpy is not None: mv[cpy[0]] = cpy[1][cpy[0]]   # copies: the old picture, shifted (St is a copy)
            mv[ch] = T[ch]
            if Hs is not None:   # the doubled half tiles (the RDP filters them: close enough; they get resent sharp)
                up = np.repeat(np.repeat(Hs, 2, 1), 2, 2)                                      # k x 16 x 32
                for i, (y0, x0) in enumerate(zip(gy, gx)):
                    mirror[field][y0 * 2 * TH:(y0 + 1) * 2 * TH, x0 * 2 * TW:(x0 + 1) * 2 * TW] = up[i]
        tiles_sent += n
        if yuvf: body = yuv_tiles(T[ch], raw=True)
        elif a.yuv: body = yuv_tiles(T[ch], prof) + (yuv_tiles(Hs, prof) if Hs is not None else b"")
        elif a.rgb24: body = np.ascontiguousarray(T[ch].astype(">u4").view(np.uint8).reshape(-1, 4)[:, :3]).tobytes()
        else: body = T[ch].astype(">u4" if a.rgb32 else ">u2").tobytes()
        cs = b""
        if cpy is not None:
            # in an order where no copy reads what an earlier one wrote: rows / columns in the motion's direction
            cm, _, dx, dy = cpy
            ys, xs = np.nonzero(cm)
            o = np.lexsort(((xs if dx >= 0 else -xs), (ys if dy >= 0 else -ys)))
            ent = np.zeros(len(o), dtype=[("t", ">u2"), ("dx", ">i2"), ("dy", ">i2"), ("z", ">u2")])
            ent["t"] = ys[o] * cols + xs[o]; ent["dx"] = dx; ent["dy"] = dy
            cs = struct.pack(">II", len(o), 0) + ent.tobytes()
        return struct.pack(">II", n, (1 if key else 0) | (field << 1) | ((3 << 2) if yuvf else (1 << 2) if prof == "S" and a.dct != "S" else (2 << 2) if prof == "M" and a.dct == "L" else 0) | (16 if cs else 0) | ((hold - 1) << 5) | (tag << 8)) + cs + ib + body

    if a.tiles:
        c.cmd("C", 1, 1)                                        # ROM_WRITE_ENABLE: the N64 writes its ACK
        c.write(HDR + 0x20, struct.pack(">I", 0x80000000))

    n, seq, t0, skipped, dropped = 0, 0, time.time(), 0, [0]
    # phase-locked: the N64 may hold 2 (a late frame + the on-time one, placed together: catch-up, bit 8)
    hdr_ahead = (max(2, a.ahead) | 0x100) if a.lock is not None else a.ahead
    size = w * h + 1024 if ci8 else w * sh * 3      # pal8 rawvideo: indices, then the palette (256 x BGRA)
    # ffmpeg is read on its own thread and only the newest frames are kept: if the USB side falls behind, a blocked
    # video pipe would stall ffmpeg's audio too (audio underruns on the N64); dropped pictures are covered by the
    # next tiles delta
    frames, fcond, done = [], threading.Condition(), [False]

    def video_reader():
        while True:
            raw = ff.stdout.read(size)
            if len(raw) < size: break
            if a.tiles:
                px = np.frombuffer(raw, np.uint8).reshape(sh, w, 3).astype(np.uint16)
                if a.rgb32:
                    p32 = px.astype(np.uint32)
                    item = (p32[..., 0] << 24) | (p32[..., 1] << 16) | (p32[..., 2] << 8) | 0xFF
                else:
                    if dith: px = np.minimum(px + DITH, 255)   # the VI's de-dither filter undoes it
                    item = ((px[..., 0] >> 3) << 11) | ((px[..., 1] >> 3) << 6) | ((px[..., 2] >> 3) << 1) | 1
            elif ci8:
                pal = np.frombuffer(raw[w * h:], np.uint8).reshape(256, 4)[:, [2, 1, 0]]
                item = rgba5551(pal) + raw[:w * h]
            else:
                item = rgba5551(np.frombuffer(raw, np.uint8).reshape(-1, 3))
            with fcond:
                while len(frames) >= 30: fcond.wait()     # ffmpeg is held back here (half a second ahead)
                frames.append(item)
                if film and a.interlaced: frames.append(item)   # 480i film: one picture per field
                fcond.notify_all()
        with fcond:
            done[0] = True; fcond.notify()
    threading.Thread(target=video_reader, daemon=True).start()
    prof = {"wait": 0.0, "tiles": 0.0, "usb": 0.0}
    pmax = {"tiles": 0.0, "usb": 0.0, "late": 0.0, "n_late": 0}   # worst per frame; late = written after due + 4 ms
    fi = -1
    next_par = 0
    while True:
        tp = time.perf_counter()
        with fcond:
            while not frames and not done[0]: fcond.wait()
            if not frames: break
            item = frames.pop(0)
            fcond.notify_all()
        fi += 1
        if clock[0] is None: clock[0] = time.perf_counter()
        # film: film frame j covers vblanks K(j) .. K(j + 1) - 1 (24 fps at 59.83: 3, 2, 3, 2 ...). 480i: as its two
        # fields, the first (parity K(j) & 1: the field the VI scans then) for 1 vblank, the other for the rest: both
        # halves stay drawn, so the VI repeats a field the way DVD 3:2 pulldown does
        par = fi & 1
        if film:
            K = lambda j: int(math.floor(j * fps / film + 0.5))
            if a.interlaced:
                j, sub = fi >> 1, fi & 1
                h = K(j + 1) - K(j); par = (K(j) & 1) ^ sub
                hold = 1 if sub == 0 else h - 1
                vb = K(j) + sub
            else:
                hold = K(fi + 1) - K(fi); vb = K(fi)
            hold = max(1, min(8, hold))
        else:
            hold = 1; vb = fi
        vbk[0] = vb
        if a.record:
            if a.record_secs and vb / fps >= a.record_secs: break
            rec_due[0] = int(((vb + hold) / fps + a.audio_lead / 1000) * a.audio_hz * 4)
            due = time.perf_counter()
        elif a.lock is not None:      # the N64's schedule: one send per period, steered by lock_update
            if lk["due"] is None: lk["due"] = clock[0]
            due = lk["due"]; lk["due"] += lk["per"] * hold
        else:
            due = clock[0] + vb / fps
        now = time.perf_counter()
        if not a.record and now > due + 2 / fps and frames:      # behind: drop pictures (the next tiles delta covers them)
            dropped[0] += 1; continue
        # 480i: the fields sent must alternate (the N64 draws each just before the VI scans its lines; one out of
        # order makes it hold a field: a jump). After a drop or skip, the next picture of the wrong parity goes too.
        if a.interlaced and not film and (fi & 1) != next_par:
            dropped[0] += 1; continue
        tq = time.perf_counter(); prof["wait"] += tq - tp; tp = tq
        seq += 1
        try:
            if a.interlaced:
                field = par
                v = np.ascontiguousarray(item[field::2]); tag = take_echo(v)
                fr = tiles_frame(v, seq, field, tag, hold)
                if dumpf: dump_field(dumpf, field, v, fr)
            else:
                if a.tiles:
                    v = item.copy(); tag = take_echo(v)
                    fr = tiles_frame(v, seq, 0, tag, hold)
                    if dumpf: dump_field(dumpf, 0, v, fr)
                else:
                    fr = item
            tq = time.perf_counter(); prof["tiles"] += tq - tp; pmax["tiles"] = max(pmax["tiles"], tq - tp); tp = tq
            # encoded first, then the wait: the idle time before the send absorbs encode spikes (Python pauses up to
            # ~12 ms with L); only the USB write is between the send time and the N64's zone
            now = time.perf_counter()
            if fr is not None and now < due and not a.record:   # macOS oversleeps by up to ~1 ms: sleep to 1 ms before, spin the rest
                if due - now > 0.0012: time.sleep(due - now - 0.001)
                while time.perf_counter() < due: pass
            tq = time.perf_counter(); prof["wait"] += tq - tp; tp = tq
            aud = take_audio()
            if fr is None:
                seq -= 1; skipped += 1
                c.write_many(aud + [(HDR + 0x10, struct.pack(">I", awr))])
            else:   # audio, the frame, then the header with the audio position: one round trip
                pw = []
                if time.perf_counter() - ping_t[0] > 0.5:   # a latency probe twice a second, in the same round trip
                    ping_n[0] += 1; ping_t[0] = time.perf_counter(); ping_sent[ping_n[0]] = ping_t[0]
                    pw = [(HDR + 0x30, struct.pack(">I", ping_n[0]))]
                c.write_many(pw + aud + [(BANKED_SLOTS[seq % SLOTS] if a.banked else SLOT0 + (seq % SLOTS) * STEP, fr),   # the probe first: not behind the frame
                                         (HDR, b"STRM" + struct.pack(">IIII", seq, mode, hdr_ahead, awr))])
                next_par ^= 1
            tq = time.perf_counter(); prof["usb"] += tq - tp; pmax["usb"] = max(pmax["usb"], tq - tp); tp = tq
            pmax["late"] = max(pmax["late"], tq - due); pmax["n_late"] += (tq - due) > 0.004
        except Exception as e:        # (IOError, FtdiError) the console was reset or power-cycled: resync and carry on
            print(f"Mac: {e}; reopening the SC64", flush=True)
            try: c.s.close()
            except Exception: pass
            for _ in range(60):
                time.sleep(1)
                try:
                    c = SC64(a.port); c.on_pkt = on_pkt; c.start_reader(); mirror = [None, None]
                    if a.tiles: c.cmd("C", 1, 1)
                    break
                except Exception as e2:
                    print(f"Mac: reopen failed: {e2}", flush=True)
            else:
                raise SystemExit(1)     # run.sh starts a fresh process
        n += 1
        if time.time() - t0 >= 5:
            extra = f", tiles {100 * tiles_sent / max(1, (n - skipped) * rows * cols):.0f} %, skipped {skipped}, dropped {dropped[0]}" + (f", as M {prof_m[0]} S {prof_s[0]}, raised tol {fast_n[0]}, copies {copies_n[0]}, half {half_n[0]}" + (f", yuv fields {hyb_n[0]} (refined tiles {refine_n[0]})" if a.hybrid else "") if a.interlaced and a.dct in ("L", "M") else "") + (f", scene cuts {cuts_n[0]}" if a.burst else "") if a.tiles else ""
            print(f"Mac: {n / (time.time() - t0):.1f} fps sent{extra} | ms/frame " +
                  " ".join(f"{k} {1000 * v / max(1, n):.1f}" for k, v in prof.items()), flush=True)
            if lk["sl"]:
                sl, er = sorted(lk["sl"]), lk["err"]
                print(f"Mac: lock {1 / lk['per']:.3f} Hz, slack ms median {sl[len(sl) // 2]:.1f} min {sl[0]:.1f} "
                      f"max {sl[-1]:.1f}, |err| avg {sum(abs(x) for x in er) / max(1, len(er)):.2f} ms, missed {lk['miss']} ({len(sl)})"
                      + (f", field shifts {lk['shift']}" if a.interlaced else ""), flush=True)
                lk["sl"].clear(); lk["err"].clear(); lk["miss"] = 0; lk["shift"] = 0
            if aud_lv:
                r = sorted(aud_lv)
                f = sorted(aud_ff) or [0]
                print(f"Mac: N64 audio queued ms min {r[0]:.0f} median {r[len(r) // 2]:.0f} max {r[-1]:.0f} | "
                      f"ffmpeg sound ahead ms min {f[0]:.0f} median {f[len(f) // 2]:.0f} | sent {awr / (a.audio_hz * 4):.2f} s "
                      f"of sound, picture {vbk[0] / fps:.2f} s, wall {time.perf_counter() - clock[0]:.2f} s", flush=True)
                aud_lv.clear(); aud_ff.clear()
            if ping_rtt:
                r = sorted(1000 * x for x in ping_rtt)
                print(f"Mac: ping round trip ms min {r[0]:.1f} median {r[len(r) // 2]:.1f} max {r[-1]:.1f} ({len(r)})", flush=True)
                ping_rtt.clear()
            if joy_lat:
                r = sorted(1000 * x for x in joy_lat)
                q = sorted(1000 * x for x in joy_n64) or [0.0]
                print(f"Mac: controller -> Mac ms min {r[0]:.2f} median {r[len(r) // 2]:.2f} p99 {r[len(r) * 99 // 100]:.2f} "
                      f"max {r[-1]:.2f}, >5 ms {sum(x > 5 for x in r)} of {len(r)}; inside N64 median {q[len(q) // 2]:.2f} "
                      f"max {q[-1]:.2f}, stick {joy_state['x']} {joy_state['y']}", flush=True)
                joy_lat.clear(); joy_n64.clear()
            for k in list(ping_sent):
                if time.perf_counter() - ping_sent[k] > 2: del ping_sent[k]
            print(f"Mac: worst frame ms tiles {1000 * pmax['tiles']:.1f} usb {1000 * pmax['usb']:.1f}, written after due max "
                  f"{1000 * pmax['late']:.1f}, > 4 ms {pmax['n_late']}", flush=True)
            for k in pmax: pmax[k] = 0
            for k in prof: prof[k] = 0.0
            tiles_sent = 0; skipped = 0; dropped[0] = 0; prof_s[0] = 0; prof_m[0] = 0; fast_n[0] = 0; copies_n[0] = 0; half_n[0] = 0; hyb_n[0] = 0; refine_n[0] = 0
            n, t0 = 0, time.time()
    if a.record:
        ff.kill()
        nrec, nbytes = c.finish()
        print(f"Mac: recorded {nrec} records, {nbytes / 1e6:.1f} MB -> {a.record} (sdrec.py check {a.record})", flush=True)


if __name__ == "__main__":
    # Ctrl-C / kill: leave at once. A normal interpreter exit can hang on the libusb reader thread's pending bulk
    # read (the process then keeps the FT232H claimed and the next run can't open it); the OS frees the device.
    import signal
    signal.signal(signal.SIGTERM, lambda *_: os._exit(0))
    try:
        main()
    except KeyboardInterrupt:
        sys.stdout.flush()
        os._exit(0)
