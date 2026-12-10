#!/usr/bin/env python3
"""The real N64's controller 1 drives player 1 in the ares emulator (our ares fork, ARES_SC64=1).

    joybridge.py [--real usb245] [--ares tcp]

The real console runs the sc64stream ROM (its waiting screen is fine): it sends every controller change to the Mac as
a "JOY keys x y ..." log line. Each one goes to ares as SC64 command 'J' (the controller's raw reply word), which the
emulator returns to the game instead of its own input. Ctrl-C hands controller 1 back to ares.
Holds the SC64's USB (stop stream.py / sc64log.py first).
"""
import argparse
import re
import sys
import time

from sc64 import SC64

JOY = re.compile(rb"JOY ([0-9A-F]{4}) (-?\d+) (-?\d+)")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--real", default="usb245", help="the real SC64 (default usb245)")
    ap.add_argument("--ares", default="tcp", help="the emulator's SC64 socket (tcp or tcp:PORT)")
    a = ap.parse_args()
    emu = [None]
    last_try = [0.0]

    def send(word):
        """to ares; reconnects (at most once a second) if the emulator was restarted"""
        for _ in range(2):
            if emu[0] is None:
                if time.time() - last_try[0] < 1: return
                last_try[0] = time.time()
                try:
                    emu[0] = SC64(a.ares); print("connected to ares", flush=True)
                except OSError:
                    return
            try:
                emu[0].cmd("J", word, 1); return
            except Exception:
                try: emu[0].s.close()
                except Exception: pass
                emu[0] = None
    real = SC64(a.real)
    log = [b""]
    n = [0]

    def on_pkt(kind, body):
        if kind != "U": return
        log[0] += body[4:]
        *lines, log[0] = log[0].split(b"\n")
        for l in lines:
            m = JOY.search(l)
            if not m: continue
            keys, x, y = int(m[1], 16), int(m[2]), int(m[3])
            word = 0 if keys == 0xFFFF else keys << 16 | (x & 0xFF) << 8 | (y & 0xFF)   # FFFF: no controller
            send(word)
            n[0] += 1
            if keys != 0xFFFF and n[0] % 20 == 1:
                print(f"controller {keys:04X} stick {x} {y}", flush=True)

    real.on_pkt = on_pkt
    real.start_reader()
    real.cmd("C", 1, 1)                                   # ROM_WRITE_ENABLE, then the flag that turns the
    real.write(0x02000034, b"JOYB")                       # real console's SD menu off while bridging
    print("bridging the real controller 1 into ares (Ctrl-C to stop)", flush=True)
    try:
        while True:
            time.sleep(1)
    except KeyboardInterrupt:
        pass
    finally:
        for f in (lambda: emu[0].cmd("J", 0, 0), lambda: real.write(0x02000034, bytes(4))):
            try: f()
            except Exception: pass


if __name__ == "__main__":
    main()
