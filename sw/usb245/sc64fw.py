#!/usr/bin/env python3
"""Back up or update the SC64 firmware over our own link (works in 245 FIFO mode, where the stock deployer can't
talk to the cart). Same steps as `sc64deployer firmware backup/update` (sw/deployer/src/sc64/mod.rs).

    sc64fw.py backup OUT.bin  [--port serial|usb|usb245]
    sc64fw.py update FILE.bin [--port serial|usb|usb245]

Update: state reset (R), the file into SDRAM at 0x00100000 (M), then F (address, length). The cart checks the file,
writes it and restarts; that takes up to ~90 s. Then power-cycle the N64 with the cart's USB unplugged."""
import argparse
import struct
import sys

from sc64 import SC64

FW_SDRAM = 0x0010_0000
STATUS = ["ok", "bad token", "bad checksum", "bad size", "unknown chunk", "read error", "bad address"]

ap = argparse.ArgumentParser()
ap.add_argument("op", choices=["backup", "update"])
ap.add_argument("file")
ap.add_argument("--port", default="usb245")
a = ap.parse_args()
c = SC64(None if a.port == "serial" else a.port)
if c.cmd("v") != b"SCv2": sys.exit("not an SC64")
print("firmware version:", struct.unpack(">HHI", c.cmd("V")))


def slow(cmd, a0, a1, secs):
    """A command whose reply comes after up to secs (the link's own read timeout is short)."""
    old = c.s.timeout
    c.s.timeout = secs
    try:
        return c.cmd(cmd, a0, a1)
    finally:
        c.s.timeout = old


if a.op == "backup":
    st, ln = struct.unpack(">II", slow("f", FW_SDRAM, 0, 60))
    if st != 0: sys.exit(f"backup failed: {STATUS[st] if st < len(STATUS) else st}")
    d = b"".join(c.read(FW_SDRAM + o, min(1 << 20, ln - o)) for o in range(0, ln, 1 << 20))
    open(a.file, "wb").write(d)
    print(f"backup: {ln} bytes -> {a.file}")
else:
    d = open(a.file, "rb").read()
    c.cmd("R")
    for o in range(0, len(d), 1 << 20):
        c.write(FW_SDRAM + o, d[o:o + (1 << 20)])
    if c.read(FW_SDRAM, len(d)) != d: sys.exit("SDRAM verify failed: nothing flashed")
    print(f"{len(d)} bytes in SDRAM, flashing (up to 90 s, don't unplug) ...")
    st = struct.unpack(">I", slow("F", FW_SDRAM, len(d), 120))[0]
    print("update:", STATUS[st] if st < len(STATUS) else st)
    if st != 0: sys.exit(1)
c.s.close()
