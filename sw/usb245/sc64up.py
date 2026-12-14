#!/usr/bin/env python3
"""Upload a ROM (<= 64 MiB - shadow, .z64 big-endian) and boot it, like `sc64deployer upload`, over our own link
(works in 245 FIFO mode, where the stock deployer can't talk to the cart).

    sc64up.py ROM.z64 [--port serial|usb|usb245]

Then press Reset on the console (a power cycle wipes the SDRAM). Config IDs (sw/deployer/src/sc64/types.rs):
2 ROM shadow, 14 ROM extended, 5 boot mode (1 = ROM through the bootloader)."""
import argparse
import sys

from sc64 import SC64

ap = argparse.ArgumentParser()
ap.add_argument("rom")
ap.add_argument("--port", default="serial")
ap.add_argument("--boot-mode", type=int, default=1, choices=(1, 3),
                help="1 = through the cart's bootloader (default), 3 = direct: the console's own IPL reads the ROM header")
a = ap.parse_args()
d = open(a.rom, "rb").read()
if d[0] != 0x80: sys.exit("not a big-endian .z64")   # byte 0 0x80; bytes 1-3 = the PI timing the IPL programs
if d[:4] != b"\x80\x37\x12\x40": print(f"note: non-standard PI timing in the header: {d[:4].hex()}")
if len(d) > 0x4000000 - 0x20000: sys.exit("too big: the top 128 KiB of SDRAM hold the save and the SD buffer")
if len(d) > 0x4000000 - 0x800000: print("note: over 56 MiB - the ROM must not use libdragon's USB log (it writes at 56 MiB, usb.h DEBUG_ADDRESS_SIZE)")
c = SC64(None if a.port == "serial" else a.port)
if c.cmd("v") != b"SCv2": sys.exit("not an SC64")
for o in range(0, len(d), 1 << 20):
    c.write(o, d[o:o + (1 << 20)])
c.cmd("C", 2, 0)
c.cmd("C", 14, 0)
c.cmd("C", 5, a.boot_mode)
ok = all(c.read(o, min(1 << 20, len(d) - o)) == d[o:o + (1 << 20)] for o in range(0, len(d), 1 << 20))   # 1 MiB reads: one big read times out
print(f"uploaded {len(d)} bytes, verify {'ok' if ok else 'BAD'}, boot mode {'ROM' if a.boot_mode == 1 else 'direct ROM'}")
c.s.close()
sys.exit(0 if ok else 1)
