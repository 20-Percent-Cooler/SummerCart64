#!/usr/bin/env python3
"""USB link benchmark: SC64 SDRAM write/read speed and command round trip, serial driver vs libusb.
    usbbench.py [serial|usb] [MiB]      (stop stream.py first; the ROM may be running)"""
import sys, time, os
from sc64 import SC64

port = sys.argv[1] if len(sys.argv) > 1 else "serial"
mib = int(sys.argv[2]) if len(sys.argv) > 2 else 16
c = SC64(None if port == "serial" else port)
c.start_reader()
ADDR = 0x03000000                     # SDRAM 48 MiB: clear of the ROM, header and frame slots
blk = os.urandom(1 << 20)
for label, size in (("write 1 MiB x", 1 << 20), ("write 64 KiB x", 1 << 16)):
    n = (mib << 20) // size
    t = time.perf_counter()
    for i in range(n): c.write(ADDR + (i * size) % (16 << 20), blk[:size])
    dt = time.perf_counter() - t
    print(f"{label}{n}: {mib / dt:.1f} MB/s ({dt / n * 1000:.2f} ms each)")
t = time.perf_counter()
for i in range(mib): c.read(ADDR + (i << 20) % (16 << 20), 1 << 20)
dt = time.perf_counter() - t
print(f"read 1 MiB x{mib}: {mib / dt:.1f} MB/s")
c.write(ADDR, blk)
ok = c.read(ADDR, 1 << 20) == blk
print("verify 1 MiB:", "ok" if ok else "BAD")
rt = []
for i in range(200):
    t = time.perf_counter(); c.cmd("v"); rt.append((time.perf_counter() - t) * 1000)
rt.sort()
print(f"round trip (identifier cmd): median {rt[100]:.2f} ms min {rt[0]:.2f} max {rt[-1]:.2f}")
c.s.close()
