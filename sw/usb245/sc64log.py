#!/usr/bin/env python3
"""Print the N64's USB log (libdragon debugf with debug_init_usblog) over our own link, like `sc64deployer debug`.

    sc64log.py [--port serial|usb|usb245] [--grep TEXT] [--secs N]

e.g. pibench results: sc64log.py --grep PIB"""
import argparse
import time

from sc64 import SC64

ap = argparse.ArgumentParser()
ap.add_argument("--port", default="usb245")
ap.add_argument("--grep", default="")
ap.add_argument("--secs", type=float, default=1e9)
a = ap.parse_args()
c = SC64(None if a.port == "serial" else a.port)
buf = [""]


def on_pkt(kind, body):
    buf[0] += body.decode("latin1")
    while "\n" in buf[0]:
        line, buf[0] = buf[0].split("\n", 1)
        if a.grep in line:
            print(line[line.find(a.grep):].rstrip() if a.grep else line.rstrip(), flush=True)


c.on_pkt = on_pkt
c.start_reader()
try:
    time.sleep(a.secs)
except KeyboardInterrupt:
    pass
