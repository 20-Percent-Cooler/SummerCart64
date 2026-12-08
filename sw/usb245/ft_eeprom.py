#!/usr/bin/env python3
"""SC64 FT232H EEPROM (93C56, 256 bytes): back up, show, switch port A between FT1248 (stock) and 245 FIFO, restore.

    ft_eeprom.py backup FILE        raw 256 bytes to FILE (refuses to overwrite)
    ft_eeprom.py show               mode, checksum
    ft_eeprom.py mode fifo|ft1248   change only the port A mode nibble (byte 0 bits 0-3), fix the checksum, verify
    ft_eeprom.py restore FILE       write FILE back word by word, verify

Byte 0 bits 0-3 = port A type: 0 UART, 1 245 FIFO, 2 OPTO, 4 CPU FIFO, 8 FT1248. The checksum is the last word
(FTDI: 0xAAAA, xor each word, rotate left 1). The FT232H loads the EEPROM at power-up: unplug and replug the SC64's
USB after a change. Stop anything using the SC64 (stream.py, sc64deployer) first."""
import os
import struct
import sys
import time

import usb.core
import usb.util

VID, PID = 0x0403, 0x6014
WORDS = 128
MODES = {"fifo": 1, "ft1248": 8}
NAMES = {0: "UART", 1: "245 FIFO", 2: "OPTO", 4: "CPU FIFO", 8: "FT1248"}


def open_dev():
    d = usb.core.find(idVendor=VID, idProduct=PID)
    if d is None: sys.exit("SC64 FT232H not found on USB")
    try:
        if d.is_kernel_driver_active(0): d.detach_kernel_driver(0)
    except Exception:
        pass
    d.set_configuration()
    usb.util.claim_interface(d, 0)
    return d


def read_all(d):
    out = bytearray()
    for a in range(WORDS):
        out += bytes(d.ctrl_transfer(0xC0, 0x90, 0, a, 2, 1000))     # SIO_READ_EEPROM, little-endian word
    return out


def checksum(b):
    c = 0xAAAA
    for a in range(WORDS - 1):
        c ^= struct.unpack_from("<H", b, 2 * a)[0]
        c = ((c << 1) | (c >> 15)) & 0xFFFF
    return c


def write_words(d, new, old):
    for a in range(WORDS):
        w = struct.unpack_from("<H", new, 2 * a)[0]
        if old is None or w != struct.unpack_from("<H", old, 2 * a)[0]:
            d.ctrl_transfer(0x40, 0x91, w, a, None, 1000)              # SIO_WRITE_EEPROM
            time.sleep(0.01)
    back = read_all(d)
    if back != new: sys.exit("VERIFY FAILED: EEPROM differs from what was written (keep the backup!)")


def show(b):
    t = b[0] & 0x0F
    ok = checksum(b) == struct.unpack_from("<H", b, 2 * (WORDS - 1))[0]
    print(f"port A: {NAMES.get(t, t)} (byte0 {b[0]:02x}, byte1 {b[1]:02x}), checksum {'ok' if ok else 'BAD'}")
    return ok


def main():
    if len(sys.argv) < 2: sys.exit(__doc__)
    cmd = sys.argv[1]
    d = open_dev()
    try:
        cur = read_all(d)
        if cmd == "backup":
            f = sys.argv[2]
            if os.path.exists(f): sys.exit(f"{f} exists: not overwriting")
            open(f, "wb").write(cur)
            print(f"saved {len(cur)} bytes to {f}"); show(cur)
        elif cmd == "show":
            show(cur)
        elif cmd == "mode":
            if not show(cur): sys.exit("checksum bad now: not touching it")
            new = bytearray(cur)
            new[0] = (new[0] & 0xF0) | MODES[sys.argv[2]]
            struct.pack_into("<H", new, 2 * (WORDS - 1), checksum(new))
            if new == cur: print("already in that mode"); return
            write_words(d, new, cur)
            print("written + verified:"); show(new)
            print("unplug and replug the SC64 USB cable to load it")
        elif cmd == "restore":
            new = open(sys.argv[2], "rb").read()
            if len(new) != 2 * WORDS: sys.exit("backup must be 256 bytes")
            write_words(d, new, cur)
            print("restored + verified:"); show(new)
            print("unplug and replug the SC64 USB cable to load it")
        else:
            sys.exit(__doc__)
    finally:
        usb.util.release_interface(d, 0)
        usb.util.dispose_resources(d)


if __name__ == "__main__":
    main()
