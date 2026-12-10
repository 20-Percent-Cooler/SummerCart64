#!/usr/bin/env python3
"""Stream recordings for SD card playback (stream.py --record FILE; the sc64stream ROM plays them from the card).

stream.py --record runs the normal encoder with this Recorder in place of the SC64: what would go over USB (the slot
payload, the audio ring bytes, the header words) is kept as one record per frame, so the N64 plays the file exactly as
it would play the live stream, at the same bit rate.

File format "N64STRM1" (all big-endian, 512-byte sectors):
  sector 0       header: "N64STRM1", u32 version (1), mode (header +8 word), ahead (header +0x0C word), records,
                 index sector, index sectors, first record sector (1), audio bytes in all, fps x 1000, film fps x 1000
  sector 1 ...   records back to back: the slot payload (padded to a sector), then its audio (a whole number of
                 sectors: 48 kHz stereo s16be, the ring bytes written with that frame)
  index          per record: u32 payload bytes, u32 audio bytes (records follow each other: offsets add up)

    sdrec.py info FILE           header + bit rate
    sdrec.py check FILE          walk every record: sizes, slot headers (count / flags), the audio running total
"""
import struct
import sys

SECTOR = 512
MAGIC = b"N64STRM1"
HDR_FMT = ">8s10I"


def pad(n):
    return -n % SECTOR


class Recorder:
    """Stands in for sc64.SC64 in stream.py: keeps what would be written to the cart as records of a file."""

    def __init__(self, path, hdr, slot0, step, slots, aud_ring, aud_size, fps, film):
        self.f = open(path, "wb")
        self.f.write(bytes(SECTOR))                      # the header, written at the end
        self.hdr, self.slot0, self.slot_end = hdr, slot0, slot0 + step * slots
        self.aud_ring, self.aud_end = aud_ring, aud_ring + aud_size
        self.fps, self.film = fps, film or 0
        self.index, self.audio, self.payload = [], bytearray(), None
        self.seq, self.mode, self.ahead, self.awr = 0, None, 0, 0
        self.bytes = 0
        self.on_pkt = None
        self.s = self                                   # stream.py closes c.s on errors

    # --- the SC64 calls stream.py makes ---
    def start_reader(self): pass
    def close(self): pass
    def cmd(self, *args): return b""

    def read(self, addr, n):
        if addr == self.hdr + 0x20:                     # ACK: everything recorded so far is applied; no lock reports
            return struct.pack(">III", self.seq, 0, 0)[:n] + bytes(max(0, n - 12))
        return bytes(n)

    def write(self, addr, data):
        self.write_many([(addr, data)])

    def write_many(self, items):
        for addr, d in items:
            if self.aud_ring <= addr < self.aud_end:
                self.audio += d
            elif self.slot0 <= addr < self.slot_end:
                self.payload = bytes(d)
            elif addr == self.hdr and d[:4] == b"STRM" and len(d) >= 20:
                self._record(*struct.unpack(">IIII", d[4:20]))
            # other header words (the audio position alone, latency probes, the ACK reset): not needed on the card

    def _record(self, seq, mode, ahead, awr):
        if seq != self.seq + 1: raise ValueError(f"record: seq {seq} after {self.seq}")
        if self.payload is None: raise ValueError(f"record: seq {seq} without a payload")
        if self.mode is not None and mode != self.mode: raise ValueError("record: the mode changed mid-stream")
        if len(self.audio) % SECTOR: raise ValueError("record: audio not a whole number of sectors")
        self.awr += len(self.audio)
        if awr != self.awr: raise ValueError(f"record: audio position {awr}, recorded {self.awr}")
        self.mode, self.ahead, self.seq = mode, ahead, seq
        p = self.payload
        self.f.write(p + bytes(pad(len(p))) + self.audio)
        self.index.append((len(p), len(self.audio)))
        self.bytes += len(p) + pad(len(p)) + len(self.audio)
        self.payload, self.audio = None, bytearray()

    def finish(self):
        """Index + header; returns (records, bytes)."""
        if not self.index: raise ValueError("record: nothing recorded")
        pos = self.f.tell()
        assert pos % SECTOR == 0
        idx = b"".join(struct.pack(">II", p, a) for p, a in self.index)
        self.f.write(idx + bytes(pad(len(idx))))
        h = struct.pack(HDR_FMT, MAGIC, 1, self.mode, self.ahead, len(self.index), pos // SECTOR,
                        -(-len(idx) // SECTOR), 1, self.awr, int(round(self.fps * 1000)), int(round(self.film * 1000)))
        self.f.seek(0); self.f.write(h + bytes(SECTOR - len(h)))
        self.f.close()
        return len(self.index), pos + len(idx) + pad(len(idx))


def read_header(f):
    f.seek(0)
    v = struct.unpack(HDR_FMT, f.read(struct.calcsize(HDR_FMT)))
    if v[0] != MAGIC: raise ValueError("not an N64STRM1 file")
    keys = ("version", "mode", "ahead", "records", "index_sector", "index_sectors", "first_sector", "audio", "fps", "film")
    return dict(zip(keys, v[1:]))


def read_index(f, h):
    f.seek(h["index_sector"] * SECTOR)
    d = f.read(h["records"] * 8)
    return [struct.unpack_from(">II", d, 8 * i) for i in range(h["records"])]


def main():
    if len(sys.argv) != 3 or sys.argv[1] not in ("info", "check"): sys.exit(__doc__)
    with open(sys.argv[2], "rb") as f:
        h = read_header(f)
        idx = read_index(f, h)
        fps = h["fps"] / 1000
        pay = sum(p + pad(p) for p, _ in idx)
        secs = 0.0
        if sys.argv[1] == "check":
            sec, awr, keys, holds = h["first_sector"], 0, 0, 0
            for i, (p, a) in enumerate(idx):
                f.seek(sec * SECTOR)
                count, flags = struct.unpack(">II", f.read(8))
                if count > 1200 or p < 8: sys.exit(f"record {i + 1}: bad slot header (count {count}, {p} bytes)")
                if a % SECTOR: sys.exit(f"record {i + 1}: audio {a} bytes, not whole sectors")
                keys += flags & 1
                holds += ((flags >> 5) & 7) + 1
                awr += a
                sec += (p + pad(p) + a) // SECTOR
            if sec != h["index_sector"]: sys.exit(f"records end at sector {sec}, the index starts at {h['index_sector']}")
            if awr != h["audio"]: sys.exit(f"audio adds up to {awr}, the header says {h['audio']}")
            secs = holds / fps
            print(f"check OK: {len(idx)} records, {keys} keyframes, {holds} vblanks = {secs:.1f} s")
        secs = secs or (h["audio"] / 192000)
        print(f"mode 0x{h['mode']:x}, ahead 0x{h['ahead']:x}, {h['records']} records, payload {pay / 1e6:.1f} MB, "
              f"audio {h['audio'] / 1e6:.1f} MB ({h['audio'] / 192000:.1f} s), fps {fps:g}, film {h['film'] / 1000:g}; "
              f"{(pay + h['audio']) / secs / 1e6:.2f} MB/s from the card")


if __name__ == "__main__":
    main()
