#!/usr/bin/env python3
"""SD card access over the SC64 USB link (works in 245 FIFO mode, where the stock sc64deployer can't talk to the cart).

    sc64sd.py info                         card status, partition, filesystem, free space
    sc64sd.py ls [/path]                   list a directory
    sc64sd.py get /path/file OUT           copy a file off the card
    sc64sd.py put LOCAL /path/file --yes   create the file, or replace it (any size)
    sc64sd.py rm /path/file --yes          delete a file (or an empty directory)
    sc64sd.py mkdir /path/dir --yes        create a directory
    sc64sd.py replace /path/file NEW --yes same-size overwrite in place (only the file's data sectors)

Writes need --yes (without it: a dry run that says what would happen). Writing is FAT32 only (the SC64 menu's
usual format); exFAT is read-only here. Write order is crash-safe: data, then the FAT chain (every FAT copy), then
the directory entry; a replaced file's old chain is freed last, so an interruption never loses the old file (at worst
it leaks the new clusters, which a fsck reclaims).

The N64 must be powered OFF (USB cable in): the cart gives the SD card to USB only while the console's cold reset line
is low (sd_try_lock / SD_LOCK_N64 in sw/controller/src).
Protocol (sw/deployer/src/sc64/mod.rs): 'i' [arg, op] op 0 deinit / 1 init / 2 status / 3 info; 's' / 'S' [buffer
address, sector count] + 4-byte sector = SD <-> cart SDRAM buffer, then 'm' / 'M' memory read / write.
--image FILE runs everything on a raw disk image instead of the cart (for testing).
"""
import argparse, io, os, struct, sys, time

BUF = 0x03FE0000        # the deployer's SD buffer in cart SDRAM (128 KiB)
BUF_SECTORS = 256
CHUNK = 4 << 20         # files go to / come from the card in pieces of this size (never whole: GB recordings)
RESULTS = ["OK", "no card in slot", "not initialized", "invalid argument", "invalid address", "invalid operation"]


class SDError(IOError):
    pass


class SD:
    def __init__(self, port="usb245"):
        from sc64 import SC64
        self.c = SC64(port)
        if self.c.cmd("v") != b"SCv2": raise SDError("not an SC64")
        self.inited = False

    def _raw(self, cmd, a0, a1, data=b""):
        """Command whose ERR reply still carries a result code (the deployer's ignore_error)."""
        c = self.c
        c.send(cmd, a0, a1, data)
        while True:
            hdr = c._read_exact(4)
            while hdr[:3] not in (b"CMP", b"ERR", b"PKT"): hdr = hdr[1:] + c._read_exact(1)
            ln = struct.unpack(">I", c._read_exact(4))[0]
            body = c._read_exact(ln) if ln else b""
            if hdr[:3] == b"PKT": continue
            if hdr[3:] != cmd.encode(): raise SDError(f"reply {hdr} for {cmd}")
            return body

    @staticmethod
    def _check(body, what):
        code = struct.unpack(">I", body[:4])[0] if len(body) >= 4 else -1
        if code != 0:
            name = "SD card is locked by the N64 side (power the N64 off)" if code == 30 else \
                (RESULTS[code] if 0 <= code < len(RESULTS) else f"SD error {code}")
            raise SDError(f"{what}: {name}")

    def status(self):
        b = self._raw("i", 0, 2)
        s = struct.unpack(">I", b[4:8])[0]
        return dict(inserted=bool(s & 1), initialized=bool(s & 2), block=bool(s & 4), mhz50=bool(s & 8), swap=bool(s & 16))

    def open(self):
        if not self.status()["inserted"]: raise SDError("no SD card in the slot")
        self._check(self._raw("i", 0, 1), "init")
        self.inited = True

    def read(self, sector, count):
        out = []
        while count:
            n = min(count, BUF_SECTORS)
            self._check(self._raw("s", BUF, n, struct.pack(">I", sector)), f"read sector {sector}")
            out.append(self.c.read(BUF, n * 512))
            sector += n; count -= n
        return b"".join(out)

    def write(self, sector, data):
        assert len(data) % 512 == 0
        for o in range(0, len(data), BUF_SECTORS * 512):
            chunk = data[o:o + BUF_SECTORS * 512]
            self.c.write(BUF, chunk)
            self._check(self._raw("S", BUF, len(chunk) // 512, struct.pack(">I", sector + o // 512)),
                        f"write sector {sector + o // 512}")

    def close(self):
        try:
            if self.inited: self._raw("i", 0, 0)     # deinit; never a card the N64 side holds
        finally: self.c.s.close()


class ImageDev:
    """A raw disk image with the same read/write interface (tests)."""
    def __init__(self, path): self.f = open(path, "r+b")
    def open(self): pass
    def read(self, sector, count):
        self.f.seek(sector * 512); d = self.f.read(count * 512)
        if len(d) != count * 512: raise SDError("image: read past the end")
        return d
    def write(self, sector, data):
        assert len(data) % 512 == 0
        self.f.seek(sector * 512); self.f.write(data)
    def close(self): self.f.close()


def fat_datetime(t=None):
    tm = time.localtime(t)
    d = ((tm.tm_year - 1980) << 9) | (tm.tm_mon << 5) | tm.tm_mday
    s = (tm.tm_hour << 11) | (tm.tm_min << 5) | (tm.tm_sec // 2)
    return d, s


def lfn_checksum(short11):
    s = 0
    for b in short11: s = (((s & 1) << 7) + (s >> 1) + b) & 0xFF
    return s


SHORT_OK = set(b"ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789$%'-_@~`!(){}^#&")


class FS:
    """FAT32 (read/write) and exFAT (read-only)."""

    def __init__(self, sd):
        self.sd = sd
        s0 = sd.read(0, 1)
        if s0[510:512] != b"\x55\xaa": raise SDError("sector 0: no boot signature")
        self.part = 0
        if s0[3:11] != b"EXFAT   " and s0[82:90] != b"FAT32   ":       # an MBR: first partition
            typ, lba = s0[0x1BE + 4], struct.unpack("<I", s0[0x1BE + 8:0x1BE + 12])[0]
            if typ == 0 or lba == 0: raise SDError("MBR: no first partition")
            self.part = lba
        b = sd.read(self.part, 1)
        if b[3:11] == b"EXFAT   ":
            self.kind = "exFAT"
            self.fat = self.part + struct.unpack("<I", b[80:84])[0]
            self.heap = self.part + struct.unpack("<I", b[88:92])[0]
            self.nclus = struct.unpack("<I", b[92:96])[0]
            self.root = struct.unpack("<I", b[96:100])[0]
            if b[108] != 9: raise SDError("exFAT: sector size not 512")
            self.spc = 1 << b[109]
            self.nfats, self.fatsz = 1, struct.unpack("<I", b[84:88])[0]
        elif b[82:90] == b"FAT32   ":
            self.kind = "FAT32"
            bps, self.spc, res, self.nfats = struct.unpack("<HBHB", b[11:17])
            if bps != 512: raise SDError("FAT32: sector size not 512")
            totsec = struct.unpack("<I", b[32:36])[0] or struct.unpack("<H", b[19:21])[0]
            self.fatsz, self.root = struct.unpack("<I", b[36:40])[0], struct.unpack("<I", b[44:48])[0]
            self.fsinfo = struct.unpack("<H", b[48:50])[0]
            extflags = struct.unpack("<H", b[40:42])[0]
            if extflags & 0x80: raise SDError("FAT32 with FAT mirroring disabled: not supported")
            self.fat = self.part + res
            self.heap = self.part + res + self.nfats * self.fatsz
            self.nclus = (totsec - (self.heap - self.part)) // self.spc
        else:
            raise SDError("not FAT32 or exFAT")
        self.cbytes = self.spc * 512
        self._fatcache = {}
        self._dirty = set()

    # ---- FAT ----
    def csec(self, cl):
        return self.heap + (cl - 2) * self.spc

    def _fatsec(self, sec):
        if sec not in self._fatcache: self._fatcache[sec] = bytearray(self.sd.read(self.fat + sec, 1))
        return self._fatcache[sec]

    def _fatload(self, sec, n):
        """Read n FAT sectors from sec into the cache in one transfer."""
        if all(s in self._fatcache for s in range(sec, sec + n)): return
        d = self.sd.read(self.fat + sec, n)
        for i in range(n):
            if sec + i not in self._fatcache: self._fatcache[sec + i] = bytearray(d[i * 512:(i + 1) * 512])

    def getfat(self, cl):
        sec, off = divmod(cl * 4, 512)
        v = struct.unpack("<I", self._fatsec(sec)[off:off + 4])[0]
        return v & 0x0FFFFFFF if self.kind == "FAT32" else v

    def setfat(self, cl, v):
        assert self.kind == "FAT32" and 2 <= cl < self.nclus + 2
        sec, off = divmod(cl * 4, 512)
        s = self._fatsec(sec)
        old = struct.unpack("<I", s[off:off + 4])[0]
        s[off:off + 4] = struct.pack("<I", (old & 0xF0000000) | (v & 0x0FFFFFFF))
        self._dirty.add(sec)

    def flushfat(self):
        """Write the changed FAT sectors to every FAT copy (runs of sectors in one transfer)."""
        secs = sorted(self._dirty)
        i = 0
        while i < len(secs):
            j = i
            while j + 1 < len(secs) and secs[j + 1] == secs[j] + 1: j += 1
            data = b"".join(bytes(self._fatcache[s]) for s in secs[i:j + 1])
            for k in range(self.nfats):
                self.sd.write(self.fat + k * self.fatsz + secs[i], data)
            i = j + 1
        self._dirty.clear()

    def chain(self, first, size=None, contiguous=False):
        if first < 2: return []
        if contiguous:
            n = -(-size // self.cbytes) if size else 1
            return list(range(first, first + n))
        out, cl = [], first
        end = 0x0FFFFFF8 if self.kind == "FAT32" else 0xFFFFFFF7
        while 2 <= cl < end:
            if cl >= self.nclus + 2: raise SDError(f"bad cluster {cl} in a chain")
            out.append(cl)
            if len(out) > self.nclus: raise SDError("FAT chain loop")
            cl = self.getfat(cl)
        return out

    def _fsinfo(self):
        return bytearray(self.sd.read(self.part + self.fsinfo, 1))

    def free_hint(self):
        fi = self._fsinfo()
        if fi[0:4] != b"RRaA" or fi[484:488] != b"rrAa": return None, 2
        free, nxt = struct.unpack("<II", fi[488:496])
        return (None if free == 0xFFFFFFFF else free), (nxt if 2 <= nxt < self.nclus + 2 else 2)

    def count_free(self):
        n = 0
        last = -(-(self.nclus + 2) * 4 // 512)
        for sec in range(0, last, BUF_SECTORS):
            d = self.sd.read(self.fat + sec, min(BUF_SECTORS, last - sec))
            for k in range(0, len(d), 4):
                cl = sec * 128 + k // 4
                if 2 <= cl < self.nclus + 2 and struct.unpack("<I", d[k:k + 4])[0] & 0x0FFFFFFF == 0: n += 1
        return n

    def allocate(self, n):
        """n free clusters (searching from the FSInfo hint, wrapping), not linked yet."""
        if n == 0: return []
        _, start = self.free_hint()
        out, cl, seen = [], start, 0
        taken = getattr(self, "_taken", set())
        while len(out) < n:
            if seen >= self.nclus: raise SDError(f"card full: needed {n} clusters, found {len(out)}")
            sec = cl * 4 // 512
            base = sec - sec % 64
            self._fatload(base, min(64, self.fatsz - base))
            if self.getfat(cl) == 0 and cl not in taken: out.append(cl)
            seen += 1
            cl = cl + 1 if cl + 1 < self.nclus + 2 else 2
        self._next = cl
        self._taken = taken | set(out)
        return out

    def link(self, clusters):
        for a, b in zip(clusters, clusters[1:]): self.setfat(a, b)
        if clusters: self.setfat(clusters[-1], 0x0FFFFFFF)

    def free_chain(self, clusters):
        for c in clusters: self.setfat(c, 0)

    def update_fsinfo(self, delta):
        fi = self._fsinfo()
        if fi[0:4] != b"RRaA" or fi[484:488] != b"rrAa": return
        free, nxt = struct.unpack("<II", fi[488:496])
        if free != 0xFFFFFFFF:
            free = free + delta
            if not 0 <= free <= self.nclus: free = 0xFFFFFFFF
        nxt = getattr(self, "_next", nxt)
        fi[488:496] = struct.pack("<II", free, nxt)
        self.sd.write(self.part + self.fsinfo, bytes(fi))

    def write_data(self, clusters, data):
        """data (bytes or a file object) into the clusters, zero-padded to whole clusters; read and written CHUNK at a
        time, so a GB file never sits in memory."""
        src = io.BytesIO(data) if isinstance(data, (bytes, bytearray)) else data
        i = 0
        while i < len(clusters):
            j = i
            while j + 1 < len(clusters) and clusters[j + 1] == clusters[j] + 1: j += 1
            sec, left = self.csec(clusters[i]), (j + 1 - i) * self.cbytes
            while left:
                n = min(left, CHUNK)
                d = src.read(n)
                self.sd.write(sec, d + bytes(n - len(d)))
                sec += n // 512; left -= n
            i = j + 1

    def same(self, ent, f):
        """The file on the card equals file object f (compared CHUNK at a time)."""
        f.seek(0)
        left = ent["size"]
        for s, n in self.file_sectors(ent):
            for o in range(0, n, CHUNK // 512):
                k = min(CHUNK // 512, n - o)
                card = self.sd.read(s + o, k)[:min(k * 512, left)]
                if card != f.read(len(card)): return False
                left -= len(card)
        return left == 0 and f.read(1) == b""

    # ---- directories ----
    def _dirclusters(self, d):
        return self.chain(d[0], d[2], d[1])

    def _slotpos(self, clusters, idx):
        """32-byte slot idx in a directory -> (sector, byte offset)."""
        o = idx * 32
        return self.csec(clusters[o // self.cbytes]) + (o % self.cbytes) // 512, o % 512

    def listdir(self, d, raw=False):
        """d = (first cluster, contiguous, size) -> [dict(name, short, dir, first, size, contiguous, slots)]"""
        clusters = self._dirclusters(d)
        data = b"".join(self.sd.read(self.csec(c), self.spc) for c in clusters)
        out = []
        if self.kind == "FAT32":
            lfn, lfn_slots, lfn_sum = {}, [], None
            for i in range(len(data) // 32):
                e = data[i * 32:i * 32 + 32]
                if e[0] == 0: break
                if e[0] == 0xE5: lfn, lfn_slots = {}, []; continue
                if e[11] == 0x0F:
                    if e[0] & 0x40: lfn, lfn_slots, lfn_sum = {}, [], e[13]
                    lfn[e[0] & 0x1F] = e[1:11] + e[14:26] + e[28:32]; lfn_slots.append(i); continue
                if e[11] & 0x08: lfn, lfn_slots = {}, []; continue       # volume label
                short = bytes(e[0:11])
                if lfn and lfn_sum == lfn_checksum(short):
                    name = b"".join(lfn[k] for k in sorted(lfn)).decode("utf-16-le").split("\0")[0]
                else:
                    base, ext = e[0:8].decode("latin1").rstrip(), e[8:11].decode("latin1").rstrip()
                    if e[12] & 0x08: base = base.lower()        # NT lower-case flags (no LFN for 8.3 names)
                    if e[12] & 0x10: ext = ext.lower()
                    name = base + ("." + ext if ext else "")
                    lfn_slots = []
                slots = lfn_slots + [i]
                lfn, lfn_slots = {}, []
                if name in (".", ".."):
                    if raw: out.append(dict(name=name, short=short, dir=True, slots=slots, first=0, size=0,
                                            contiguous=False))
                    continue
                first = struct.unpack("<H", e[20:22])[0] << 16 | struct.unpack("<H", e[26:28])[0]
                out.append(dict(name=name, short=short, dir=bool(e[11] & 0x10), first=first,
                                size=struct.unpack("<I", e[28:32])[0], contiguous=False, slots=slots))
        else:
            o = 0
            while o < len(data):
                t = data[o]
                if t == 0: break
                if t == 0x85:
                    n2 = data[o + 1]; attr = struct.unpack("<H", data[o + 4:o + 6])[0]
                    st = data[o + 32:o + 64]
                    if st[0] != 0xC0: raise SDError("exFAT: file entry without stream extension")
                    nlen, first, size = st[3], struct.unpack("<I", st[20:24])[0], struct.unpack("<Q", st[24:32])[0]
                    name = b"".join(data[o + 64 + 32 * i + 2:o + 64 + 32 * i + 32] for i in range(n2 - 1))
                    name = name.decode("utf-16-le")[:nlen]
                    out.append(dict(name=name, dir=bool(attr & 0x10), first=first, size=size,
                                    contiguous=bool(st[1] & 2), slots=[]))
                    o += 32 * (n2 + 1); continue
                o += 32
        return out

    def rootdir(self):
        return (self.root, False, None)

    def _entdir(self, ent):
        return (ent["first"], ent["contiguous"], ent["size"] if self.kind == "exFAT" else None)

    def lookup(self, path):
        """-> (entry or None, parent dir tuple, last name). Raises if a parent is missing."""
        parts = [p for p in path.split("/") if p]
        if not parts: return None, self.rootdir(), ""
        d = self.rootdir()
        for i, p in enumerate(parts):
            ents = [e for e in self.listdir(d) if e["name"].lower() == p.lower()]
            if i == len(parts) - 1:
                return (ents[0] if ents else None), d, p
            if not ents: raise SDError(f"not found: /{'/'.join(parts[:i + 1])}")
            if not ents[0]["dir"]: raise SDError(f"not a directory: {p}")
            d = self._entdir(ents[0])

    def file_sectors(self, ent):
        """Sector runs [(start, count)] covering the file's size."""
        need = -(-ent["size"] // 512)
        runs = []
        for cl in self.chain(ent["first"], ent["size"], ent["contiguous"]):
            if need <= 0: break
            n = min(self.spc, need)
            s = self.csec(cl)
            if runs and runs[-1][0] + runs[-1][1] == s: runs[-1] = (runs[-1][0], runs[-1][1] + n)
            else: runs.append((s, n))
            need -= n
        if need > 0: raise SDError("cluster chain shorter than the file size")
        return runs

    def readfile(self, ent):
        return b"".join(self.sd.read(s, n) for s, n in self.file_sectors(ent))[:ent["size"]]

    # ---- FAT32 writing ----
    def _need_fat32(self):
        if self.kind != "FAT32": raise SDError("writing needs FAT32 (this card is exFAT)")

    @staticmethod
    def _valid_name(name):
        if not name or name in (".", "..") or len(name) > 255: return False
        return not any(ch in name for ch in '\\/:*?"<>|') and all(ord(ch) >= 32 for ch in name) \
            and not name.endswith((" ", "."))

    def _shortname(self, name, existing):
        """-> (11-byte short name, NT case flags, needs LFN)"""
        base, dot, ext = name.rpartition(".")
        if not dot: base, ext = name, ""
        def plain(s, n):
            return 0 < len(s) <= n and all(ord(c) < 128 and c.upper().encode()[0] in SHORT_OK for c in s)
        if plain(base, 8) and (ext == "" or plain(ext, 3)) and \
                (base == base.upper() or base == base.lower()) and (ext == ext.upper() or ext == ext.lower()):
            short = base.upper().ljust(8).encode() + ext.upper().ljust(3).encode()
            flags = (0x08 if base != base.upper() else 0) | (0x10 if ext and ext != ext.upper() else 0)
            if short in existing: raise SDError("a different file already has that short name")
            return short, flags, False
        def clean(s):
            s = "".join(c for c in s.upper() if c not in " .")
            return "".join(c if ord(c) < 128 and c.encode()[0] in SHORT_OK else "_" for c in s)
        b, e = clean(base) or "FILE", clean(ext)[:3]
        for n in range(1, 1000000):
            tail = f"~{n}"
            short = (b[:8 - len(tail)] + tail).ljust(8).encode() + e.ljust(3).encode()
            if short not in existing: return short, 0, True
        raise SDError("no free short name")

    def _find_slots(self, d, k):
        """Index of k free consecutive slots in directory d, growing it by zeroed clusters if needed.
        -> (directory clusters, first slot index)"""
        clusters = self._dirclusters(d)
        data = b"".join(self.sd.read(self.csec(c), self.spc) for c in clusters)
        n = len(data) // 32
        run, start = 0, n
        for i in range(n):
            t = data[i * 32]
            if t == 0:                                   # end marker: everything from here on is free
                if n - i >= k: return clusters, i
                start = i - run if run else i
                break
            if t == 0xE5:
                run += 1
                if run == k: return clusters, i - k + 1
            else:
                run = 0
        else:
            start = n - run                              # trailing deleted slots continue into the new cluster
        need = start + k - n
        new = self.allocate(-(-need * 32 // self.cbytes))
        for c in new: self.write_data([c], b"")          # zeroed (also gives the end marker)
        self.link(clusters[-1:] + new)                   # old last -> new..., new terminated
        self.flushfat()
        self.update_fsinfo(-len(new))
        return clusters + new, start

    def _write_slots(self, clusters, first, entries):
        """entries (32 bytes each) into consecutive slots, one read-modify-write per sector."""
        bysec = {}
        for j, e in enumerate(entries):
            sec, off = self._slotpos(clusters, first + j)
            bysec.setdefault(sec, []).append((off, e))
        for sec, items in bysec.items():
            s = bytearray(self.sd.read(sec, 1))
            for off, e in items: s[off:off + 32] = e
            self.sd.write(sec, bytes(s))

    def _make_entries(self, name, short, flags, lfn, attr, first, size):
        d, t = fat_datetime()
        se = bytearray(32)
        se[0:11] = short; se[11] = attr; se[12] = flags
        se[14:16] = struct.pack("<H", t); se[16:18] = struct.pack("<H", d); se[18:20] = struct.pack("<H", d)
        se[20:22] = struct.pack("<H", first >> 16); se[22:24] = struct.pack("<H", t); se[24:26] = struct.pack("<H", d)
        se[26:28] = struct.pack("<H", first & 0xFFFF); se[28:32] = struct.pack("<I", size)
        if not lfn: return [bytes(se)]
        u = name.encode("utf-16-le")
        chars = [u[i:i + 2] for i in range(0, len(u), 2)]
        if len(chars) % 13: chars = chars + [b"\0\0"] + [b"\xff\xff"] * (12 - len(chars) % 13)
        parts = [chars[i:i + 13] for i in range(0, len(chars), 13)]
        ck = lfn_checksum(short)
        out = []
        for seq in range(len(parts), 0, -1):
            p = parts[seq - 1]
            e = bytearray(32)
            e[0] = seq | (0x40 if seq == len(parts) else 0)
            e[1:11] = b"".join(p[0:5]); e[11] = 0x0F; e[12] = 0; e[13] = ck
            e[14:26] = b"".join(p[5:11]); e[26:28] = b"\0\0"; e[28:32] = b"".join(p[11:13])
            out.append(bytes(e))
        return out + [bytes(se)]

    def _add_entry(self, d, name, attr, first, size):
        if not self._valid_name(name): raise SDError(f"invalid FAT name: {name!r}")
        existing = {e["short"] for e in self.listdir(d, raw=True)}
        short, flags, lfn = self._shortname(name, existing)
        entries = self._make_entries(name, short, flags, lfn, attr, first, size)
        clusters, slot = self._find_slots(d, len(entries))
        self._write_slots(clusters, slot, entries)

    def _set_entry(self, d, ent, first, size):
        """Point an existing short entry at a new chain / size (one sector write) and touch its modify time."""
        clusters = self._dirclusters(d)
        sec, off = self._slotpos(clusters, ent["slots"][-1])
        s = bytearray(self.sd.read(sec, 1))
        dt, t = fat_datetime()
        s[off + 20:off + 22] = struct.pack("<H", first >> 16); s[off + 26:off + 28] = struct.pack("<H", first & 0xFFFF)
        s[off + 28:off + 32] = struct.pack("<I", size)
        s[off + 22:off + 24] = struct.pack("<H", t); s[off + 24:off + 26] = struct.pack("<H", dt)
        s[off + 18:off + 20] = struct.pack("<H", dt)
        self.sd.write(sec, bytes(s))

    def put(self, path, data, size=None):
        """data: bytes, or a file object of `size` bytes"""
        self._need_fat32()
        if size is None: size = len(data)
        ent, d, name = self.lookup(path)
        if ent and ent["dir"]: raise SDError("is a directory")
        if not ent and not self._valid_name(name): raise SDError(f"invalid FAT name: {name!r}")
        n = -(-size // self.cbytes)
        new = self.allocate(n)
        self.write_data(new, data)                       # 1. data
        self.link(new); self.flushfat()                  # 2. chain in every FAT
        first = new[0] if new else 0
        if ent:                                          # 3. switch the entry, 4. free the old chain
            old = self.chain(ent["first"])
            self._set_entry(d, ent, first, size)
            self.free_chain(old); self.flushfat()
            self.update_fsinfo(len(old) - n)
            return "replaced", len(old), n
        self._add_entry(d, name, 0x20, first, size)
        self.update_fsinfo(-n)
        return "created", 0, n

    def rm(self, path):
        self._need_fat32()
        ent, d, name = self.lookup(path)
        if not ent: raise SDError(f"not found: {path}")
        if ent["dir"] and self.listdir(self._entdir(ent)): raise SDError("directory not empty")
        clusters = self._dirclusters(d)
        old = self.chain(ent["first"])
        for i in ent["slots"]:                           # 1. entries deleted
            sec, off = self._slotpos(clusters, i)
            s = bytearray(self.sd.read(sec, 1)); s[off] = 0xE5; self.sd.write(sec, bytes(s))
        self.free_chain(old); self.flushfat()            # 2. clusters freed
        self.update_fsinfo(len(old))
        return len(old)

    def mkdir(self, path):
        self._need_fat32()
        ent, d, name = self.lookup(path)
        if ent: raise SDError("already exists")
        if not self._valid_name(name): raise SDError(f"invalid FAT name: {name!r}")
        c = self.allocate(1)
        dt, t = fat_datetime()
        def dot(nm, cl):
            e = bytearray(32); e[0:11] = nm; e[11] = 0x10
            e[14:16] = struct.pack("<H", t); e[16:18] = struct.pack("<H", dt); e[18:20] = struct.pack("<H", dt)
            e[20:22] = struct.pack("<H", cl >> 16); e[22:24] = struct.pack("<H", t); e[24:26] = struct.pack("<H", dt)
            e[26:28] = struct.pack("<H", cl & 0xFFFF)
            return bytes(e)
        parent = 0 if d[0] == self.root else d[0]
        self.write_data(c, dot(b".          ", c[0]) + dot(b"..         ", parent))
        self.link(c); self.flushfat()
        self._add_entry(d, name, 0x10, c[0], 0)
        self.update_fsinfo(-1)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", choices=["info", "ls", "get", "put", "rm", "mkdir", "replace", "fsck"])
    ap.add_argument("a", nargs="?", default="/")
    ap.add_argument("b", nargs="?")
    ap.add_argument("--yes", action="store_true", help="really write")
    ap.add_argument("--port", default="usb245")
    ap.add_argument("--image", help="raw disk image instead of the cart (tests)")
    a = ap.parse_args()
    sd = ImageDev(a.image) if a.image else SD(a.port)
    try:
        sd.open()
        fs = FS(sd)
        if a.cmd == "info":
            free, _ = fs.free_hint() if fs.kind == "FAT32" else (None, 0)
            print(f"{'image ' + a.image if a.image else 'card ' + str(sd.status())}\npartition at sector {fs.part}, "
                  f"{fs.kind}, {fs.cbytes // 1024} KiB clusters, {fs.nclus} clusters, data at sector {fs.heap}"
                  + (f", FSInfo free {free} clusters = {free * fs.cbytes / 2**30:.2f} GiB" if free is not None else ""))
        elif a.cmd == "fsck":
            # read-only consistency: FAT copies identical (first 64 sectors), FSInfo free count vs a real count
            same = fs.sd.read(fs.fat, 64) == fs.sd.read(fs.fat + fs.fatsz, 64) if fs.nfats > 1 else True
            free, _ = fs.free_hint()
            real = fs.count_free()
            print(f"FAT copies agree (first 64 sectors): {same}; FSInfo free {free}, counted {real}")
        elif a.cmd == "ls":
            ent, d, _ = fs.lookup(a.a)
            if ent:
                if not ent["dir"]: raise SDError("not a directory")
                d = fs._entdir(ent)
            elif a.a.strip("/"): raise SDError(f"not found: {a.a}")
            for e in fs.listdir(d):
                print(f"{'<DIR>' if e['dir'] else e['size']:>12}  {e['name']}")
        elif a.cmd == "get":
            ent, _, _ = fs.lookup(a.a)
            if not ent: raise SDError(f"not found: {a.a}")
            if ent["dir"]: raise SDError("is a directory")
            data = fs.readfile(ent)
            open(a.b, "wb").write(data)
            print(f"read {len(data)} bytes -> {a.b}")
        elif a.cmd == "put":
            size = os.path.getsize(a.a)
            ent, d, name = fs.lookup(a.b)
            what = f"replace ({ent['size']} -> {size} bytes)" if ent else f"create ({size} bytes)"
            if not a.yes: print(f"dry run: would {what} {a.b}; add --yes"); return
            t0 = time.time()
            with open(a.a, "rb") as f:
                r = fs.put(a.b, f, size)
                t1 = time.time()
                ent2, _, _ = fs.lookup(a.b)
                ok = fs.same(ent2, f)
            print(f"{r[0]} {a.b}: {size} bytes, {r[2]} cluster(s) (freed {r[1]}), "
                  f"{len(fs.file_sectors(ent2))} run(s), written at {size / max(t1 - t0, 1e-6) / 1e6:.1f} MB/s; read back",
                  "MATCHES" if ok else "DIFFERS (!)")
            if not ok: sys.exit(1)
        elif a.cmd == "rm":
            ent, _, _ = fs.lookup(a.a)
            if not ent: raise SDError(f"not found: {a.a}")
            if not a.yes: print(f"dry run: would delete {a.a} ({ent['size']} bytes); add --yes"); return
            print(f"deleted {a.a}, freed {fs.rm(a.a)} cluster(s)")
        elif a.cmd == "mkdir":
            if not a.yes: print(f"dry run: would create directory {a.a}; add --yes"); return
            fs.mkdir(a.a); print(f"created directory {a.a}")
        elif a.cmd == "replace":
            ent, _, _ = fs.lookup(a.a)
            if not ent: raise SDError(f"not found: {a.a}")
            new = open(a.b, "rb").read()
            if ent["dir"]: raise SDError("is a directory")
            if len(new) != ent["size"]:
                raise SDError(f"size differs (card {ent['size']}, new {len(new)}): use put")
            runs = fs.file_sectors(ent)
            old = fs.readfile(ent)
            bak = a.b + ".old-from-sd"
            open(bak, "wb").write(old)
            print(f"{a.a}: {ent['size']} bytes in {len(runs)} run(s) {runs}; old contents saved -> {bak}")
            if old == new: print("already identical, nothing to write"); return
            if not a.yes: print("dry run: add --yes to write"); return
            pad = new + bytes(-len(new) % 512)
            o = 0
            for s, n in runs:
                sd.write(s, pad[o * 512:(o + n) * 512]); o += n
            back = fs.readfile(ent)
            print("written, read back", "MATCHES" if back == new else "DIFFERS (!)")
            if back != new: sys.exit(1)
    except SDError as e:
        sys.exit(f"error: {e}")
    finally:
        sd.close()


if __name__ == "__main__":
    main()
