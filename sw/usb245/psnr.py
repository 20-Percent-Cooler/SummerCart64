#!/usr/bin/env python3
"""Picture quality of a tiles stream, from stream.py --dump: rebuilds the N64's picture per field (only the tiles
sent change it; copies, half tiles, the DCT decoded bit for bit like the RSP) and scores its luma against the
source's, every field sent or skipped. Fields dropped before encoding are not in the dump (see the N64's log).

    psnr.py DUMP [DUMP ...] [--from SECONDS]"""
import argparse, struct, sys
import numpy as np
import dct

TW, TH = 16, 8


def decode_luma(codes, B, N):
    """codes: n x block_bytes (one luma block each) -> n x 8 x 8 int, as dct._decode_block, vectorised."""
    by, ni, sb, sn = dct.layout(B, N)
    n = len(codes)
    s = codes[:, sb - 1].astype(np.int64)[:, None]
    X = np.zeros((n, 64), np.int64)
    b = codes[:, :len(by)].astype(np.int8).astype(np.int64)
    X[:, by[0]] = b[:, 0] * 8 + 4
    X[:, by[1:]] = b[:, 1:] << s
    nb = codes[:, sb:sb + sn].astype(np.int64)
    nibs = np.empty((n, nb.shape[1] * 2), np.int64); nibs[:, 0::2] = nb >> 4; nibs[:, 1::2] = nb & 15
    nibs = (nibs ^ 8) - 8
    X[:, ni] = nibs[:, :len(ni)] << s
    X = X.reshape(n, 8, 8)
    H = dct.H
    G = dct._sat16((2 * (X @ H) + 0x8000) >> 16)
    He, Ho = H[0::2, :4], H[1::2, :4]
    E = dct._sat16((2 * np.einsum("uy,nux->nyx", He, G[:, 0::2]) + 0x8000) >> 16)
    D = dct._sat16((2 * np.einsum("uy,nux->nyx", Ho, G[:, 1::2]) + 0x8000) >> 16)
    O = np.concatenate([dct._sat16(E + D), dct._sat16(E - D)[:, ::-1]], 1)
    return (dct._sat16(O * 64) >> 8) + 128


def tile_luma(body, n, fmt, prof):
    """-> n x 8 x 16 luma of n tiles."""
    if n == 0: return np.zeros((0, TH, TW))
    if fmt == "dct":
        lB, lN, _, _ = dct.PROFILES[prof]
        lb = dct.block_bytes(lB, lN)
        d = np.frombuffer(body, np.uint8)[:n * dct.tile_bytes(prof)].reshape(n, dct.tile_bytes(prof))
        y0 = decode_luma(d[:, :lb], lB, lN); y1 = decode_luma(d[:, lb:2 * lb], lB, lN)
        return np.concatenate([y0, y1], 2)
    tb = {"yuv422": 256, "yuv420": 192}[fmt]
    d = np.frombuffer(body, np.uint8)[:n * tb].reshape(n, tb)
    return d[:, :128].reshape(n, TH, TW).astype(np.int64)


def score(path, fmt, base, skip_s, fps):
    raw = open(path, "rb").read()
    pos, shown, out = 0, {}, []
    tbytes = {"yuv422": 256, "yuv420": 192}
    while pos + 16 <= len(raw):
        magic, field, dim, ln = struct.unpack_from("<IIII", raw, pos); pos += 16
        assert magic == 0x46444D50, "not a stream.py --dump file"
        h, w = dim >> 16, dim & 0xFFFF
        src = np.frombuffer(raw, np.uint8, h * w, pos).reshape(h, w).astype(np.float64); pos += h * w
        rows, cols = h // TH, w // TW
        S = shown.setdefault(field, np.zeros((h, w)))
        if ln != 0xFFFFFFFF:
            fr = raw[pos:pos + ln]; pos += ln
            n, fl = struct.unpack_from(">II", fr, 0); p = 8
            prof, ffmt = base, fmt
            if fmt == "dct":
                ps = (fl >> 2) & 3
                prof = "S" if ps == 1 else "M" if ps == 2 else base
                if ps == 3: ffmt = "yuv422"   # --hybrid: a plain YUV 4:2:2 field
            if fl & 16:   # copies from the old picture
                k, _ = struct.unpack_from(">II", fr, p); p += 8
                ent = np.frombuffer(fr, dtype=[("t", ">u2"), ("dx", ">i2"), ("dy", ">i2"), ("z", ">u2")], count=k, offset=p)
                p += 8 * k
                old = S.copy()
                for t, dx, dy in zip(ent["t"], ent["dx"], ent["dy"]):
                    y, x = divmod(int(t), cols)
                    S[y * TH:(y + 1) * TH, x * TW:(x + 1) * TW] = old[y * TH + dy:(y + 1) * TH + dy, x * TW + dx:(x + 1) * TW + dx]
            idx = np.frombuffer(fr, ">u2", n, p).astype(np.int64); p += (2 * n + 7) // 8 * 8
            Y = tile_luma(fr[p:], n, ffmt, prof)
            for i, t in enumerate(idx):
                if t & 0x8000:   # half tile: 2 x 2 tiles from one, doubled
                    y, x = divmod(int(t & 0x7FFF), cols)
                    S[y * TH:y * TH + 2 * TH, x * TW:x * TW + 2 * TW] = np.repeat(np.repeat(Y[i], 2, 0), 2, 1)
                else:
                    y, x = divmod(int(t), cols)
                    S[y * TH:(y + 1) * TH, x * TW:(x + 1) * TW] = Y[i]
        out.append((ln != 0xFFFFFFFF, ((S - src) ** 2).mean()))
    sent = np.array([o[0] for o in out]); mse = np.array([o[1] for o in out])
    k = int(skip_s * fps)
    sent, mse = sent[k:], mse[k:]
    ps = 10 * np.log10(255 ** 2 / np.maximum(mse, 1e-9))
    return dict(fields=len(mse), skipped=int((~sent).sum()), psnr_mse=10 * np.log10(255 ** 2 / mse.mean()),
                psnr_med=float(np.median(ps)), p5=float(np.percentile(ps, 5)), worst=float(ps.min())), ps


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("dumps", nargs="+", metavar="FORMAT:PROFILE=FILE", help="e.g. dct:L=a.dump yuv422:-=b.dump")
    ap.add_argument("--from", dest="skip", type=float, default=2.0, help="ignore the first SECONDS (start-up keys)")
    ap.add_argument("--fps", type=float, default=59.94)
    ap.add_argument("--csv", help="per-field PSNR of every dump, one column each")
    a = ap.parse_args()
    cols = []
    for d in a.dumps:
        spec, path = d.split("=", 1)
        fmt, prof = spec.split(":")
        r, ps = score(path, fmt, prof, a.skip, a.fps)
        cols.append(ps)
        print(f"{spec:10s} fields {r['fields']:5d}  skipped {r['skipped']:4d}  PSNR(mean MSE) {r['psnr_mse']:.2f} dB  "
              f"median {r['psnr_med']:.2f}  5th pct {r['p5']:.2f}  worst {r['worst']:.2f}")
    if a.csv:
        m = min(len(c) for c in cols)
        np.savetxt(a.csv, np.stack([c[:m] for c in cols], 1), delimiter=",", fmt="%.3f")
