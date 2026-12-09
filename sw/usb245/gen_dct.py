#!/usr/bin/env python3
"""Writes rsp_dct.inc: the RSP tile decoders for the --dct profiles, plus the basis tables. Run after changing
dct.PROFILES or the layout:  python3 gen_dct.py > rsp_dct.inc
and the boot self-test vectors:  python3 gen_dct.py --test > dct_test.h

Per block (a routine per profile and luma / chroma), all on the vector unit: lpv loads each 8 bytes of the block
into a register; the nibble registers are split into high (and 0xF000) and low (and 0x0F00, sign-extended by
xor / sub 0x0800) halves; vmulf by 2^(s+7) / 2^(s+3) dequantizes them exactly (the DC: x 1024, + 4). The row pass
(one vmacf per coefficient, unrolled) reads each coefficient straight from its register lane (.eN broadcast), so
nothing is unpacked into a matrix. The column pass is a loop over output row pairs y, 7 - y (even / odd u sums:
E + D and E - D). Same integer maths
as dct.decode (the RSP-exact reference):
  row pass    G[u][x] = sat16((2 * sum_v F[u][v] * H[v][x] + 0x8000) >> 16)        H = round(C * 65536)
  column pass E / D = sat16((2 * sum_{u even / odd} G[u][x] * H[u][y] + 0x8000) >> 16), y < 4
              O[y] = sat16(E + D), O[7 - y] = sat16(E - D)                      (= 4 x pixel)
  out        sat16(O * 64) >> 8, luma + 128 (xor 0x8000 before spv)
The DC is DC byte * 8 + 4 (the + 4 rounds O / 4).

Chroma rows come out in lane order PERM (x = 0 4 1 5 2 6 3 7), so BlitYuvCmd's .q0 / .q1 selectors give each U / V
value twice for pixels 0-7 / 8-15. Decoded tile (256 bytes): Y 8 rows x 16, then 8 rows of U (8, PERM order) and
V (8, PERM order).

Vector registers: v01-v08 G rows, v09-v15 coefficients (then v26-v31: up to 13 registers, profile L), v16-v23
row-pass basis (natural for luma, PERM for chroma: loaded by the tile routine), v24 constants, v25 scales, v26-v29
output rows, v30 / v31 column basis rows (the column pass: the coefficients are dead by then).

One tile routine for all profiles (DctTile): the block routines and code offsets come from the profile's row of
DCTP (copied to DCTCUR by the command); profiles with the same luma / chroma (B, N) share the block routine."""
import numpy as np

import dct
from rspsched import schedule

PERM = [0, 4, 1, 5, 2, 6, 3, 7]
H = dct.H


def block(name, B, N, luma):
    """One block routine. In: s3 = block code (8-byte aligned), t4 = first output row (rows 16 bytes apart).
    Clobbers t0-t2, t7, t8, s7."""
    by, ni, sb, sn = dct.layout(B, N)
    nbr, nng = sb // 8, sn // 8                          # byte registers, nibble groups
    regs = iter(list(range(9, 16)) + list(range(26, 32)))   # v26-v31: free until the column pass
    RB = [f"$v{next(regs):02d}" for _ in range(nbr)]
    NH = [f"$v{next(regs):02d}" for _ in range(nng)]
    NL = [f"$v{next(regs):02d}" for _ in range(nng)]
    D = f"$v{next(regs):02d}"
    src = {by[0]: f"{D}.e0"}
    for i, p in enumerate(by[1:], 1):
        src[p] = f"{RB[i // 8]}.e{i % 8}"
    for j, p in enumerate(ni):
        g, lane = divmod(j // 2, 8)
        src[p] = f"{(NL if j % 2 else NH)[g]}.e{lane}"
    out = [f"    .func {name}", f"{name}:                                  # {'luma' if luma else 'chroma'} B={B} N={N}"]
    body = []
    w = body.append
    w(f"    lbu t0, {sb - 1}(s3)")                       # shift s -> v25 e0 = 2^(s+7), e1 = 2^(s+3)
    for g in range(nng):                                 # nibbles first: their dequant chain is the longest
        w(f"    lpv {NH[g]}, {sb + 8 * g},s3")
    for g in range(nbr):
        w(f"    lpv {RB[g]}, {8 * g},s3")
    w("    li t1, 128")
    w("    sllv t1, t1, t0")
    w("    srl t2, t1, 4")
    w("    mtc2 t1, $v25.e0")
    w("    mtc2 t2, $v25.e1")
    # dequant, the steps of different registers interleaved so no op waits on the one just before it
    for g in range(nng):
        w(f"    vand {NL[g]}, {NH[g]}, $v24.e3")         # low nibble << 8
    w(f"    vmulf {D}, {RB[0]}, $v24.e5")               # DC * 8
    for g in range(nng):
        w(f"    vand {NH[g]}, {NH[g]}, $v24.e2")         # high nibble << 12 (signed)
    for g in range(nng):
        w(f"    vxor {NL[g]}, {NL[g]}, $v24.e4")
    for g in range(nbr):
        w(f"    vmulf {RB[g]}, {RB[g]}, $v25.e0")        # (b << 8) * 2^(s+7) / 2^15 = b << s
    w(f"    vadd {D}, {D}, $v24.e6")                     # + 4
    for g in range(nng):
        w(f"    vsub {NL[g]}, {NL[g]}, $v24.e4")         # signed low nibble << 8
    for g in range(nng):
        w(f"    vmulf {NH[g]}, {NH[g]}, $v25.e1")
    for g in range(nng):
        w(f"    vmulf {NL[g]}, {NL[g]}, $v25.e0")
    ready = {D: 0, **{r: 1 for r in RB}, **{r: 2 for r in NH}, **{r: 3 for r in NL}}   # order the chain terms by
    rows = min(N, 7) + 1
    for u in range(rows):                                # row pass: G_u (v01 + u) = sum_v H_v * F[u][v]
        terms = sorted(((v, src[u * 8 + v]) for v in range(8) if u * 8 + v in src),   # when the source is ready
                       key=lambda t: ready[t[1].split(".")[0]])  # (an exact integer sum: any order)
        for k, (v, e) in enumerate(terms):
            w(f"    {'vmulf' if k == 0 else 'vmacf'} $v{1 + u:02d}, $v{16 + v:02d}, {e}")
    # column pass, 2 passes of y = 2k, 2k + 1: E = sum_{u even} G_u H[u][y], D = sum_{u odd} G_u H[u][y] (HT row y
    # in v30 / v31), row y = E + D, row 7 - y = E - D. t4 = rows y (forward), s7 = rows 7 - y (backward).
    w("    li t7, %lo(DCTHT)")
    w("    li t8, 2")
    w("    addiu s7, t4, 112")
    w("    lqv $v30, 0,t7")                              # the first column rows, loaded ahead
    w("    lqv $v31, 16,t7")
    out += schedule(body)
    body = []
    w = body.append
    w("    addiu t8, t8, -1")
    ED = [("$v26", "$v27"), ("$v28", "$v29")]
    for i in range(2):
        ht = "$v30" if i == 0 else "$v31"
        for reg, us in ((ED[i][0], range(0, rows, 2)), (ED[i][1], range(1, rows, 2))):
            for k, u in enumerate(us):
                w(f"    {'vmulf' if k == 0 else 'vmacf'} {reg}, $v{1 + u:02d}, {ht}.e{u}")
        w(f"    lqv {ht}, {32 + 16 * i},t7")            # the next pass's rows (past the end on the last: unused)
    w("    addiu t7, t7, 32")
    S = ["$v09", "$v10", "$v11", "$v12"]                 # row y, 7 - y, y + 1, 6 - y
    for i in range(2):
        e, d = ED[i]
        w(f"    vadd {S[2 * i]}, {e}, {d}")
        w(f"    vsub {S[2 * i + 1]}, {e}, {d}")
    for r in S:
        w(f"    vmudh {r}, {r}, $v24.e0")                # x 64: the byte in bits 15..8 (saturated)
    if luma:
        for r in S:
            w(f"    vxor {r}, {r}, $v24.e1")             # + 128
    w(f"    spv {S[0]}, 0, 0,t4")
    w(f"    spv {S[2]}, 0, 16,t4")
    w(f"    spv {S[1]}, 0, 0,s7")
    w(f"    spv {S[3]}, 0, -16,s7")
    w("    addiu s7, s7, -32")
    out += ["1:"] + schedule(body) + ["    bnez t8, 1b", "    addiu t4, t4, 32", "    jr ra", "    nop", "    .endfunc", ""]
    return out


def blk_name(B, N, luma):
    return f"DctBlk{B}_{N}{'L' if luma else 'C'}"


def tile():
    """The tile routine: s1 = tile, s2 = decoded tile (256 bytes). DCTCUR (halves): tile bytes, luma block, chroma
    block, then the code offsets of Y1, U, V."""
    out = ["    .func DctTile", "DctTile:", "    move t9, ra"]
    for j, (luma, dst) in enumerate(((True, 0), (True, 8), (False, 128), (False, 136))):
        if j in (0, 2):
            out.append(f"    li t1, %lo(DCTH) + {0 if luma else 128}")
            out += [f"    lqv $v{16 + k}, {16 * k},t1" for k in range(8)]
        out.append(f"    lhu t1, %lo(DCTCUR) + {2 if luma else 4}")
        out.append(f"    addiu t4, s2, {dst}")
        if j == 0:
            out += ["    jalr t1", "    move s3, s1"]
        else:
            out += [f"    lhu t0, %lo(DCTCUR) + {4 + 2 * j}", "    jalr t1", "    addu s3, s1, t0"]
    out += ["    jr t9", "    nop", "    .endfunc", ""]
    return out


def blocks():
    out, seen = [], set()
    for prof in dct.PROFILES:
        lB, lN, cB, cN = dct.PROFILES[prof]
        for B, N, luma in ((lB, lN, True), (cB, cN, False)):
            if (B, N, luma) in seen: continue
            seen.add((B, N, luma))
            out += block(blk_name(B, N, luma), B, N, luma)
    return out


def test_header():
    """dct_test.h: 6 tiles per profile (smooth, edges, extremes) and the decoded tiles DctCmd must produce."""
    rng = np.random.default_rng(7)
    n = 6
    x = np.arange(16)[None, None, :]; y = np.arange(8)[None, :, None]; i = np.arange(n)[:, None, None]
    Y = 128 + 110 * np.sin(0.4 * x + 0.3 * y + i)
    Y[1] = np.where(x[0] < 7, 0, 255); Y[2] = 255; Y[3] = 0; Y[4] = rng.integers(0, 256, (8, 16))
    U = 120 * np.cos(0.5 * x[..., :8] + 0.2 * y + i); V = -U.copy()
    U[2] = 127; V[3] = -128; U[4] = rng.integers(-128, 128, (8, 8)); V[5] = rng.integers(-128, 128, (8, 8))
    out = ["/* Generated by gen_dct.py --test: DctCmd boot self-test vectors. */", f"#define DCT_TEST_N {n}"]
    for p in dct.PROFILES:
        d = dct.encode(Y, U, V, p)
        Yd, Ud, Vd = dct.decode(d, n, p)
        dec = np.zeros((n, 256), np.uint8)
        dec[:, :128] = Yd.reshape(n, 128)
        dec[:, 128:].reshape(n, 8, 16)[:, :, :8] = (Ud[:, :, PERM] & 255)
        dec[:, 128:].reshape(n, 8, 16)[:, :, 8:] = (Vd[:, :, PERM] & 255)
        for name, arr in ((f"kDctIn{p}", np.frombuffer(d, np.uint8)), (f"kDctOut{p}", dec.ravel())):
            out.append(f"static const uint8_t {name}[{len(arr)}] __attribute__((aligned(16))) = {{")
            for k in range(0, len(arr), 32):
                out.append("    " + ",".join(str(int(v)) for v in arr[k:k + 32]) + ",")
            out.append("};")
    print("\n".join(out))


def main():
    lines = ["# Generated by gen_dct.py: do not edit.", "", "    .data", "    .align 4",
             "DCTH:   # basis H[k][x] = round(C[k][x] * 65536): 8 rows natural (luma), 8 rows in PERM lane order"]
    for k in range(8):
        lines.append("    .half " + ", ".join(str(int(H[k][x])) for x in range(8)))
    for k in range(8):
        lines.append("    .half " + ", ".join(str(int(H[k][PERM[x]])) for x in range(8)))
    lines.append("DCTK:   .half 64, 0x8000, 0xF000, 0x0F00, 0x0800, 1024, 4, 0")
    lines.append("DCTHT:  # column pass: row y = H[0..7][y]")
    for y in range(8):
        lines.append("    .half " + ", ".join(str(int(H[u][y])) for u in range(8)))
    lines.append("DCTP:   # per profile (dct.PROFILES order = the command's profile number): tile bytes, luma block,")
    lines.append("        # chroma block, code offsets of Y1 / U / V")
    for p, (lB, lN, cB, cN) in dct.PROFILES.items():
        lb, cb = dct.block_bytes(lB, lN), dct.block_bytes(cB, cN)
        lines.append(f"    .half {dct.tile_bytes(p)}, ({blk_name(lB, lN, True)} - _start), ({blk_name(cB, cN, False)} - _start), "
                     f"{lb}, {2 * lb}, {2 * lb + cb}, 0, 0   # {p}")
    lines += ["", "    .text", ""]
    lines += tile() + blocks()
    print("\n".join(lines))


if __name__ == "__main__":
    import sys
    test_header() if "--test" in sys.argv else main()
