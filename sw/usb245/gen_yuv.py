#!/usr/bin/env python3
"""Writes rsp_yuvrow.inc: BlitYuvCmd's row loops (rsp_expand.S), two rows a pass, through rspsched so the scalar
loads / sfv stores pair with the vector maths. Three loops: 4:2:0, 4:2:2 interleaved (U, V) pairs, 4:2:2 planar
(rsp_dct.S output: U row, V row in PERM lane order). Run:  python3 gen_yuv.py > rsp_yuvrow.inc
and the planar loop as a routine for the fused decode + blit:  python3 gen_yuv.py --dct > rsp_yuvp.inc

In: t3 = luma rows, t4 = chroma rows, t8 = output (R byte of pixel 0, 64 bytes a row), s6 = 4 (passes),
v05-v08 the YUVK factors. Clobbers k1, s3, v01-v04, v13-v18, v22-v31. Each pass calls YDmaPair (rsp_expand.S: up
to 2 pending row DMAs of the previous tile). Exits to YTileEnd."""
from rspsched import schedule

ROWREGS = [dict(Y=("$v01", "$v02"), C=("$v03", "$v04"), T=[f"$v{i}" for i in range(13, 19)]),
           dict(Y=("$v22", "$v23"), C=("$v24", "$v25"), T=[f"$v{i}" for i in range(26, 32)])]


def loop(label, kind):
    body = ["    addiu k1, t8, 1", "    addiu s3, t8, 2", "    addiu s6, s6, -1"]
    vu = [[], [], []]   # muls, adds, clamps (both rows each, so no op waits on the one just before)
    blend = []          # 4:2:0: the chroma rows' vertical blend, before the muls
    for r in range(2):
        R = ROWREGS[r]
        body += [f"    luv {R['Y'][0]}, {16 * r},t3", f"    luv {R['Y'][1]}, {16 * r + 8},t3"]
        if kind == "420":
            # vertical chroma blend: row 2k = 3/4 C[k] + 1/4 C[k-1], row 2k+1 = 3/4 C[k] + 1/4 C[k+1] (the tile's
            # own row at its top / bottom edge: t2 = previous chroma row or t4, v0 = next or t4). Raw rows load into
            # the T registers, which the colour maths only write after these blends.
            C = R["C"]
            if r == 0:
                T0, T1 = ROWREGS[0]["T"], ROWREGS[1]["T"]
                body += [f"    lpv {T0[0]}, 0,t4", f"    lpv {T0[1]}, 8,t4", f"    lpv {T0[2]}, 0,t2",
                         f"    lpv {T0[3]}, 8,t2", "    sltu v0, zero, s6", "    sll v0, v0, 4", "    addu v0, v0, t4",
                         f"    lpv {T1[0]}, 0,v0", f"    lpv {T1[1]}, 8,v0"]
                for i in range(2):
                    blend += [f"    vmulf {ROWREGS[0]['C'][i]}, {T0[i]}, $v10.e0",
                              f"    vmacf {ROWREGS[0]['C'][i]}, {T0[2 + i]}, $v10.e1",
                              f"    vmulf {ROWREGS[1]['C'][i]}, {T0[i]}, $v10.e0",
                              f"    vmacf {ROWREGS[1]['C'][i]}, {T1[i]}, $v10.e1"]
        else:
            C = R["C"]
            body += [f"    lpv {C[0]}, {16 * r},t4", f"    lpv {C[1]}, {16 * r + 8},t4"]
        if kind == "P":
            u0, v0, u1, v1 = f"{C[0]}.q0", f"{C[1]}.q0", f"{C[0]}.q1", f"{C[1]}.q1"
        else:
            u0, v0, u1, v1 = f"{C[0]}.q0", f"{C[0]}.q1", f"{C[1]}.q0", f"{C[1]}.q1"
        T, (y0, y1) = R["T"], R["Y"]
        vu[0] += [f"    vmulf {T[0]}, $v05, {v0}", f"    vmulf {T[1]}, $v06, {u0}", f"    vmulf {T[2]}, $v05, {v1}",
                  f"    vmulf {T[3]}, $v06, {u1}", f"    vmulf {T[4]}, $v07, {u0}", f"    vmacf {T[4]}, $v08, {v0}",
                  f"    vmulf {T[5]}, $v07, {u1}", f"    vmacf {T[5]}, $v08, {v1}"]
        vu[1] += [f"    vadd {T[i]}, {y}, {T[i]}" for i, y in zip(range(6), (y0, y0, y1, y1, y0, y1))]
        vu[2] += [f"    vge {T[i]}, {T[i]}, vzero" for i in range(6)]
    body += blend + vu[0] + vu[1] + vu[2]
    if kind == "420": body += ["    move t2, t4"]
    body += [f"    addiu t3, t3, 32", f"    addiu t4, t4, {16 if kind == '420' else 32}"]
    for r in range(2):
        T, o = ROWREGS[r]["T"], 64 * r
        for reg, base, px in ((T[0], "t8", 0), (T[2], "t8", 32), (T[4], "k1", 0), (T[5], "k1", 32),
                              (T[1], "s3", 0), (T[3], "s3", 32)):
            body += [f"    sfv {reg}, 0, {o + px},{base}", f"    sfv {reg}, 8, {o + px + 16},{base}"]
    body += ["    addiu t8, t8, 128"]
    return [f"{label}:"] + schedule(body) + ["    beqz s7, 9f", "    nop", "    jal YDmaPair", "    nop", "9:",   # 480i rows
                                             f"    bnez s6, {label}", "    nop", "    j YTileEnd", "    nop", ""]


def _row_math(R, yo, co):
    """Planar row: loads (luma at t3 + yo, U / V rows at t4 + co) and the maths into R's T registers."""
    (y0, y1), C, T = R["Y"], R["C"], R["T"]
    u0, v0, u1, v1 = f"{C[0]}.q0", f"{C[1]}.q0", f"{C[0]}.q1", f"{C[1]}.q1"
    su = [f"    luv {y0}, {yo},t3", f"    luv {y1}, {yo + 8},t3", f"    lpv {C[0]}, {co},t4", f"    lpv {C[1]}, {co + 8},t4"]
    vu = [f"    vmulf {T[0]}, $v05, {v0}", f"    vmulf {T[1]}, $v06, {u0}", f"    vmulf {T[2]}, $v05, {v1}",
          f"    vmulf {T[3]}, $v06, {u1}", f"    vmulf {T[4]}, $v07, {u0}", f"    vmacf {T[4]}, $v08, {v0}",
          f"    vmulf {T[5]}, $v07, {u1}", f"    vmacf {T[5]}, $v08, {v1}"]
    vu += [f"    vadd {T[i]}, {y}, {T[i]}" for i, y in zip(range(6), (y0, y0, y1, y1, y0, y1))]
    vu += [f"    vge {T[i]}, {T[i]}, vzero" for i in range(6)]
    return su, vu


def _row_stores(R, o):
    T = R["T"]
    st = []
    for reg, base, px in ((T[0], "t8", 0), (T[1], "s3", 0), (T[2], "t8", 32), (T[3], "s3", 32), (T[4], "k1", 0),
                          (T[5], "k1", 32)):
        st += [f"    sfv {reg}, 0, {o + px},{base}", f"    sfv {reg}, 8, {o + px + 16},{base}"]
    return st


def routine():
    """YuvTileP for rsp_dct.S (fused decode + blit): one decoded planar tile -> RGBA. In: t3 = luma rows, t4 =
    chroma rows, t8 = output, v05-v08 = YUVK; s6 is set here. Clobbers k1, s3, s6, t3, t4, t8.
    Software-pipelined: a row's maths run alongside the stores of the row before (one row in A's registers, the
    next in B's), so the 12 sfv of each row pair with vector work instead of trailing it (~300 -> ~200 cycles a
    tile). Prologue: row 0 into B. Each pass: row 2i+1 into A || store B (row 2i), row 2i+2 into B || store A. The
    last pass computes a row 8 from past the tile (harmless reads) and never stores it."""
    A, B = ROWREGS
    su, vu = _row_math(B, 0, 0)
    pro = schedule(su + vu + ["    addiu t3, t3, 16", "    addiu t4, t4, 16", "    addiu k1, t8, 1",
                              "    addiu s3, t8, 2", "    li s6, 4"])
    su1, vu1 = _row_math(A, 0, 0)
    su2, vu2 = _row_math(B, 16, 16)
    body = su1 + _row_stores(B, 0) + vu1 + su2 + _row_stores(A, 64) + vu2
    body += ["    addiu t3, t3, 32", "    addiu t4, t4, 32", "    addiu s6, s6, -1"]
    out = ["    .func YuvTileP", "YuvTileP:"] + pro + ["YRowPF:"] + schedule(body)
    out += ["    addiu t8, t8, 128", "    addiu k1, k1, 128", "    bnez s6, YRowPF", "    addiu s3, s3, 128",
            "    jr ra", "    nop", "    .endfunc", ""]
    return out


def routine_old():
    """YuvTileP for rsp_dct.S (fused decode + blit): one decoded planar tile -> RGBA. In: t3 = luma rows, t4 =
    chroma rows, t8 = output, v05-v08 = YUVK; s6 is set here. Clobbers k1, s3, s6, t3, t4, t8."""
    body = loop("YRowPF", "P")
    i = body.index("    beqz s7, 9f")
    body = body[:i] + ["    bnez s6, YRowPF", "    nop", "    jr ra", "    nop"]
    return ["    .func YuvTileP", "YuvTileP:", "    li s6, 4"] + body + ["    .endfunc", ""]


if __name__ == "__main__":
    import sys
    if "--dct" in sys.argv:
        print("\n".join(["# Generated by gen_yuv.py --dct: do not edit."] + routine()))
        sys.exit()
    out = ["# Generated by gen_yuv.py: do not edit."]
    for label, kind in (("YRow420", "420"), ("YRow422", "422"), ("YRowP", "P")):
        out += loop(label, kind)
    print("\n".join(out))
