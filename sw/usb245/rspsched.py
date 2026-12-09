"""Tiny RSP instruction scheduler for generated straight-line code (gen_dct.py, gen_yuv.py).

The RSP issues one scalar-unit (SU) and one vector-unit (VU) instruction in the same cycle when they sit next to
each other and don't depend on each other (measured with rsp_dct.S BenchCmd: 16 alternating ops in 8-9 cycles).
A VU result used by the next VU op costs ~3 stall cycles, a vector load used right away ~2. This keeps each unit's
instructions in their original order (every VU op writes the accumulator, so VU order matters anyway; SU loads and
stores keep their memory order) and interleaves the two streams: an op may go once every op it depends on (earlier
in program order) has gone, preferring to alternate SU / VU and to put distance between a load and its use.

Input / output: lists of assembler lines ("    op args  # comment"). Only straight-line code: no labels, branches
or delay slots."""
import re

SU_VEC = {"lqv", "lpv", "luv", "ldv", "llv", "lsv", "lbv", "lrv", "lhv", "lfv", "ltv",
          "sqv", "spv", "suv", "sdv", "slv", "ssv", "sbv", "srv", "shv", "sfv", "stv", "mtc2", "mfc2", "ctc2", "cfc2"}
STORES = {"sb", "sh", "sw", "sqv", "spv", "suv", "sdv", "slv", "ssv", "sbv", "srv", "shv", "sfv", "stv"}
_REG = re.compile(r"\$v\d\d|\b(?:zero|at|v[01]|a[0-3]|t\d|s[0-8]|k[01]|gp|sp|fp|ra)\b")


def _parse(line):
    code = line.split("#")[0].strip()
    op, _, rest = code.partition(" ")
    regs = [m.group(0) for m in _REG.finditer(rest)]
    vu = op.startswith("v") and op not in SU_VEC
    if vu:   # vd, vs, vt: writes vd and the accumulator; vmac* / vmad* read the accumulator too
        w = {regs[0], "ACC"}
        r = set(regs[1:]) | ({"ACC"} if op.startswith(("vmac", "vmad")) else set())
    elif op in STORES or op in ("mtc2", "ctc2"):
        if op in ("mtc2", "ctc2"):
            r, w = {regs[0]}, {regs[1]}
        else:
            r, w = set(regs), set()
    else:    # loads, ALU ops: first register written
        w, r = {regs[0]}, set(regs[1:])
    load = op.startswith("l") and op not in ("li",)
    return {"line": line, "vu": vu, "r": r - {"zero"}, "w": w - {"zero"}, "load": load or op == "mtc2"}


def schedule(lines):
    ins = [_parse(l) for l in lines]
    n = len(ins)
    deps = [set() for _ in range(n)]
    for j in range(n):
        for i in range(j):
            a, b = ins[i], ins[j]
            if a["w"] & (b["r"] | b["w"]) or a["r"] & b["w"]:
                deps[j].add(i)
    su = [i for i in range(n) if not ins[i]["vu"]]
    vu = [i for i in range(n) if ins[i]["vu"]]
    done, out, slot = set(), [], {}
    pos = 0

    def ready(i, stall_check):
        if not deps[i] <= done:
            return False
        if stall_check:   # avoid using a value produced in the last 2 slots by a load or a VU op
            for d in deps[i]:
                if (ins[d]["load"] or ins[d]["vu"]) and pos - slot[d] < 3 and (ins[d]["w"] & ins[i]["r"]):
                    return False
        return True

    last_vu = False
    while su or vu:
        order = [(su, False), (vu, True)] if last_vu else [(vu, True), (su, False)]
        pick = None
        for stall_check in (True, False):
            for q, _ in order:
                if q and ready(q[0], stall_check):
                    pick = q; break
            if pick: break
        i = pick.pop(0)
        out.append(ins[i]["line"]); done.add(i); slot[i] = pos; pos += 1
        last_vu = ins[i]["vu"]
    return out
