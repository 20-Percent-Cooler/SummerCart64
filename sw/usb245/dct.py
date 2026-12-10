"""Fixed-length DCT tiles for sc64stream (--dct L|M|S).

A 16x8 YUV 4:2:2 tile is four 8x8 blocks: Y left, Y right, U, V (the JPEG 4:2:2 MCU). Each block keeps the DCT
coefficients X[u][v] (u = vertical, v = horizontal frequency) up to a diagonal u + v <= N, in diagonal order
(u + v, then u): those with u + v <= B as signed bytes, the rest as signed nibbles (high nibble first). The DC byte
has a fixed step of 8; the AC step is 1 << s, with one shift s (0..7) per block, picked by the encoder for the
smallest error. Every tile of a profile has the same size, so the decoder needs no bit-serial work (no Huffman).

Block layout, made for the RSP's 8-byte vector loads (lpv): the byte section (DC first, then the AC bytes, zero
padded, the shift s in its last byte) padded to a multiple of 8, then the nibble section padded to a multiple of 8.
The RSP loads each 8 bytes into one register and reads every coefficient from its lane: no unpacking.
Tile: the Y0, Y1, U, V blocks, back to back.

decode() does the same integer maths as the RSP decoder (rsp_dct.inc, written by gen_dct.py), bit for bit."""
import numpy as np

# profile: (luma B, luma N, chroma B, chroma N). M: 96 bytes a tile, S: 64, L: 176 (every luma coefficient, 10 dB
# above M; chroma 2 dB above M). S's chroma = M's (same 16 bytes as (1, 4), 2 dB better, shares the RSP routine).
# The order is the RSP's profile number (0 M, 1 S, 2 L).
PROFILES = {"M": (4, 8, 2, 5), "S": (2, 5, 2, 5), "L": (8, 14, 4, 6)}

_k = np.arange(8)
_C = np.sqrt(2 / 8) * np.cos((2 * _k[None, :] + 1) * _k[:, None] * np.pi / 16)
_C[0] /= np.sqrt(2)
# RSP basis: H[k][n] = round(C[k][n] * 65536), used with vmulf / vmacf (a * b * 2, result = accumulator >> 16)
H = np.rint(_C * 65536).astype(np.int64)


def _sat16(x):
    return np.clip(x, -32768, 32767)


def layout(B, N):
    """(byte positions, nibble positions, byte section bytes, nibble section bytes); positions are u * 8 + v."""
    pos = sorted(((u, v) for u in range(8) for v in range(8) if u + v <= N), key=lambda p: (p[0] + p[1], p[0]))
    by = [u * 8 + v for u, v in pos if u + v <= B]
    ni = [u * 8 + v for u, v in pos if u + v > B]
    return by, ni, (len(by) + 1 + 7) // 8 * 8, (len(ni) + 15) // 16 * 8


def block_bytes(B, N):
    _, _, sb, sn = layout(B, N)
    return sb + sn


def tile_bytes(profile):
    lB, lN, cB, cN = PROFILES[profile]
    return 2 * block_bytes(lB, lN) + 2 * block_bytes(cB, cN)


_C32 = _C.astype(np.float32)


def _encode_blocks(Bk, B, N):
    """Bk: n x 8 x 8 float (Y level-shifted by -128, U/V as they are). -> codes n x block_bytes.
    The shift: the smallest where no coefficient clips, or one below it (clipping one big coefficient can still cost
    less than a coarser step for all): the same picks as trying all 8 on real frames (PSNR within 0.01 dB), 2.6x
    faster (float32, 2 trials)."""
    by, ni, sb, sn = layout(B, N)
    by, ni = np.array(by), np.array(ni)
    n = len(Bk)
    X = (_C32 @ Bk.astype(np.float32) @ _C32.T).reshape(n, 64)
    dc = np.clip(np.rint(X[:, 0] / 8), -128, 127)
    A = X[:, np.r_[by[1:], ni]]                                # by[0] is the DC (0,0)
    nb = len(by) - 1
    lim_hi = np.r_[np.full(nb, 127), np.full(len(ni), 7)].astype(np.float32)
    lim_lo = np.r_[np.full(nb, -128), np.full(len(ni), -8)].astype(np.float32)
    r = np.max(np.maximum(A / lim_hi, A / lim_lo), axis=1)    # the step that just fits, as a fraction of 1
    smin = np.clip(np.ceil(np.log2(np.maximum(r, 1e-9))), 0, 7).astype(np.int64)
    best_err = np.full(n, np.inf, np.float32); best_q = np.zeros_like(A); best_s = smin.copy()
    for d in (0, -1):
        s = np.clip(smin + d, 0, 7)
        sc = (1 << s).astype(np.float32)[:, None]
        q = np.clip(np.rint(A / sc), lim_lo, lim_hi)
        err = ((q * sc - A) ** 2).sum(1)
        m = err < best_err
        best_err[m] = err[m]; best_q[m] = q[m]; best_s[m] = s[m]
    out = np.zeros((n, sb + sn), np.uint8)
    out[:, 0] = dc.astype(np.int64) & 255
    out[:, 1:len(by)] = best_q[:, :nb].astype(np.int64) & 255
    out[:, sb - 1] = best_s
    qn = best_q[:, nb:].astype(np.int64)
    qn = np.c_[qn, np.zeros((n, 2 * sn - qn.shape[1]), np.int64)]
    out[:, sb:] = ((qn[:, 0::2] & 15) << 4) | (qn[:, 1::2] & 15)
    return out


def encode(Y, U, V, profile="M"):
    """Y: n x 8 x 16 (0..255), U, V: n x 8 x 8 (signed, 4:2:2 averaged) as float. -> bytes, n tiles."""
    lB, lN, cB, cN = PROFILES[profile]
    n = len(Y)
    if n == 0: return b""
    Yb = (Y.astype(np.float64) - 128).reshape(n, 8, 2, 8).transpose(0, 2, 1, 3).reshape(2 * n, 8, 8)
    yc = _encode_blocks(Yb, lB, lN).reshape(n, -1)
    uc = _encode_blocks(U.astype(np.float64), cB, cN)
    vc = _encode_blocks(V.astype(np.float64), cB, cN)
    return np.c_[yc, uc, vc].tobytes()


def _decode_block(code, B, N, luma):
    """One block, exactly like the RSP (gen_dct.py). -> 8 x 8 int (luma 0..255, chroma -128..127)."""
    by, ni, sb, sn = layout(B, N)
    s = int(code[sb - 1])
    X = np.zeros(64, np.int64)
    b = code[:len(by)].astype(np.int8).astype(np.int64)
    X[by[0]] = b[0] * 8 + 4                                   # + 4: rounds the final / 4
    X[by[1:]] = b[1:] << s
    nb = code[sb:sb + sn]
    nibs = np.empty(len(nb) * 2, np.int64); nibs[0::2] = nb >> 4; nibs[1::2] = nb & 15
    nibs = (nibs ^ 8) - 8
    X[ni] = nibs[:len(ni)] << s
    X = X.reshape(8, 8)
    G = _sat16((2 * (X @ H) + 0x8000) >> 16)                   # row pass: G[u][x] = 2 x row IDCT
    # column pass, O[y][x] = 4 x pixel: even / odd u apart (H[u][7 - y] = (-1)^u H[u][y]), so rows y and 7 - y
    # share the products: O[y] = E + D, O[7 - y] = E - D (each sum rounded on its own, like the RSP)
    He, Ho = H[0::2, :4], H[1::2, :4]
    E = _sat16((2 * (He.T @ G[0::2]) + 0x8000) >> 16)
    D = _sat16((2 * (Ho.T @ G[1::2]) + 0x8000) >> 16)
    O = np.r_[_sat16(E + D), _sat16(E - D)[::-1]]
    o = _sat16(O * 64) >> 8
    return o + 128 if luma else o


def decode(data, n, profile="M"):
    """-> Y n x 8 x 16, U, V n x 8 x 8 (ints), the wire format of --yuv422."""
    lB, lN, cB, cN = PROFILES[profile]
    d = np.frombuffer(data, np.uint8).reshape(n, tile_bytes(profile))
    lb, cb = block_bytes(lB, lN), block_bytes(cB, cN)
    Y = np.zeros((n, 8, 16), np.int64); U = np.zeros((n, 8, 8), np.int64); V = np.zeros((n, 8, 8), np.int64)
    for i in range(n):
        for j in range(2):
            Y[i, :, j * 8:j * 8 + 8] = _decode_block(d[i, j * lb:(j + 1) * lb], lB, lN, True)
        U[i] = _decode_block(d[i, 2 * lb:2 * lb + cb], cB, cN, False)
        V[i] = _decode_block(d[i, 2 * lb + cb:2 * lb + 2 * cb], cB, cN, False)
    return Y, U, V


for _p in PROFILES:
    assert tile_bytes(_p) % 8 == 0
