# rsp_dct: RSP overlay for sc64stream --dct S|M. Decodes fixed-length DCT tiles (dct.py) into 256-byte YUV 4:2:2
# tiles (Y 8 x 16, then U / V rows planar in PERM lane order) for rsp_expand.S BlitYuvCmd (a0 bits 20 + 21).
# A separate overlay: the decoder did not fit next to rsp_expand's commands in IMEM. Tile code: gen_dct.py.
# DctBlitCmd does decode + YUV blit in one (480i split fields).
#include <rsp_queue.inc>

    .data

    RSPQ_BeginOverlayHeader
        RSPQ_DefineCommand DctCmd, 16           # 0x0: a0 = profile (0 M, 1 S, 2 L), a1 = src RDRAM (tiles),
                                                #      a2 = dst RDRAM (256 bytes a tile), a3 = tiles
        RSPQ_DefineCommand DctBlitCmd, 16       # 0x1: decode + YUV blit to RGBA8888 in one: a0 low 16 bits =
                                                #      framebuffer pitch, bits 16-17 = profile; a1 = src tiles, a2 = u32
                                                #      RDRAM address per tile (top-left pixel), a3 = tiles
    RSPQ_EndOverlayHeader

    RSPQ_EmptySavedState

    .align 4
    # YUV -> RGB (full-range BT.601), as rsp_expand.S: Y as Y << 7 (luv), U / V as C << 8 (lpv); k = coef * 16384
YUVK:   .half 22970, 22970, 22970, 22970, 22970, 22970, 22970, 22970          # R from V
        .half 29032, 29032, 29032, 29032, 29032, 29032, 29032, 29032          # B from U
        .half -5638, -5638, -5638, -5638, -5638, -5638, -5638, -5638          # G from U
        .half -11700, -11700, -11700, -11700, -11700, -11700, -11700, -11700  # G from V

    .bss
    .align 4
BUF_IN:  .ds.b 704                               # DctCmd: 2 halves of 2 tiles (L: 176 bytes each); DctBlitCmd: 2
                                                 # halves of 1 tile at 0 / 256
    .align 4
DCTCUR:  .ds.b 16                                # this command's row of DCTP (gen_dct.py): read by DctTile
    .align 4
BUF_DEC: .ds.b 256                               # DctBlitCmd: the decoded tile
    .align 4
BUF_OUT: .ds.b 1024                              # DctCmd: 2 halves of 2 decoded tiles; DctBlitCmd: 2 RGBA tiles
    .align 3
IDXBUF:  .ds.b 256                               # DctBlitCmd: 64 tile addresses at a time
BFLAGS:  .ds.b 4                                 # DctBlitCmd bench switches

    .text

    # 2 tiles a chunk, double-buffered: while chunk i decodes from IN[i & 1] into OUT[i & 1], chunk i + 1 loads into
    # the other IN half and chunk i - 1's output goes out. The RSP DMA queue holds 2: issuing the next load waits
    # for "not full", which means this chunk's load (queued before the previous chunk's output) is done.
    .func DctCmd
DctCmd:
    move v1, ra
    li t1, %lo(DCTK)
    lqv $v24, 0,t1                              # constants
    andi t1, a0, 3
    sll t1, t1, 4
    addiu t1, t1, %lo(DCTP)
    lqv $v15, 0,t1
    li t1, %lo(DCTCUR)
    sqv $v15, 0,t1
    lhu k0, %lo(DCTCUR)                         # bytes per tile in (dct.tile_bytes)
    blez a3, DDone
    li s5, 0                                    # buffer half of this chunk
    jal DChunkLen                               # v0 = tiles, t5 = bytes of the chunk at a1
    move t1, a3
    move s0, a1
    li s4, %lo(BUF_IN)
    jal DMAIn                                   # the first chunk: waited for
    addiu t0, t5, -1
DLoop:
    addu s6, a1, t5                             # next chunk: RDRAM address, tiles left
    subu fp, a3, v0
    blez fp, 2f
    move t6, v0                                 # keep this chunk's tiles / bytes over DChunkLen
    move k1, t5
    jal DChunkLen
    move t1, fp
    move s0, s6
    li s4, %lo(BUF_IN)
    xori t1, s5, 1
    sll t2, t1, 8
    sll t3, t1, 6
    sll t1, t1, 5
    addu t1, t1, t2
    addu t1, t1, t3                             # other half * 352
    addu s4, s4, t1
    jal DMAInAsync                              # waits for "not full": this chunk's input is in
    addiu t0, t5, -1
    move t1, v0                                 # swap: (t6, k1) = this chunk, (v0, t5) = the next one
    move v0, t6
    move t6, t1
    move t1, t5
    move t5, k1
    j 3f
    move k1, t1
2:
    jal DMAWaitIdle                             # the last chunk: wait for its input
    nop
    move t6, zero
    move k1, zero
3:
    sll t1, s5, 8
    sll t2, s5, 6
    addu t1, t1, t2
    sll t2, s5, 5
    addu t1, t1, t2                             # this half * 352
    addiu s1, t1, %lo(BUF_IN)
    sll t1, s5, 9
    addiu s2, t1, %lo(BUF_OUT)
    move fp, v0
DTile:
    jal DctTile
    nop
    addu s1, s1, k0
    addiu fp, fp, -1
    bnez fp, DTile
    addiu s2, s2, 256
    sll t1, s5, 9
    addiu s4, t1, %lo(BUF_OUT)
    move s0, a2
    sll t0, v0, 8
    jal DMAOutAsync
    addiu t0, t0, -1
    sll t1, v0, 8
    addu a2, a2, t1
    addu a1, a1, t5                             # advance past this chunk
    subu a3, a3, v0
    move v0, t6                                 # the next chunk becomes this one
    move t5, k1
    bgtz a3, DLoop
    xori s5, s5, 1
DDone:
    jal DMAWaitIdle
    nop
    jr v1
    nop

    # DChunkLen: t1 = tiles left -> v0 = min(2, t1), t5 = v0 * k0
DChunkLen:
    li v0, 2
    slt t2, t1, v0
    beqz t2, 1f
    nop
    move v0, t1
1:
    move t5, k0
    li t2, 2
    bne v0, t2, 2f
    nop
    addu t5, t5, k0
2:
    jr ra
    nop
    .endfunc

    # DctBlitCmd: decode + YUV blit fused, one tile a pass: the decoded tile stays in DMEM (DEC) and goes straight
    # through the planar YUV rows (rsp_yuvp.inc, gen_yuv.py) into OUT, then one strided DMA to the framebuffer. Only
    # the DCT tile comes in (96 / 64 bytes) and the RGBA tile goes out: the separate commands moved each decoded
    # tile out and back in. Double-buffered like DctCmd: tile i + 1 loads while tile i converts and tile i - 1 goes
    # out (issuing the next load waits for "not full": this tile's load is done).
    .func DctBlitCmd
DctBlitCmd:
    move v1, ra
    andi t5, a0, 0xFFFF                         # pitch (<= 4160: one strided DMA a tile)
    addiu t5, t5, -64
    sll t5, t5, 20
    ori t5, t5, 0x703F                          # the output DMA's word: skip (pitch - 64) << 20 | DMA_SIZE(64, 8)
    srl t3, a0, 20                              # bench switches (a0 bits 20-22): skip DCT / YUV / output DMA
    andi t3, t3, 7
    sw t3, %lo(BFLAGS)
    srl t1, a0, 16
    andi t1, t1, 3
    sll t1, t1, 4
    addiu t1, t1, %lo(DCTP)
    lqv $v15, 0,t1
    li t1, %lo(DCTCUR)
    sqv $v15, 0,t1
    lhu k0, %lo(DCTCUR)                         # bytes per tile in (dct.tile_bytes)
    vnor $v15, vzero, vzero                     # OUT all 0xFF: the alpha bytes stay, sfv writes R, G, B
    li t1, 1024
2:
    addiu t1, t1, -16
    addiu t2, t1, %lo(BUF_OUT)
    bnez t1, 2b
    sqv $v15, 0,t2
    blez a3, FDone
    li s5, 0                                    # tile number * 4 (IDXBUF offset)
    li fp, 0                                    # buffer half of this tile
    move s0, a2
    li s4, %lo(IDXBUF)
    jal DMAIn                                   # the first 64 tile addresses
    li t0, 255
    addiu a2, a2, 256
    move s0, a1
    li s4, %lo(BUF_IN)
    jal DMAIn                                   # the first tile: waited for
    addiu t0, k0, -1
FNext:
    li t1, 1
    slt t1, t1, a3
    beqz t1, 1f                                 # last tile: just wait for its input
    xori t1, fp, 1
    addu t3, a1, k0                             # the next tile's input, DMA issued inline (DMAExec: ~20
    sll t1, t1, 8                               # instructions a call, ~0.4 ms a field)
    addiu t1, t1, %lo(BUF_IN)
    addiu t0, k0, -1
7:
    mfc0 t2, COP0_DMA_FULL
    bnez t2, 7b
    nop
    mtc0 t3, COP0_DMA_RAMADDR
    mtc0 t1, COP0_DMA_SPADDR
    j 2f
    mtc0 t0, COP0_DMA_READ
1:
    jal DMAWaitIdle
    nop
2:
    li t1, %lo(DCTK)
    lqv $v24, 0,t1                              # the YUV rows clobber the decoder's constants
    lw t3, %lo(BFLAGS)
    andi t3, t3, 1
    bnez t3, 4f
    sll t1, fp, 8
    addiu s1, t1, %lo(BUF_IN)
    jal DctTile
    li s2, %lo(BUF_DEC)
4:
    li t1, %lo(YUVK)
    lqv $v05, 0x00,t1                           # the decoder clobbers the YUV factors
    lqv $v06, 0x10,t1
    lqv $v07, 0x20,t1
    lqv $v08, 0x30,t1
    lw t3, %lo(BFLAGS)
    andi t3, t3, 2
    bnez t3, 5f
    li t3, %lo(BUF_DEC)
    li t4, %lo(BUF_DEC) + 128
    sll t1, fp, 9
    jal YuvTileP
    addiu t8, t1, %lo(BUF_OUT)
5:
    andi t1, s5, 255
    lw s0, %lo(IDXBUF)(t1)
    sll t1, fp, 9
    addiu s4, t1, %lo(BUF_OUT)
    lw t3, %lo(BFLAGS)
    andi t3, t3, 4
    bnez t3, 6f
    nop
8:
    mfc0 t2, COP0_DMA_FULL                      # the tile out, inline too
    bnez t2, 8b
    nop
    mtc0 s0, COP0_DMA_RAMADDR
    mtc0 s4, COP0_DMA_SPADDR
    mtc0 t5, COP0_DMA_WRITE
6:
    addiu s5, s5, 4
    addu a1, a1, k0
    addiu a3, a3, -1
    blez a3, FDone
    xori fp, fp, 1
    andi t1, s5, 255
    bnez t1, FNext
    nop
    move s0, a2
    li s4, %lo(IDXBUF)
    jal DMAIn                                   # the next 64 tile addresses (waits for the queue: fine)
    li t0, 255
    j FNext
    addiu a2, a2, 256
FDone:
    jal DMAWaitIdle
    nop
    jr v1
    nop
    .endfunc

#include "rsp_yuvp.inc"
#include "rsp_dct.inc"
