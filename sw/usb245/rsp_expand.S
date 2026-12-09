# rsp_expand: RSP overlay for sc64stream's 24-bit wire format. Expands packed big-endian RGB (3 bytes/pixel) to
# RGBA8888 (alpha 0xFF): DMA 256 pixels into DMEM, expand with the scalar unit (DMEM loads never miss), DMA out.
# The CPU version spent ~6 ms a frame on RDRAM cache misses; queued in rspq it also runs ahead of the RDP commands
# that use the result.
#include <rsp_queue.inc>

    .data

    RSPQ_BeginOverlayHeader
        RSPQ_DefineCommand Expand24Cmd, 16      # 0x0: scalar. a1 = src RDRAM, a2 = dst RDRAM, a3 = pixels (multiple of 4)
        RSPQ_DefineCommand Expand24VCmd, 16     # 0x1: vector, same arguments; pixels a multiple of 8
        RSPQ_DefineCommand Blit24Cmd, 16        # 0x2: a0 low 16 bits = framebuffer pitch (bytes), a1 = packed 16x8
                                                #      tiles, a2 = u32 RDRAM address per tile (its top-left pixel), a3 = tiles
        RSPQ_DefineCommand Blit16Cmd, 16        # 0x3: same for 16-bit tiles (256 bytes each): a straight copy
        RSPQ_DefineCommand BlitYuvCmd, 16       # 0x4: same for YUV tiles -> RGBA8888: a0 bit 20 = 4:2:2 (256 bytes a
                                                #      tile), else 4:2:0 (192 bytes). Tile: Y 8 rows x 16 (unsigned), then
                                                #      chroma rows of 8 interleaved (U, V) signed pairs (U-128, V-128):
                                                #      4 rows (4:2:0) or 8 (4:2:2). a0 bit 21 (4:2:2 only): planar
                                                #      chroma rows (U 8, V 8, each in gen_dct.py PERM order: rsp_dct.S)
        RSPQ_DefineCommand CopyCmd, 16          # 0x5: tile copies inside a 32-bit framebuffer (pans): a0 low 16 bits
                                                #      = pitch, a1 = u32 (src, dst) RDRAM pairs, a3 = tiles; dst
                                                #      8-byte aligned, src any pixel (odd x: shifted in DMEM)
    RSPQ_EndOverlayHeader

    RSPQ_EmptySavedState

    .align 4
FFMASK: .half 0, 0x00FF, 0, 0x00FF, 0, 0x00FF, 0, 0x00FF    # sets every 4th byte (alpha) to FF
    # YUV -> RGB (full-range BT.601, JPEG): R = Y + 1.402 V, G = Y - 0.344 U - 0.714 V, B = Y + 1.772 U. Y loads as
    # Y << 7 (luv), U / V as C << 8 (lpv); vmulf gives a * b / 32768, so k = coefficient * 16384.
YUVK:   .half 22970, 22970, 22970, 22970, 22970, 22970, 22970, 22970          # R from V
        .half 29032, 29032, 29032, 29032, 29032, 29032, 29032, 29032          # B from U
        .half -5638, -5638, -5638, -5638, -5638, -5638, -5638, -5638          # G from U
        .half -11700, -11700, -11700, -11700, -11700, -11700, -11700, -11700  # G from V
        .half 0x7FFF, 0x7FFF, 0x7FFF, 0x7FFF, 0x7FFF, 0x7FFF, 0x7FFF, 0x7FFF  # alpha: stores as FF
        .half 0x6000, 0x2000, 0, 0, 0, 0, 0, 0                                # 4:2:0 vertical chroma blend: 3/4, 1/4

    .bss
    .align 3
BUF_IN:  .ds.b 768                               # 256 pixels x 3
    .align 4
BUF_OUT: .ds.b 1024                              # 256 pixels x 4 (16-byte aligned for sqv)
    .align 3
IDXBUF:  .ds.b 256                               # Blit24Cmd: 64 tile addresses at a time

    .text

    .func Expand24Cmd
Expand24Cmd:
    move v1, ra
NextChunk:
    blez a3, Done
    li t3, 256
    slt t1, a3, t3                              # n = min(a3, 256)
    beqz t1, 1f
    move v0, t3
    move v0, a3
1:
    # in bytes = n * 3, out bytes = n * 4
    sll t5, v0, 1
    addu t5, t5, v0                             # t5 = in bytes
    sll t6, v0, 2                               # t6 = out bytes

    move s0, a1
    li s4, %lo(BUF_IN)
    jal DMAIn                                   # waits; also means the previous chunk's DMA out is done
    addiu t0, t5, -1

    li s1, %lo(BUF_IN)
    li s2, %lo(BUF_OUT)
    addu s3, s2, t6
Loop:
    lw t3, 0(s1)                                # R0 G0 B0 R1
    lw t4, 4(s1)                                # G1 B1 R2 G2
    lw t5, 8(s1)                                # B2 R3 G3 B3
    ori t8, t3, 0xFF                            # R0 G0 B0 FF
    sw t8, 0(s2)
    sll t8, t3, 24                              # R1 00 00 00
    srl t9, t4, 8                               # 00 G1 B1 R2
    ori t9, t9, 0xFF                            # 00 G1 B1 FF
    or t8, t8, t9
    sw t8, 4(s2)
    sll t8, t4, 16                              # R2 G2 00 00
    srl t9, t5, 16                              # 00 00 B2 R3
    andi t9, t9, 0xFF00                         # 00 00 B2 00
    or t8, t8, t9
    ori t8, t8, 0xFF
    sw t8, 8(s2)
    sll t8, t5, 8                               # R3 G3 B3 00
    ori t8, t8, 0xFF
    sw t8, 12(s2)
    addiu s2, s2, 16
    bne s2, s3, Loop
    addiu s1, s1, 12

    move s0, a2
    li s4, %lo(BUF_OUT)
    jal DMAOutAsync
    addiu t0, t6, -1

    sll t5, v0, 1
    addu t5, t5, v0
    addu a1, a1, t5
    addu a2, a2, t6
    j NextChunk
    subu a3, a3, v0

Done:
    jal DMAWaitIdle                              # the RDP reads the result next
    nop
    jr v1
    nop
    .endfunc

    # Vector version: each pixel's 3 bytes (+1 junk) are loaded with llv straight into their 4-byte slot of a
    # vector register (4 pixels per register), a vor with FFMASK sets alpha, sqv stores 16 bytes. llv only encodes
    # offsets in multiples of 4, so pixels 0-3 of each group of 4 use four base pointers (+0, +3, +6, +9).
    .func Expand24VCmd
Expand24VCmd:
    move v1, ra
    li t1, %lo(FFMASK)
    lqv $v03.e0, 0,t1
VNextChunk:
    blez a3, VDone
    li t3, 256
    slt t1, a3, t3                              # n = min(a3, 256)
    beqz t1, 1f
    move v0, t3
    move v0, a3
1:
    sll t5, v0, 1
    addu t5, t5, v0                             # in bytes
    sll t6, v0, 2                               # out bytes

    move s0, a1
    li s4, %lo(BUF_IN)
    jal DMAIn
    addiu t0, t5, -1

    li s1, %lo(BUF_IN)
    addiu t3, s1, 3
    addiu t4, s1, 6
    addiu t8, s1, 9
    li s2, %lo(BUF_OUT)
    addu s3, s2, t6
VLoop:
    llv $v01.e0, 0,s1
    llv $v01.e2, 0,t3
    llv $v01.e4, 0,t4
    llv $v01.e6, 0,t8
    llv $v02.e0, 12,s1
    llv $v02.e2, 12,t3
    llv $v02.e4, 12,t4
    llv $v02.e6, 12,t8
    vor $v01, $v01, $v03
    vor $v02, $v02, $v03
    sqv $v01.e0, 0,s2
    sqv $v02.e0, 16,s2
    addiu s1, s1, 24
    addiu t3, t3, 24
    addiu t4, t4, 24
    addiu s2, s2, 32
    bne s2, s3, VLoop
    addiu t8, t8, 24

    move s0, a2
    li s4, %lo(BUF_OUT)
    jal DMAOutAsync
    addiu t0, t6, -1

    sll t5, v0, 1
    addu t5, t5, v0
    addu a1, a1, t5
    addu a2, a2, t6
    j VNextChunk
    subu a3, a3, v0

VDone:
    jal DMAWaitIdle
    nop
    jr v1
    nop
    .endfunc

    # Blit24Cmd: expand two tiles at a time (vector loop above) and DMA each straight into the framebuffer as
    # 8 rows of 64 bytes at the framebuffer pitch: no RDP (16-pixel-wide rectangles cost the RDP ~19 us a tile,
    # slower than the beam on busy frames). Tiles come top to bottom, so this stays ahead of the beam.
    .func Blit24Cmd
Blit24Cmd:
    move v1, ra
    andi t9, a0, 0xFFFF                         # pitch (480i: two lines, one field)
    li t1, %lo(FFMASK)
    lqv $v03.e0, 0,t1
    li s5, 0                                    # byte position in the address list
BNext:
    blez a3, BDone
    andi t1, s5, 255
    bnez t1, 1f
    nop
    move s0, a2                                 # next 64 addresses (waits for every earlier DMA)
    li s4, %lo(IDXBUF)
    jal DMAIn
    li t0, 255
    addiu a2, a2, 256
1:
    li v0, 2                                    # n = min(a3, 2) tiles
    slt t1, a3, v0
    beqz t1, 2f
    nop
    move v0, a3
2:
    sll t5, v0, 8
    sll t1, v0, 7
    addu t5, t5, t1                             # in bytes = n * 384
    sll t6, v0, 9                               # out bytes = n * 512

    move s0, a1
    li s4, %lo(BUF_IN)
    jal DMAIn                                   # waits for the previous tiles' DMA out: BUF_OUT is free
    addiu t0, t5, -1

    li s1, %lo(BUF_IN)
    addiu t3, s1, 3
    addiu t4, s1, 6
    addiu t8, s1, 9
    li s2, %lo(BUF_OUT)
    addu s3, s2, t6
BLoop:
    llv $v01.e0, 0,s1
    llv $v01.e2, 0,t3
    llv $v01.e4, 0,t4
    llv $v01.e6, 0,t8
    llv $v02.e0, 12,s1
    llv $v02.e2, 12,t3
    llv $v02.e4, 12,t4
    llv $v02.e6, 12,t8
    vor $v01, $v01, $v03
    vor $v02, $v02, $v03
    sqv $v01.e0, 0,s2
    sqv $v02.e0, 16,s2
    addiu s1, s1, 24
    addiu t3, t3, 24
    addiu t4, t4, 24
    addiu s2, s2, 32
    bne s2, s3, BLoop
    addiu t8, t8, 24

    li s6, %lo(BUF_OUT)
    addu s7, s6, t6
BOut:
    andi t1, s5, 255
    lw s0, %lo(IDXBUF)(t1)
    move s4, s6
    slti t1, t9, 4096 + 64                      # the DMA's row skip is 12 bits (pitch - 64 <= 4095)
    beqz t1, BRows
    nop
    move t1, t9
    jal DMAOutAsync
    li t0, 0x703F                               # DMA_SIZE(64, 8)
    j BTileDone
    nop
BRows:                                          # 480i 32-bit (pitch 5120): 8 single-row DMAs
    li s3, 8
BRow:
    jal DMAOutAsync
    li t0, 63                                   # DMA_SIZE(64, 1)
    addu s0, s0, t9
    addiu s3, s3, -1
    bnez s3, BRow
    addiu s4, s4, 64
BTileDone:
    addiu s6, s6, 512
    bne s6, s7, BOut
    addiu s5, s5, 4

    addu a1, a1, t5
    j BNext
    subu a3, a3, v0

BDone:
    jal DMAWaitIdle
    nop
    jr v1
    nop
    .endfunc

    # CopyCmd: each 16x8 RGBA8888 tile in by one strided DMA, out by another. The DMA engine runs the transfers in
    # order, so one DMEM buffer does (tile i's read is queued after tile i - 1's write). The caller orders the
    # copies so none reads pixels an earlier one wrote (sc64stream: by the motion direction).
    .func CopyCmd
CopyCmd:
    move v1, ra
    andi t9, a0, 0xFFFF
    li s5, 0                                    # IDXBUF offset: 32 pairs a refill
KNext:
    blez a3, KDone
    andi t1, s5, 255
    bnez t1, 1f
    nop
    move s0, a1
    li s4, %lo(IDXBUF)
    jal DMAIn                                   # the next 32 pairs (queued behind the last copy: fine)
    li t0, 255
    addiu a1, a1, 256
1:
    andi t3, s5, 255
    lw s0, %lo(IDXBUF)(t3)                      # source
    andi t4, s0, 7
    bnez t4, KOdd
    li s4, %lo(BUF_OUT)
    move t1, t9
    jal DMAInAsync
    li t0, 0x703F                               # DMA_SIZE(64, 8)
KOut:
    lw s0, %lo(IDXBUF + 4)(t3)                  # destination
    li s4, %lo(BUF_OUT)
    move t1, t9
    jal DMAOutAsync
    li t0, 0x703F
    addiu s5, s5, 8
    j KNext
    addiu a3, a3, -1
KDone:
    jal DMAWaitIdle
    nop
    jr v1
    nop
    # odd x (source 4 bytes off the DMA's 8-byte grid): 8 rows of 72 bytes from the aligned address below into
    # BUF_IN (waited for: the queue runs in order, so the last copy's write is done too), then each row's 64 bytes
    # from offset 4 into BUF_OUT by unaligned vector loads (lqv + lrv)
KOdd:
    li t2, -8
    and s0, s0, t2
    li s4, %lo(BUF_IN)
    move t1, t9
    jal DMAIn
    li t0, 0x7047                               # DMA_SIZE(72, 8)
    andi t3, s5, 255                            # (DMAIn clobbers t2 only; t3 kept for clarity)
    li t5, %lo(BUF_IN) + 4
    li t6, %lo(BUF_OUT)
    li t7, 8
2:
    lqv $v01, 0,t5
    lrv $v01, 16,t5
    lqv $v02, 16,t5
    lrv $v02, 32,t5
    lqv $v03, 32,t5
    lrv $v03, 48,t5
    lqv $v04, 48,t5
    lrv $v04, 64,t5
    sqv $v01, 0,t6
    sqv $v02, 16,t6
    sqv $v03, 32,t6
    sqv $v04, 48,t6
    addiu t7, t7, -1
    addiu t5, t5, 72
    bnez t7, 2b
    addiu t6, t6, 64
    j KOut
    nop
    .endfunc

    # Blit16Cmd: 16-bit tiles need no conversion: DMA 4 tiles (1 KB) into DMEM, DMA each out at the pitch
    .func Blit16Cmd
Blit16Cmd:
    move v1, ra
    andi t9, a0, 0xFFFF
    li s5, 0
CNext:
    blez a3, BDone
    andi t1, s5, 255
    bnez t1, 1f
    nop
    move s0, a2
    li s4, %lo(IDXBUF)
    jal DMAIn
    li t0, 255
    addiu a2, a2, 256
1:
    li v0, 4                                    # n = min(a3, 4); 4 x 4 bytes keeps the list refill on 256 bytes
    slt t1, a3, v0
    beqz t1, 2f
    nop
    move v0, a3
2:
    sll t5, v0, 8                               # n * 256 bytes
    move s0, a1
    li s4, %lo(BUF_OUT)
    jal DMAIn                                   # waits for the previous tiles' DMA out
    addiu t0, t5, -1
    li s6, %lo(BUF_OUT)
    addu s7, s6, t5
COut:
    andi t1, s5, 255
    lw s0, %lo(IDXBUF)(t1)
    move s4, s6
    move t1, t9
    jal DMAOutAsync
    li t0, 0x701F                               # DMA_SIZE(32, 8)
    addiu s6, s6, 256
    bne s6, s7, COut
    addiu s5, s5, 4
    addu a1, a1, t5
    j CNext
    subu a3, a3, v0
    .endfunc

    # BlitYuvCmd: 2 tiles at a time: DMA in, convert the rows with the vector unit (chroma pairs are duplicated
    # across two pixels by the .q0 / .q1 element selectors; row loops from gen_yuv.py), sfv scatters each channel
    # to every 4th byte (RGBA; alpha preset), then one DMA out per tile like Blit24Cmd.
    .func BlitYuvCmd
BlitYuvCmd:
    move v1, ra
    li t1, %lo(YUVK)
    lqv $v05, 0x00,t1
    lqv $v06, 0x10,t1
    lqv $v07, 0x20,t1
    lqv $v08, 0x30,t1
    lqv $v09, 0x40,t1
    lqv $v10, 0x50,t1
    andi t9, a0, 0xFFFF                         # pitch
    lui t1, 0x20
    and t7, a0, t1                              # t7 != 0: planar chroma
    lui t1, 0x10
    and a0, a0, t1                              # a0 != 0: 4:2:2
    li k0, 192                                  # bytes per tile in
    beqz a0, 1f
    nop
    li k0, 256
1:
    vnor $v15, vzero, vzero                     # BUF_OUT all 0xFF: the alpha bytes stay, sfv writes R, G, B
    li t1, 1024
2:
    addiu t1, t1, -16
    addiu t2, t1, %lo(BUF_OUT)
    bnez t1, 2b
    sqv $v15, 0,t2
    li s5, 0                                    # tile number * 4 (IDXBUF offset)
    blez a3, YDone
    li t6, 0                                    # buffer half of this tile
    li s7, 0                                    # row DMAs pending (480i: fp = DMEM, t5 = RDRAM of the next)
    move s0, a2
    li s4, %lo(IDXBUF)
    jal DMAIn                                   # the first 64 tile addresses
    li t0, 255
    addiu a2, a2, 256
    move s0, a1
    li s4, %lo(BUF_IN)
    jal DMAIn                                   # the first tile: waited for
    addiu t0, k0, -1
    # One tile a pass, double-buffered: while tile i converts from IN[i & 1] into OUT[i & 1], tile i + 1 loads
    # into the other half and tile i - 1 goes out. Issuing the next load waits for the DMA queue (2 deep) to be
    # "not full", which means this tile's load (queued before the previous tile's output) is done.
YNext:
    li t1, 1
    slt t1, t1, a3
    beqz t1, 1f                                 # last tile: just wait for its input
    xori t1, t6, 1
    addu s0, a1, k0
    sll t1, t1, 8
    addiu s4, t1, %lo(BUF_IN)
    jal DMAInAsync
    addiu t0, k0, -1
    j 2f
    nop
1:
    jal DMAWaitIdle
    nop
2:
    sll t1, t6, 8
    addiu s1, t1, %lo(BUF_IN)
    sll t1, t6, 9
    addiu s2, t1, %lo(BUF_OUT)
YTile:
    move t3, s1                                 # luma rows
    addiu t4, s1, 128                           # chroma rows
    move t8, s2                                 # R bytes (output rows)
    li s6, 4                                    # passes of 2 rows (rsp_yuvrow.inc)
    move t2, t4                                 # 4:2:0: the chroma row above (the tile's top: its own)
    bnez t7, YRowP
    nop
    bnez a0, YRow422
    nop
#include "rsp_yuvrow.inc"
YTileEnd:
    andi t1, s5, 255
    lw s0, %lo(IDXBUF)(t1)
    move s4, s2
    slti t1, t9, 4096 + 64
    beqz t1, YRows
    nop
    move t1, t9
    jal DMAOutAsync
    li t0, 0x703F                               # DMA_SIZE(64, 8)
    j YTileDone
    nop
YRows:                                          # pitch too long for one strided DMA (480i): 8 row DMAs,
    move t5, s0                                 # issued 2 per pass while the next tile converts (YDmaPair)
    move fp, s2
    li s7, 8
YTileDone:
    addiu s5, s5, 4
    addu a1, a1, k0
    addiu a3, a3, -1
    blez a3, YFlush
    xori t6, t6, 1
    andi t1, s5, 255
    bnez t1, YNext
    nop
    move s0, a2
    li s4, %lo(IDXBUF)
    jal DMAIn                                   # the next 64 tile addresses (waits for the queue: fine)
    li t0, 255
    j YNext
    addiu a2, a2, 256

YFlush:                                         # the last tile's pending rows
    jal YDmaPair
    nop
    bnez s7, YFlush
    nop
YDone:
    jal DMAWaitIdle
    nop
    jr v1
    nop
    .endfunc

    # YDmaPair: up to 2 pending row DMAs (s7 left, fp = DMEM row, t5 = RDRAM row, t9 = pitch). Clobbers k1, s0,
    # s4, t0, t1.
    .func YDmaPair
YDmaPair:
    beqz s7, 1f
    move k1, ra
    move s0, t5
    move s4, fp
    jal DMAOutAsync
    li t0, 63
    addu t5, t5, t9
    addiu fp, fp, 64
    move s0, t5
    move s4, fp
    jal DMAOutAsync
    li t0, 63
    addu t5, t5, t9
    addiu fp, fp, 64
    addiu s7, s7, -2
1:
    jr k1
    nop
    .endfunc
