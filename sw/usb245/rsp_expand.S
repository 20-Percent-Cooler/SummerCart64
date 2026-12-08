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
                                                #      4 rows (4:2:0) or 8 (4:2:2)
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

    # BlitYuvCmd: 2 tiles at a time: DMA in, convert each row of 16 pixels with the vector unit (chroma pairs are
    # duplicated across two pixels by the .q0 / .q1 element selectors), sfv scatters each channel to every 4th byte
    # (RGBA), then one DMA out per tile like Blit24Cmd.
    .func BlitYuvCmd
BlitYuvCmd:
    move v1, ra
    li t1, %lo(YUVK)
    lqv $v05, 0x00,t1
    lqv $v06, 0x10,t1
    lqv $v07, 0x20,t1
    lqv $v08, 0x30,t1
    lqv $v09, 0x40,t1
    andi t9, a0, 0xFFFF                         # pitch
    lui t1, 0x10
    and a0, a0, t1                              # a0 != 0: 4:2:2
    li k0, 192                                  # bytes per tile in
    beqz a0, 1f
    nop
    li k0, 256
1:
    li s5, 0
YNext:
    blez a3, YDone
    andi t1, s5, 255
    bnez t1, 1f
    nop
    move s0, a2
    li s4, %lo(IDXBUF)
    jal DMAIn
    li t0, 255
    addiu a2, a2, 256
1:
    li v0, 2
    slt t1, a3, v0
    beqz t1, 2f
    nop
    move v0, a3
2:
    move t5, k0                                 # in bytes = n * k0
    li t1, 2
    bne v0, t1, 3f
    nop
    addu t5, t5, k0
3:
    sll t6, v0, 9                               # out bytes = n * 512
    move s0, a1
    li s4, %lo(BUF_IN)
    jal DMAIn                                   # waits for the previous tiles' DMA out
    addiu t0, t5, -1

    li s1, %lo(BUF_IN)
    li s2, %lo(BUF_OUT)
    move fp, v0                                 # tiles left in this chunk
YTile:
    move t3, s1                                 # luma row
    addiu t4, s1, 128                           # chroma row
    move t8, s2                                 # R bytes (output row)
    li s6, 8
YRow:
    addiu k1, t8, 1                             # G
    addiu s3, t8, 2                             # B
    addiu s7, t8, 3                             # A
    luv $v01, 0,t3
    luv $v02, 8,t3
    lpv $v03, 0,t4
    lpv $v04, 8,t4
    # pixels 0-7
    vmulf $v13, $v05, $v03.q1
    vadd $v10, $v01, $v13
    vge $v10, $v10, vzero
    vmulf $v13, $v06, $v03.q0
    vadd $v12, $v01, $v13
    vge $v12, $v12, vzero
    vmulf $v13, $v07, $v03.q0
    vmacf $v13, $v08, $v03.q1
    vadd $v11, $v01, $v13
    vge $v11, $v11, vzero
    sfv $v10, 0, 0, t8
    sfv $v10, 8, 16, t8
    sfv $v11, 0, 0, k1
    sfv $v11, 8, 16, k1
    sfv $v12, 0, 0, s3
    sfv $v12, 8, 16, s3
    sfv $v09, 0, 0, s7
    sfv $v09, 8, 16, s7
    # pixels 8-15
    vmulf $v13, $v05, $v04.q1
    vadd $v10, $v02, $v13
    vge $v10, $v10, vzero
    vmulf $v13, $v06, $v04.q0
    vadd $v12, $v02, $v13
    vge $v12, $v12, vzero
    vmulf $v13, $v07, $v04.q0
    vmacf $v13, $v08, $v04.q1
    vadd $v11, $v02, $v13
    vge $v11, $v11, vzero
    sfv $v10, 0, 32, t8
    sfv $v10, 8, 48, t8
    sfv $v11, 0, 32, k1
    sfv $v11, 8, 48, k1
    sfv $v12, 0, 32, s3
    sfv $v12, 8, 48, s3
    sfv $v09, 0, 32, s7
    sfv $v09, 8, 48, s7

    addiu t3, t3, 16
    addiu t8, t8, 64
    bnez a0, 4f                                 # 4:2:2: a chroma row per luma row
    andi t1, s6, 1                              # 4:2:0: next chroma row after rows 1, 3, 5, 7 (s6 odd)
    beqz t1, 5f
    nop
4:
    addiu t4, t4, 16
5:
    addiu s6, s6, -1
    bnez s6, YRow
    nop
    addu s1, s1, k0
    addiu fp, fp, -1
    bnez fp, YTile
    addiu s2, s2, 512

    li s6, %lo(BUF_OUT)
    addu s7, s6, t6
YOut:
    andi t1, s5, 255
    lw s0, %lo(IDXBUF)(t1)
    move s4, s6
    slti t1, t9, 4096 + 64
    beqz t1, YRows
    nop
    move t1, t9
    jal DMAOutAsync
    li t0, 0x703F                               # DMA_SIZE(64, 8)
    j YTileDone
    nop
YRows:
    li s3, 8
YRow1:
    jal DMAOutAsync
    li t0, 63
    addu s0, s0, t9
    addiu s3, s3, -1
    bnez s3, YRow1
    addiu s4, s4, 64
YTileDone:
    addiu s6, s6, 512
    bne s6, s7, YOut
    addiu s5, s5, 4

    addu a1, a1, t5
    j YNext
    subu a3, a3, v0

YDone:
    jal DMAWaitIdle
    nop
    jr v1
    nop
    .endfunc
