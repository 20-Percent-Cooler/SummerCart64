/*
 * sc64stream: show frames the Mac writes into the SummerCart64's SDRAM (stream.py).
 *
 * SDRAM layout (SC64 address; the N64 sees it at +0x10000000):
 *   0x02000000  header: 'STRM', seq (u32), mode (u32: bit 0 = 640 wide, bit 1 = 8-bit, bit 2 = tiles; bits 3-7
 *               below; bit 8 = DCT tiles (dct.py), bit 9 = profile S, bit 10 = profile L (neither: M), bit 11 = VI
 *               de-dither), +0x0C ahead (frames the Mac may run ahead; bit 8 = phase-locked catch-up),
 *               +0x10 audio write position (u32, bytes written since the start, never wraps in practice)
 *               +0x20 ACK, written by the N64 (the Mac sets ROM_WRITE_ENABLE): the last tiles frame applied;
 *                     bit 31 = send a keyframe
 *               +0x24 / +0x28 (direct mode, N64): seq of the last frame placed / its slack in us = how long it sat
 *                     ready (DMA done) before its placement zone; the Mac phase-locks its sends to it (--lock)
 *   mode bit 6 = YUV wire (with bit 4): 16x8 tiles as Y (128 bytes) + interleaved signed (U-128, V-128) pairs,
 *               8 per chroma row: 4 rows (4:2:0, 192 bytes) or with bit 7 8 rows (4:2:2, 256 bytes); the RSP
 *               converts them to RGBA8888 (full-range BT.601).
 *   mode bit 5 = 24-bit wire (with bit 4): tiles sent as packed RGB, 384 bytes; the RSP expands them to RGBA8888.
 *   mode bit 4 = 32-bit (tiles only): RGBA8888 big-endian, 512-byte tiles, 32-bit framebuffers (the N64's DAC
 *               takes 7 bits per channel).
 *   mode bit 3 = 480i (with bits 0 + 2): each frame is one 640x240 field, slot flags bit 1 = odd field; the N64 keeps
 *               one master per field and draws both into a 640x480 interlaced framebuffer.
 *   tiles mode (16-bit, exact): only the 16x8 tiles that changed. Slot: u32 count, u32 flags (bit 0 = keyframe),
 *               u16 tile index (row * tiles_per_row + col) x count padded to 8 bytes, then 256 bytes per tile
 *               (8 rows of 32 bytes). The N64 applies every frame in order (the Mac waits on ACK, at most 3
 *               ahead), one per vblank, straight into the one framebuffer on screen (see "DIRECT display" below;
 *               only 32-bit-wire 480i still uses field masters + a full-screen copy).
 *               Stock gateware can't carry 640x240 16-bit at 60 fps raw (USB + cart reads add up; this fork's
 *               overlap + prefetch gateware can); a typical N64 game frame changes 6-18 % of its tiles.
 *   0x02010000  audio ring, 256 KiB: 48 kHz stereo 16-bit big-endian (1.36 s)
 *   0x02100000  slot 0, + 0x100000 per slot, 4 slots: one frame each, no padding. 16-bit: RGBA5551 big-endian.
 *               8-bit: a 256-entry RGBA5551 palette (512 bytes), then one index byte per pixel; the N64 expands
 *               it into the framebuffer. Half the bytes: on stock gateware the N64's cart reads and the
 *               Mac's USB writes add up (16-bit 320x240: 13.6 + 10.6 ms = 41 fps).
 * The Mac writes the frame into slot seq % 4, then the header. The N64 polls the header; a new seq is DMAed
 * straight into a free framebuffer and shown on the next vblank (frames the N64 can't keep up with are skipped).
 * The cartridge bus runs at lat 0x10, pwd 0x02, pgs 0x0F, rls 0x01: pibench ~22.5 MB/s, clean 5/5 with the PI prefetch
 * gateware (n64_pi.sv, firmware v2.20.2-usb245.2). Stock gateware is clean only to pwd 03 / rls 02 (16.4 MB/s), and
 * the usb-overlap builds only to pwd 04 (14.6): on those, put the old line back (lat 0x10, pwd 0x04, pgs 0x07, rls 0x02).
 * lat 0x05 (22.9 MB/s in pibench's 1 MiB DMAs) is NOT safe here: single io_reads of the header came back wrong while the
 * Mac's USB writes held the SDRAM (the first word has to arrive within the latency): 2026-12-08 assert in audioPump.
 * Filters off at 640x240 (one pixel per output column); 320x240 needs FILTERS_RESAMPLE (libdragon asserts).
 */
#include <libdragon.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <malloc.h>

#define PI_REGS ((volatile uint32_t *)0xA4600000)
/* Bus timing per direction (PI prefetch gateware): reads (the picture and audio DMAs) at pwd 02 / pgs 0F / rls 01, writes
 * (ACK, stats, the USB log) at the old safe pwd 04 / pgs 07 / rls 02: the fast pulse is too short for the cart to latch
 * write data (2026-12-08: the N64 log stopped). The timing may only change with the PI idle. */
static inline void piWait(void) { while (PI_REGS[4] & 3) {} }
static inline bool piBusy(void) { return PI_REGS[4] & 3; }
static inline void piFast(void) { piWait(); PI_REGS[6] = 0x02; PI_REGS[7] = 0x0F; PI_REGS[8] = 0x01; }
static inline void piSlow(void) { piWait(); PI_REGS[6] = 0x04; PI_REGS[7] = 0x07; PI_REGS[8] = 0x02; }
#define ioW(a, v) do { piSlow(); io_write((a), (v)); } while (0)
static void sdIdle(void);
#define LOG(...) do { sdIdle(); piSlow(); debugf(__VA_ARGS__); } while (0)   /* the USB log is a cart command too:
                                                                          * not while an SD read runs */
#define HDR   0x12000000UL
#define SLOT0 0x12100000UL
#define SLOT_STEP 0x100000UL   /* 1 MiB: a 32-bit keyframe is 8 + 2400 + 1200 x 512 bytes */
#define SLOTS 4
#define MAGIC 0x5354524DUL   /* 'STRM' */
#define ACK (HDR + 0x20)
#define TILE_W 16
#define TILE_H 8
#define TILE_BYTES_MAX (TILE_W * TILE_H * 4)
#define BPP() ((sMode & 16) ? 4 : 2)              /* bytes per pixel: mode bit 4 = 32-bit */
#define TILE_BYTES (TILE_W * TILE_H * BPP())
/* bytes per tile on the wire: YUV 4:2:2 256 / 4:2:0 192, 24-bit 384, else as drawn */
static const uint32_t kDctBytes[3] = { 96, 64, 176 };   /* dct.tile_bytes: profile 0 M, 1 S, 2 L (rsp_dct DCTP order) */
#define DCT_PROF() ((sMode & 1024) ? 2 : (sMode & 512) ? 1 : 0)   /* the stream's profile (frames can override) */
#define WIRE_TILE() ((sMode & 256) ? kDctBytes[DCT_PROF()] : (sMode & 64) ? ((sMode & 128) ? 256u : 192u) : (sMode & 32) ? TILE_W * TILE_H * 3u : (uint32_t)TILE_BYTES)
#define MAX_TILES ((640 / TILE_W) * (240 / TILE_H))
/* SD card playback (sdrec.py files): a feeder on the N64 does the Mac's part (records -> slots + audio ring), and the
 * header words come from here instead of the cart */
static bool sSd;
static volatile bool sSdStopReq;   /* Start pressed while playing from the card */
static uint32_t sSdHdr[5];   /* 'STRM', seq, mode, ahead, audio write position */
static inline uint32_t hdrRead(uint32_t off) {
    if (sSd) return off < 20 ? sSdHdr[off / 4] : 0;
    return io_read(HDR + off);
}
#define AUD_RING 0x12010000UL
#define AUD_SIZE 0x40000UL
#define AUD_RATE 48000
#define AUD_PREFILL (AUD_RATE * 4 * 3 / 20)   /* 150 ms queued before playing: more than one AI buffer (the Mac
                                                  * writes ~16 ms at a time) */

static uint32_t sAudRd, sAudUnder;
static bool sAudOn;

/* Feed every free AI buffer: from the ring if the Mac has written enough, else silence */
static void audioPump(void) {
    while (audio_can_write()) {
        short *buf = audio_write_begin();
        const uint32_t bytes = (uint32_t)audio_get_buffer_length() * 4;
        const uint32_t wr = hdrRead(16);
        if (wr < sAudRd || wr - sAudRd > AUD_SIZE / 2) { sAudOn = false; }   /* restarted or far behind */
        if (!sAudOn && wr >= AUD_PREFILL) { sAudRd = wr - AUD_PREFILL; sAudOn = true; }
        if (sAudOn && wr - sAudRd >= bytes) {
            data_cache_hit_writeback_invalidate(buf, bytes);
            const uint32_t off = sAudRd % AUD_SIZE, first = off + bytes > AUD_SIZE ? AUD_SIZE - off : bytes;
            piFast(), dma_read(buf, AUD_RING + off, first);
            if (first < bytes) piFast(), dma_read((uint8_t *)buf + first, AUD_RING, bytes - first);
            sAudRd += bytes;
        } else {
            memset(buf, 0, bytes);           /* short: one buffer of silence, keep the position (no re-prefill jump) */
            if (sAudOn) sAudUnder++;
        }
        audio_write_end();
    }
}

static int sMode = -1;
static uint32_t sFbBytes;   /* the current display's framebuffers (back on the heap once it closes) */
/* tiles mode: the whole picture, and one slot's payload */
/* one master per field (480i: field 0 = even lines, 1 = odd; progressive uses [0]) */
/* The big buffers are allocated at boot (allocBuffers), sized to the RAM: 8 MB (Expansion Pak) gets every mode;
 * 4 MB gets 16-bit tiles only (no 32-bit tiles, 24-bit wire, YUV, DCT: modeFits) */
static bool sBigRam;
#define EXP_WORDS (MAX_TILES * TILE_W * TILE_H)   /* sExp[i]: 640 x 240 RGBA8888 */
#define PAY_BYTES(tb) (8 + MAX_TILES * 2 + 8 + MAX_TILES * (tb))
static uint8_t *sMaster[2];   /* RDP color image: 64-byte aligned; 16- or 32-bit pixels, 640 x 240 */
/* two payload buffers: the RDP may still be reading one while the next frame is DMAed into the other */
static uint8_t *sPay[2];   /* PAY_BYTES(TILE_BYTES_MAX) with the Pak, PAY_BYTES(16-bit tile) without */
/* 24-bit wire (mode bit 5): tiles arrive as packed RGB (384 bytes), the CPU expands them to RGBA8888 here */
static uint32_t *sExp[2];   /* EXP_WORDS each; NULL without the Pak */
static void expInval(void) { for (int i = 0; i < 2; i++) if (sExp[i]) data_cache_hit_writeback_invalidate(sExp[i], EXP_WORDS * 4); }
static rspq_syncpoint_t sPaySync[2];
DEFINE_RSP_UCODE(rsp_expand);
static uint32_t sExpOvl;   /* rspq overlay id of rsp_expand */
DEFINE_RSP_UCODE(rsp_dct);
static uint32_t sDctOvl;   /* rspq overlay id of rsp_dct (--dct decoder; its own overlay: IMEM is 4 KB) */
static uint32_t sExpCmd;   /* 1 = vector version (if the boot self-test matched), 0 = scalar */

/* reference: packed big-endian RGB -> RGBA8888 */
static void expand24ref(const uint8_t *s, uint32_t *d, uint32_t npix) {
    for (uint32_t i = 0; i < npix; i++, s += 3) d[i] = ((uint32_t)s[0] << 24) | ((uint32_t)s[1] << 16) | ((uint32_t)s[2] << 8) | 0xFF;
}

/* Boot self-test: both RSP versions against the reference on a pattern (the vector one relies on llv at unaligned
 * addresses), timed on a frame's worth of pixels; logs the result and picks the vector version only if exact */
static void expandSelfTest(void) {
    enum { N = 28672 };                          /* ~18 % of 640x240 */
    uint8_t *src = sPay[0];
    uint32_t *dst = sExp[0], *ref = sExp[1];
    for (int i = 0; i < N * 3; i++) src[i] = (uint8_t)(i * 7 + 3 + (i >> 8));
    expand24ref(src, ref, N);
    data_cache_hit_writeback(src, N * 3);
    unsigned long us[2]; int bad[2];
    for (int c = 0; c < 2; c++) {
        memset(dst, 0, N * 4);
        data_cache_hit_writeback_invalidate(dst, N * 4);
        uint64_t t = get_ticks();
        rspq_write(sExpOvl, c, 0, PhysicalAddr(src), PhysicalAddr(dst), N);
        rspq_wait();
        us[c] = (unsigned long)TICKS_TO_US(get_ticks() - t);
        data_cache_hit_invalidate(dst, N * 4);
        bad[c] = 0;
        for (int i = 0; i < N; i++) if (dst[i] != ref[i]) { if (!bad[c]) LOG("EXP cmd %d first bad px %d: %08lx want %08lx\n", c, i, (unsigned long)dst[i], (unsigned long)ref[i]); bad[c]++; }
    }
    sExpCmd = bad[1] ? 0 : 1;
    LOG("EXP scalar %lu us bad %d | vector %lu us bad %d -> using %s\n", us[0], bad[0], us[1], bad[1], sExpCmd ? "vector" : "scalar");
    expInval();
}

/* Boot self-test of the RSP YUV command (rsp_expand.S BlitYuvCmd) against a float reference: 4 tiles of a pattern,
 * drawn into a linear buffer (pitch 64 = tile after tile); logs the worst channel error */
static int sYuvBad[2] = { -1, -1 };   /* self-test result, also on the FPS log line */
static void yuvSelfTest(int is422) {
    enum { NT = 4 };
    const int tin = is422 ? 256 : 192, crow = is422 ? 1 : 2;
    uint8_t *src = sPay[0];
    uint32_t *dst = sExp[0], *lst = sExp[1];
    for (int t = 0; t < NT; t++) {
        uint8_t *tp = src + t * tin;
        for (int i = 0; i < 128; i++) tp[i] = (uint8_t)(i * 13 + t * 61 + (i >> 4) * 7);
        for (int i = 128; i < tin; i++) tp[i] = (uint8_t)((i * 37 + t * 91) ^ 0x55);
        lst[t] = PhysicalAddr(dst + t * 128);
    }
    data_cache_hit_writeback(src, NT * tin); data_cache_hit_writeback(lst, NT * 4);
    memset(dst, 0, NT * 512); data_cache_hit_writeback_invalidate(dst, NT * 512);
    uint64_t t0 = get_ticks();
    rspq_write(sExpOvl, 4, 64 | (is422 ? 1u << 20 : 0), PhysicalAddr(src), PhysicalAddr(lst), NT);
    rspq_wait();
    const unsigned long us = (unsigned long)TICKS_TO_US(get_ticks() - t0);
    data_cache_hit_invalidate(dst, NT * 512);
    int worst = 0, bad = 0;
    for (int t = 0; t < NT; t++) for (int y = 0; y < 8; y++) for (int x = 0; x < 16; x++) {
        const uint8_t *tp = src + t * tin;
        const int Y = tp[y * 16 + x];
        /* 4:2:0: rows blend 3/4 their chroma row + 1/4 the next one up (even rows) / down (odd), clamped to the tile */
        const int k = y / crow, kn = crow == 1 ? k : (y & 1) ? (k < 3 ? k + 1 : k) : (k > 0 ? k - 1 : k);
        const float U = 0.75f * (int8_t)tp[128 + k * 16 + (x / 2) * 2] + 0.25f * (int8_t)tp[128 + kn * 16 + (x / 2) * 2],
                    V = 0.75f * (int8_t)tp[128 + k * 16 + (x / 2) * 2 + 1] + 0.25f * (int8_t)tp[128 + kn * 16 + (x / 2) * 2 + 1];
        float rf = Y + 1.402f * V, gf = Y - 0.344136f * U - 0.714136f * V, bf = Y + 1.772f * U;
        const int want[3] = { rf < 0 ? 0 : rf > 255 ? 255 : (int)(rf + 0.5f), gf < 0 ? 0 : gf > 255 ? 255 : (int)(gf + 0.5f),
                              bf < 0 ? 0 : bf > 255 ? 255 : (int)(bf + 0.5f) };
        const uint32_t px = dst[t * 128 + y * 16 + x];
        const int got[4] = { (int)(px >> 24), (int)((px >> 16) & 255), (int)((px >> 8) & 255), (int)(px & 255) };
        for (int c = 0; c < 3; c++) { const int e = abs(got[c] - want[c]); if (e > worst) worst = e; }
        if (got[3] != 255 || abs(got[0] - want[0]) > 2 || abs(got[1] - want[1]) > 2 || abs(got[2] - want[2]) > 2) {
            if (!bad) LOG("YUV%s first bad t%d y%d x%d: %08lx want %02x%02x%02xff\n", is422 ? "422" : "420", t, y, x,
                             (unsigned long)px, want[0], want[1], want[2]);
            bad++;
        }
    }
    sYuvBad[is422] = bad;
    LOG("YUV%s test: %d bad px, worst error %d, %lu us for %d tiles\n", is422 ? "422" : "420", bad, worst, us, NT);
    expInval();
}
/* Controller 1, read every main-loop pass (~1 ms) instead of once a frame (libdragon's joypad: up to 16.7 ms old):
 * a raw Joybus "N64 controller read" (command 0x01, 4 bytes back) queued with joybus_exec_async, which runs it in
 * order with libdragon's own reads. Port 0 block: tx len, rx len, command, 4 reply bytes, end marker, start flag. */
#include <joybus.h>
static uint8_t sJoyBlock[JOYBUS_BLOCK_SIZE] = { 1, 4, 0x01, 0xFF, 0xFF, 0xFF, 0xFF, 0xFE, [JOYBUS_BLOCK_SIZE - 1] = 0x01 };
static volatile bool sJoyPending;
static volatile uint32_t sJoyRaw = 0xFFFFFFFF;   /* buttons (A = bit 31 ... C-right = bit 16), stick x, stick y */
static volatile uint64_t sJoyT;                  /* get_ticks() when that reply came back (controller latency stamp) */
static void joyDone(uint64_t *out, void *ctx) {
    const uint8_t *o = (const uint8_t *)out;
    sJoyT = get_ticks();
    if (o[1] == 4) sJoyRaw = ((uint32_t)o[3] << 24) | ((uint32_t)o[4] << 16) | ((uint32_t)o[5] << 8) | o[6];
    else sJoyRaw = 0xFFFFFFFF;   /* rx length flags: no controller */
    sJoyPending = false;
}
static void joyKick(void) {
    if (sJoyPending) return;
    sJoyPending = true;
    joybus_exec_async(sJoyBlock, joyDone, NULL);
}
/* Send controller 1 to the Mac: on a button change, or a stick move of 2+ counts (at most every 4 ms), with the tick
 * the reading came back at (the Mac turns it into controller -> Mac latency). Needs the PI: call with it idle.
 * buttonsOnly: in the middle of a frame's DMA, only a button change goes out; stick-only lines (up to 250 a second)
 * wait for the frame to finish (sent between the pieces they made frames miss their vblank). */
static void sdKeys(uint16_t keys, uint16_t prev);
static void joyService(bool buttonsOnly) {
    static uint16_t lastKeys = 0xFFFF, sdPrev = 0xFFFF;
    static int lastX, lastY;
    static uint64_t lastStickT;
    joyKick();
    disable_interrupts();
    const uint32_t raw = sJoyRaw; const uint64_t jt = sJoyT;
    enable_interrupts();
    const uint16_t keys = (uint16_t)(raw >> 16);
    const int jx = (int8_t)(raw >> 8), jy = (int8_t)raw;
    if (keys != sdPrev) { const uint16_t p = sdPrev; sdPrev = keys; sdKeys(keys, p); }
    if (sSd) return;   /* playing from the card: no controller lines to the Mac (the log waits for SD reads) */
    const bool stickMoved = abs(jx - lastX) >= 2 || abs(jy - lastY) >= 2;
    if (keys != lastKeys || (!buttonsOnly && stickMoved && get_ticks() - lastStickT >= TICKS_FROM_MS(4))) {
        LOG("JOY %04X %d %d %08lX %08lX\n", keys, jx, jy, (unsigned long)(uint32_t)jt, (unsigned long)(uint32_t)get_ticks());
        lastKeys = keys; lastX = jx; lastY = jy; lastStickT = get_ticks();
    }
}
static bool sPayBusy[2];
static int sPayNext;
static uint32_t sWantKey = 3;   /* fields that need a keyframe (bit 0 / bit 1); progressive clears both at once */
static uint32_t sApplied;
static bool sDirty;   /* tiles: the master has frames not shown yet */
static bool sInVbl;   /* direct mode: the beam was in vblank at the last check */

/* ---- SD card playback ----------------------------------------------------------------------------------------------
 * sdrec.py files (stream.py --record): sector 0 header, records (slot payload padded to a sector, then its audio in
 * whole sectors), the index at the end (u32 payload bytes, u32 audio bytes per record). The SummerCart64 reads the card
 * straight into its SDRAM ('I' sector, 's' read: SD -> cart, no RDRAM): payloads into slot seq % 4, audio into the ring,
 * at most 3 records ahead of the frame being applied (the Mac's rule). Then the pipeline runs as for the Mac's stream.
 * The file may be fragmented: its clusters are mapped once (FatFs) into runs of card sectors. Loops at the end. */
#include <fatfs/ff.h>
#define SC_STATUS 0x1FFF0000UL
#define SC_DATA0  0x1FFF0004UL
#define SC_DATA1  0x1FFF0008UL
#define SC_BUSY   0x80000000UL
#define SC_ERR    0x40000000UL
#define SD_INDEX  0x12800000UL   /* the file's index in cart SDRAM (8 bytes a record; the deployer's buffer at 0x13FE0000) */
#define SD_EXT_MAX 4096
#define SD_FILES  32
#define SD_ROWS   14   /* menu lines that fit under the header */
static struct { uint32_t fsec, lba, n; } sSdExt[SD_EXT_MAX];   /* file sector fsec.. = card sector lba.., n sectors */
static int sSdNExt, sSdExtCur;
static FIL sSdFil;
static uint32_t sSdRecs, sSdFirst;   /* records; the first record's file sector */
static uint32_t sSdRec, sSdSec;      /* the next record to load (0-based) and its file sector */
static uint32_t sSdLoaded, sSdAwr;   /* seq of the last record in the cart; audio bytes loaded */
static bool sSdBusy;                 /* an 's' read is running */
static int sSdErr;
static struct { uint32_t fsec, n, pi; } sSdQ[4];   /* the record's reads not done yet */
static int sSdQn, sSdQi;
static uint32_t sSdPart;             /* sectors of the read running */
static uint32_t sSdPendSeq, sSdPendAwr;
static uint64_t sSdPollT, sSdT0;
static uint32_t sSdSectors, sSdWaitSlot, sSdUs, sSdUsMax;   /* for the log */
static uint64_t sSdStart;
static char sSdName[SD_FILES][64];
static int sSdN, sSdSel = 0;
static bool sSdCard;
static bool sForceIdle;              /* back to the waiting screen now (playback stopped) */
static bool sWaiting;                /* the waiting screen is up */
static const char *sWaitMsg = "waiting for frames from the Mac";

static uint32_t sdFind(uint32_t fsec) {   /* -> run index containing file sector fsec, or -1 */
    if (sSdExtCur >= sSdNExt || fsec < sSdExt[sSdExtCur].fsec) sSdExtCur = 0;
    while (sSdExtCur < sSdNExt && fsec >= sSdExt[sSdExtCur].fsec + sSdExt[sSdExtCur].n) sSdExtCur++;
    return sSdExtCur < sSdNExt ? (uint32_t)sSdExtCur : ~0u;
}
/* start reading up to n file sectors at fsec into the cart at pi; -> sectors started (stops at a run's end), 0 = error */
static uint32_t sdStart(uint32_t fsec, uint32_t n, uint32_t pi) {
    const uint32_t e = sdFind(fsec);
    if (e == ~0u) return 0;
    const uint32_t left = sSdExt[e].fsec + sSdExt[e].n - fsec, m = n < left ? n : left;
    piSlow();
    io_write(SC_DATA0, sSdExt[e].lba + (fsec - sSdExt[e].fsec)); io_write(SC_DATA1, 0); io_write(SC_STATUS, 'I');
    uint32_t st; while ((st = io_read(SC_STATUS)) & SC_BUSY) {}
    if (st & SC_ERR) return 0;
    io_write(SC_DATA0, pi); io_write(SC_DATA1, m); io_write(SC_STATUS, 's');
    sSdBusy = true; sSdPart = m; sSdStart = get_ticks();
    return m;
}
/* wait for the read running (keeps sSdBusy: sdPump finishes it) */
static void sdIdle(void) {
    if (!sSdBusy) return;
    piWait(); piSlow();
    while (io_read(SC_STATUS) & SC_BUSY) {}
}
static int sdReadSync(uint32_t fsec, uint32_t n, uint32_t pi) {
    while (n) {
        const uint32_t m = sdStart(fsec, n, pi);
        if (!m) return -1;
        while (io_read(SC_STATUS) & SC_BUSY) {}
        sSdBusy = false;
        if (io_read(SC_STATUS) & SC_ERR) return -1;
        fsec += m; n -= m; pi += m * 512;
    }
    return 0;
}
static void sdNextPart(void) {
    while (sSdQi < sSdQn && !sSdQ[sSdQi].n) sSdQi++;
    if (sSdQi >= sSdQn) return;
    if (!sdStart(sSdQ[sSdQi].fsec, sSdQ[sSdQi].n, sSdQ[sSdQi].pi)) sSdErr = 2;
}
/* The feeder: call often, with the PI idle. Finishes a read, starts the next piece, publishes a loaded record (its seq
 * and audio position, as the Mac's header write), queues the next record when its slot is free. */
static void sdPump(void) {
    if (!sSd || sSdErr || piBusy()) return;
    if (sSdBusy) {
        const uint64_t now = get_ticks();
        if (now - sSdPollT < TICKS_FROM_US(40)) return;   /* status polls cost a cart read each */
        sSdPollT = now;
        piSlow();
        const uint32_t st = io_read(SC_STATUS);
        if (st & SC_BUSY) return;
        sSdBusy = false;
        { const uint32_t us = TICKS_TO_US(get_ticks() - sSdStart); sSdUs += us; if (us > sSdUsMax) sSdUsMax = us; }
        if (st & SC_ERR) { sSdErr = 1; return; }
        sSdSectors += sSdPart;
        sSdQ[sSdQi].fsec += sSdPart; sSdQ[sSdQi].n -= sSdPart; sSdQ[sSdQi].pi += sSdPart * 512;
        sdNextPart();
        if (sSdBusy || sSdErr) return;
    }
    if (sSdPendSeq) {   /* all of it in: the header write */
        sSdHdr[4] = sSdPendAwr; sSdHdr[1] = sSdPendSeq; sSdLoaded = sSdPendSeq; sSdPendSeq = 0;
    }
    if (sSdLoaded + 1 > sApplied + 3) { sSdWaitSlot++; return; }   /* slot (seq % 4) may still be read */
    piSlow();
    const uint32_t pay = io_read(SD_INDEX + sSdRec * 8), aud = io_read(SD_INDEX + sSdRec * 8 + 4);
    if (sAudOn && sSdAwr + aud - sAudRd > AUD_SIZE) return;     /* the ring is full (never, 3 records ahead) */
    const uint32_t seq = sSdLoaded + 1, psec = (pay + 511) / 512;
    const uint32_t off = sSdAwr % AUD_SIZE, first = aud < AUD_SIZE - off ? aud : AUD_SIZE - off;
    sSdQn = 0; sSdQi = 0;
    sSdQ[sSdQn].fsec = sSdSec; sSdQ[sSdQn].n = psec; sSdQ[sSdQn++].pi = SLOT0 + (seq % SLOTS) * SLOT_STEP;
    sSdQ[sSdQn].fsec = sSdSec + psec; sSdQ[sSdQn].n = first / 512; sSdQ[sSdQn++].pi = AUD_RING + off;
    sSdQ[sSdQn].fsec = sSdSec + psec + first / 512; sSdQ[sSdQn].n = (aud - first) / 512; sSdQ[sSdQn++].pi = AUD_RING;
    sSdSec += psec + aud / 512;
    if (++sSdRec >= sSdRecs) { sSdRec = 0; sSdSec = sSdFirst; }   /* loop */
    sSdAwr += aud;
    sSdPendSeq = seq; sSdPendAwr = sSdAwr;
    sdNextPart();
}
static void sdStop(void) {
    sSdStopReq = false;
    if (!sSd) return;
    sdIdle(); sSdBusy = false;
    sSd = false;
    f_close(&sSdFil);
    sForceIdle = true;
}

/* the waiting screen's list: *.n64s in the card's root */
static void sdScan(void) {
    sSdCard = debug_init_sdfs("sd:/", -1);
    if (!sSdCard) return;
    DIR dir; FILINFO fi;
    if (f_opendir(&dir, "/") != FR_OK) return;
    while (sSdN < SD_FILES && f_readdir(&dir, &fi) == FR_OK && fi.fname[0]) {
        const size_t l = strlen(fi.fname);
        if ((fi.fattrib & AM_DIR) || l < 6 || l >= sizeof sSdName[0] || strcasecmp(fi.fname + l - 5, ".n64s")) continue;
        strcpy(sSdName[sSdN++], fi.fname);
    }
    f_closedir(&dir);
    qsort(sSdName, sSdN, sizeof sSdName[0], (int (*)(const void *, const void *))strcasecmp);   /* by name */
}
static void waitScreen(const char *msg);

/* open file i and start feeding; false (and a message) if it can't play */
static bool sdOpen(int i) {
    char path[80];
    snprintf(path, sizeof path, "/%s", sSdName[i]);
    waitScreen("SD: opening ...");
    uint8_t h[512] __attribute__((aligned(8)));
    UINT got;
    if (f_open(&sSdFil, path, FA_READ) != FR_OK) { waitScreen("SD: can't open the file"); return false; }
    if (f_read(&sSdFil, h, 512, &got) != FR_OK || got != 512 || memcmp(h, "N64STRM1", 8)) {
        f_close(&sSdFil); waitScreen("SD: not an sdrec.py file"); return false;
    }
    uint32_t w[11]; memcpy(w, h + 8, sizeof w);   /* big-endian, as the N64 */
    const uint32_t ver = w[0], mode = w[1], ahead = w[2], recs = w[3], idxSec = w[4], idxN = w[5], first = w[6];
    if (ver != 1 || !recs || idxN * 512 < recs * 8 || recs * 8 > 0x13FE0000UL - SD_INDEX) {
        f_close(&sSdFil); waitScreen("SD: bad header"); return false;
    }
    /* the clusters -> runs of card sectors (seeking to each cluster's last byte puts that cluster in fil.clust) */
    FATFS *fs = sSdFil.obj.fs;
    const uint32_t bcs = (uint32_t)fs->csize * 512;
    const uint64_t size = f_size(&sSdFil);
    sSdNExt = 0;
    for (uint64_t pos = 0; pos < size; pos += bcs) {
        const uint64_t to = pos + bcs < size ? pos + bcs : size;
        if (f_lseek(&sSdFil, to) != FR_OK || sSdFil.clust < 2) { f_close(&sSdFil); waitScreen("SD: cluster map failed"); return false; }
        const uint32_t lba = (uint32_t)(fs->database + (LBA_t)fs->csize * (sSdFil.clust - 2)), fsec = (uint32_t)(pos / 512);
        if (sSdNExt && sSdExt[sSdNExt - 1].lba + sSdExt[sSdNExt - 1].n == lba) sSdExt[sSdNExt - 1].n += fs->csize;
        else if (sSdNExt < SD_EXT_MAX) { sSdExt[sSdNExt].fsec = fsec; sSdExt[sSdNExt].lba = lba; sSdExt[sSdNExt++].n = fs->csize; }
        else { f_close(&sSdFil); waitScreen("SD: file too fragmented"); return false; }
    }
    sSdExtCur = 0;
    if (sdReadSync(idxSec, idxN, SD_INDEX)) { f_close(&sSdFil); waitScreen("SD: index read failed"); return false; }
    LOG("SD play %s: %lu records, mode 0x%lx, %d runs\n", sSdName[i], (unsigned long)recs, (unsigned long)mode, sSdNExt);
    sSdRecs = recs; sSdFirst = first; sSdRec = 0; sSdSec = first;
    sSdLoaded = 0; sSdAwr = 0; sSdPendSeq = 0; sSdErr = 0; sSdBusy = false; sSdQn = sSdQi = 0;
    sSdHdr[0] = MAGIC; sSdHdr[1] = 0; sSdHdr[2] = mode; sSdHdr[3] = ahead; sSdHdr[4] = 0;
    sApplied = 0; sWantKey = 3; sAudOn = false;
    sSdT0 = get_ticks();
    sSd = true;
    return true;
}

/* controller keys (N64 order: A B Z Start Up Down Left Right in the high byte): the SD list on the waiting screen,
 * Start = play / stop */
static void sdKeys(uint16_t keys, uint16_t prev) {
    const uint16_t down = keys & ~prev;
    if (keys == 0xFFFF) return;   /* no controller */
    if (sSd) { if (down & 0x1000) sSdStopReq = true; return; }   /* stopped by the main loop between frames */
    if (!sWaiting || !sSdN) return;   /* only on the waiting screen */
    if (io_read(HDR + 0x34) == 0x4A4F5942UL) return;   /* 'JOYB': joybridge.py has the controller (for an emulator) */
    if (down & 0x0800) { sSdSel = (sSdSel + sSdN - 1) % sSdN; waitScreen(sWaitMsg); }
    if (down & 0x0400) { sSdSel = (sSdSel + 1) % sSdN; waitScreen(sWaitMsg); }
    if (down & 0x1000) sdOpen(sSdSel);
}

/* Pixels copied unchanged: copy mode for 16-bit; the RDP's copy mode can't do 32-bit, so 1-cycle mode there with the
 * texture straight through the combiner, point sampling and no dither (exact 8-bit channels) */
static void rawCopyMode(void) {
    if (sMode & 16) {
        rdpq_set_mode_standard();
        rdpq_mode_combiner(RDPQ_COMBINER_TEX);
        rdpq_mode_dithering(DITHER_NONE_NONE);
        rdpq_mode_filter(FILTER_POINT);
    } else {
        rdpq_set_mode_copy(false);
    }
}
#define FMT() ((sMode & 16) ? FMT_RGBA32 : FMT_RGBA16)

/* Queue the RDP commands that place `count` tiles (indices idx, packed texels tileData) into dst; ends with a fence,
 * so a syncpoint created right after means: the RDP is done with this payload */
static void placeTiles(surface_t *dst, const uint16_t *idx, const uint8_t *tileData, uint32_t count) {
    const int cols = dst->width / TILE_W;
    const uint32_t per = 4096 / TILE_BYTES;   /* tiles per TMEM load: 16 (16-bit) or 8 (32-bit) */
    rdpq_attach(dst, NULL);
    rawCopyMode();
    for (uint32_t i0 = 0; i0 < count; i0 += per) {
        const uint32_t n = count - i0 < per ? count - i0 : per;
        /* each group of tiles is its own 16 x 8n texture (texture coordinates stop at 1023) */
        surface_t tiles = surface_make_linear((void *)(tileData + i0 * TILE_BYTES), FMT(), TILE_W, TILE_H * n);
        rdpq_tex_upload(TILE0, &tiles, NULL);
        for (uint32_t i = i0; i < i0 + n; i++) {
            const int x = (idx[i] % cols) * TILE_W, y = (idx[i] / cols) * TILE_H;
            rdpq_texture_rectangle(TILE0, x, y, x + TILE_W, y + TILE_H, 0, (i - i0) * TILE_H);
        }
    }
    rdpq_detach();
    rdpq_fence();
}

/* Apply tiles slot `slot` to the master; false if it is a delta and a keyframe is needed first.
 * The RDP places the tiles (copy mode): the packed tiles are one 16 x 8n texture, loaded 16 tiles (4 KB, all of
 * TMEM) at a time, one rectangle per tile. The CPU copy took 6.4 ms a frame at 23 % of the tiles. */
static bool applyTiles(uint32_t slot, int w, int h) {
    const uint32_t count = io_read(slot), flags = io_read(slot + 4);
    if (count > MAX_TILES) return false;
    if (sWantKey && !(flags & 1)) return false;
    const int field = (sMode & 8) ? (flags >> 1) & 1 : 0;
    const int b = sPayNext; sPayNext ^= 1;
    if (sPayBusy[b]) { rspq_syncpoint_wait(sPaySync[b]); sPayBusy[b] = false; }
    uint8_t *pay = sPay[b];
    const uint32_t idxBytes = (count * 2 + 7) & ~7u;
    const uint32_t wireTile = (sMode & 32) ? TILE_W * TILE_H * 3 : TILE_BYTES;
    const uint32_t len = 8 + idxBytes + count * wireTile;
    data_cache_hit_writeback_invalidate(pay, len);
    piFast(), dma_read(pay, slot, len);
    if (count) {
        const uint16_t *idx = (const uint16_t *)(pay + 8);
        uint8_t *tileData = pay + 8 + idxBytes;
        if (sMode & 32) {   /* the RDP can't read 24-bit texels: the RSP expands them (rsp_expand.S; the CPU took
                             * ~6 ms on cache misses), queued ahead of the RDP commands below */
            rspq_write(sExpOvl, sExpCmd, 0, PhysicalAddr(tileData), PhysicalAddr(sExp[b]), count * TILE_W * TILE_H);   /* 4 words = the 16-byte command (word 0 carries the id) */
            tileData = (uint8_t *)sExp[b];
        }
        surface_t master = surface_make_linear(sMaster[field], FMT(), w, h);
        placeTiles(&master, idx, tileData, count);
        sPaySync[b] = rspq_syncpoint_new(); sPayBusy[b] = true;
    }
    if (flags & 1) sWantKey &= (sMode & 8) ? ~(1u << field) : 0;
    return true;
}

/* Tiles: DIRECT display. One framebuffer, shown all the time (libdragon's VI handler keeps pointing the VI at it);
 * the changed tiles go straight into it, one frame per vblank, starting PLACE_LEAD half-lines before vblank so the
 * drawing stays ahead of the beam (tiles go top to bottom). No full-screen copy (the 32-bit copy kept the RDP ~100 %
 * busy: 55 fps). 16-bit and 24-bit-wire tiles are drawn by the RSP (rsp_expand.S Blit16/Blit24: one strided DMA
 * per tile, ~4 / ~11 us a tile); the RDP needs ~19 us per 16x8 rectangle, slower than the beam on busy frames, and
 * draws only 32-bit-wire tiles (progressive). 480i: a field's tiles go on every other line, each field drawn just
 * before the VI scans its lines.
 * Pipeline per payload buffer: async PI DMA (no cart reads meanwhile) -> drawn at the next placement zone. */
static surface_t *sFb;
static bool sRspBlit;   /* direct mode drawn by the RSP (16-bit tiles, 24-bit wire; also 480i) instead of the RDP */
#define NPB 4   /* payload buffers: 0/1 = sPay, 2 = carved out of sMaster (direct mode never uses the masters), 3 =
                 * sPayD (DCT payloads only: sNpb = 4 with --dct, else 3). In 480i the RSP can hold 2 (drawing one
                 * field, the next queued) while one waits for its zone: with 3 the next DMA waited on the RSP and L
                 * fields missed their zone */
static int sNpb = 3;
static uint8_t *sPayD;   /* PAY_BYTES(176): the largest DCT payload (L); NULL without the Pak */
enum { P_DMA, P_READY };
static struct { int st; uint32_t count; int field; int prof; uint32_t tag, seq, off, ncopy, hold; uint64_t tReady; } sP[NPB];
/* prof: DCT profile; off: payload bytes before the index list (8, or 16 + 8 per copy); ncopy: tile copies */
static uint32_t sCpy[NPB][2 * MAX_TILES] __attribute__((aligned(16)));   /* RSP CopyCmd: (src, dst) per copy */
static uint32_t sSlackSeq, sSlackUs;   /* the last frame placed and its slack (written to header +0x24/+0x28) */
/* End-to-end latency test: the ROM fires event n twice a second ("EV n" in the USB log, like a JOY line); the Mac
 * paints a box into its next frame and tags it (slot flags bits 8-31 = n); the time from the event to that frame's
 * placement is measured here (the box is top-left: the beam shows it right after the vblank). */
static uint32_t sEvN, sEvPending, sE2EN;
static uint64_t sEvT, sE2ESum, sE2EMin = ~0ULL, sE2EMax;
static uint8_t *sPayP[NPB];
static uint32_t sDst[NPB][MAX_TILES] __attribute__((aligned(16)));   /* RSP blit: framebuffer address per tile */
static rspq_syncpoint_t sPlSync[NPB];   /* the RSP / RDP is done with buffer i */
static bool sPlBusy[NPB];
static volatile uint32_t sFieldBase;   /* 480i split fields (fieldVi): physical address of field 0's half, 0 = off */
#define FIELD_BYTES (640 * 240 * 4)
static int sPHead, sPCount;
/* --dct L|M|S (mode bits 8/9/10): fixed-length DCT tiles (dct.py has the format). When a frame's DMA is done the RSP
 * decodes its tiles (rsp_dct.S, tile code from gen_dct.py) into sDec: Y 8 x 16 bytes, then 8 rows of U and V
 * (planar, PERM lane order), which the RSP YUV blit takes with a0 bits 20 + 21. rspq runs the two in order. */
static uint8_t *sDec[NPB];   /* MAX_TILES * 256 each; NULL without the Pak */
/* Half-resolution tiles (480i --dct, index bit 15, after the full tiles): one DCT tile for a 32 x 16 area (2 x 2
 * tiles, top-left tile index). DctBlitCmd decodes them into a 320 x 120 half-size picture of the field (pitch
 * HALF_PITCH), then the RDP draws each run of them 2x (point sampling) into the field. One per payload buffer. */
#define HALF_PITCH (320 * 4)
static uint8_t *sHalf[NPB];   /* 320 x 120 RGBA8888 each; NULL without the Pak */
static uint32_t sHalfN;       /* half tiles placed (log) */
static uint32_t sBadIdx;      /* tile indices out of range (logged once) */
/* their RSP destination list: its own array, as DctBlitCmd DMAs the list in (8-byte aligned RDRAM address; a tail
 * of sDst starting at an odd tile count was not, and the RSP wrote tiles to wrong addresses) */
static uint32_t sDstH[NPB][MAX_TILES / 4] __attribute__((aligned(16)));

static bool sNeedDec[NPB];   /* frame b's tiles are in, not decoded yet */
/* 480i split fields + DCT: decode and blit in one RSP command (DctBlitCmd), the decoded tiles never leave DMEM. A
 * field is drawn one field early, during the other field's scan, into its own half (it can't race the beam). */
static inline bool dctFused(void) { return (sMode & 256) && (sMode & 8) && sFieldBase; }
/* Queued when frame b is next to be placed: right after the previous frame's blit (at its vblank) or, if that was
 * already placed, when b's DMA is done. Queued as soon as the DMA was done, a decode sat in the RSP queue ahead of
 * the next vblank's blit, which then started late and the beam overtook it (torn bands on busy frames). */
static void dctDecode(int b) {
    sNeedDec[b] = false;
    const uint32_t count = sP[b].count, idxBytes = (count * 2 + 7) & ~7u;
    rspq_write(sDctOvl, 0, sP[b].prof, PhysicalAddr(sPayP[b] + sP[b].off + idxBytes), PhysicalAddr(sDec[b]), count);
    rspq_flush();
}

#include "dct_test.h"
/* Boot self-test of rsp_dct: gen_dct.py's vectors, decoded tiles compared byte for byte. Profiles 0 M, 1 S, 2 L. */
static const uint8_t *const kDctIn[3] = { kDctInM, kDctInS, kDctInL }, *const kDctOut[3] = { kDctOutM, kDctOutS, kDctOutL };
static const char kDctName[3] = { 'M', 'S', 'L' };
static int sDctBad[3] = { -1, -1, -1 };   /* self-test result, also on the FPS log line */
static void dctSelfTest(int P) {
    const uint32_t inBytes = DCT_TEST_N * kDctBytes[P];
    memcpy(sPay[0], kDctIn[P], inBytes); data_cache_hit_writeback(sPay[0], inBytes);
    uint8_t *out = sDec[0];
    memset(out, 0xAA, DCT_TEST_N * 256); data_cache_hit_writeback_invalidate(out, DCT_TEST_N * 256);
    const uint64_t t0 = get_ticks();
    rspq_write(sDctOvl, 0, P, PhysicalAddr(sPay[0]), PhysicalAddr(out), DCT_TEST_N);
    rspq_wait();
    const unsigned long us = (unsigned long)TICKS_TO_US(get_ticks() - t0);
    data_cache_hit_invalidate(out, DCT_TEST_N * 256);
    int bad = 0;
    for (int i = 0; i < DCT_TEST_N * 256; i++)
        if (out[i] != kDctOut[P][i]) { if (!bad) LOG("DCT%c first bad byte %d: %02x want %02x\n", kDctName[P], i, out[i], kDctOut[P][i]); bad++; }
    sDctBad[P] = bad;
    LOG("DCT%c test: %d bad bytes of %d, %lu us for %d tiles\n", kDctName[P], bad, DCT_TEST_N * 256, us, DCT_TEST_N);
}

/* Boot benchmark: RSP time for a full frame (MAX_TILES) of DCT decode, and of the YUV blit of the result. Shown on
 * every FPS log line. */
static unsigned long sBenchDct[3], sBenchBlit, sBenchBlitI;
static unsigned long sBenchFused[3];   /* DctBlitCmd (decode + blit) per profile */
static unsigned long sBenchCopy;   /* CopyCmd, 1200 tiles */
static int sCopyBad = -1;   /* CopyCmd self-test (odd + even x): pixels wrong */
static unsigned long sBenchFV[8];     /* DctBlitCmd M with bench switches 0..7 (bit 0 no DCT, 1 no YUV, 2 no DMA out) */
static int sFusedBad[3] = { -1, -1, -1 };   /* DctBlitCmd vs DctCmd + planar BlitYuv: bytes that differ */
static void fusedSelfTest(int P) {
    const uint32_t inBytes = DCT_TEST_N * kDctBytes[P];
    memcpy(sPay[0], kDctIn[P], inBytes); data_cache_hit_writeback(sPay[0], inBytes);
    uint8_t *a = (uint8_t *)sExp[0], *bb = a + DCT_TEST_N * 512;
    uint32_t *lst = sExp[1];
    memset(a, 0x55, DCT_TEST_N * 1024); data_cache_hit_writeback_invalidate(a, DCT_TEST_N * 1024);
    for (int i = 0; i < DCT_TEST_N; i++) { lst[i] = PhysicalAddr(a) + i * 512; lst[16 + i] = PhysicalAddr(bb) + i * 512; }
    data_cache_hit_writeback(lst, 128);
    rspq_write(sDctOvl, 0, P, PhysicalAddr(sPay[0]), PhysicalAddr(sDec[0]), DCT_TEST_N);
    rspq_write(sExpOvl, 4, 64 | (3u << 20), PhysicalAddr(sDec[0]), PhysicalAddr(lst), DCT_TEST_N);
    rspq_write(sDctOvl, 1, 64 | ((uint32_t)P << 16), PhysicalAddr(sPay[0]), PhysicalAddr(lst + 16), DCT_TEST_N);
    rspq_wait();
    data_cache_hit_invalidate(a, DCT_TEST_N * 1024);
    int bad = 0;
    for (int i = 0; i < DCT_TEST_N * 512; i++)
        if (a[i] != bb[i]) { if (!bad) LOG("fused%c first bad byte %d: %02x want %02x\n", kDctName[P], i, bb[i], a[i]); bad++; }
    sFusedBad[P] = bad;
    LOG("fused%c test: %d bad bytes of %d\n", kDctName[P], bad, DCT_TEST_N * 512);
}
static void dctBench(void) {
    for (int P = 0; P < 3; P++) {
        const uint32_t tb = kDctBytes[P], inBytes = DCT_TEST_N * tb;
        for (uint32_t i = 0; i < MAX_TILES; i += DCT_TEST_N)
            memcpy(sPay[0] + i * tb, kDctIn[P], inBytes);
        data_cache_hit_writeback(sPay[0], MAX_TILES * tb);
        const uint64_t t0 = get_ticks();
        rspq_write(sDctOvl, 0, P, PhysicalAddr(sPay[0]), PhysicalAddr(sDec[0]), MAX_TILES);
        rspq_wait();
        sBenchDct[P] = (unsigned long)TICKS_TO_US(get_ticks() - t0);
    }
    uint32_t *lst = sExp[1];
    for (uint32_t i = 0; i < MAX_TILES; i++) lst[i] = PhysicalAddr(sExp[0]) + i * 512;
    data_cache_hit_writeback(lst, MAX_TILES * 4);
    const uint64_t t0 = get_ticks();
    rspq_write(sExpOvl, 4, 64 | (3u << 20), PhysicalAddr(sDec[0]), PhysicalAddr(lst), MAX_TILES);
    rspq_wait();
    sBenchBlit = (unsigned long)TICKS_TO_US(get_ticks() - t0);
    /* 480i layout: pitch 5120 (every other line of 640 x 32-bit), too long for one strided DMA: 8 row DMAs a tile */
    for (uint32_t i = 0; i < MAX_TILES; i++) lst[i] = PhysicalAddr(sExp[0]) + (i % 40) * 64;
    data_cache_hit_writeback(lst, MAX_TILES * 4);
    const uint64_t t2 = get_ticks();
    rspq_write(sExpOvl, 4, 5120 | (3u << 20), PhysicalAddr(sDec[0]), PhysicalAddr(lst), MAX_TILES);
    rspq_wait();
    sBenchBlitI = (unsigned long)TICKS_TO_US(get_ticks() - t2);
    for (uint32_t i = 0; i < MAX_TILES; i++) lst[i] = PhysicalAddr(sExp[0]) + i * 512;
    data_cache_hit_writeback(lst, MAX_TILES * 4);
    for (int P = 0; P < 3; P++) {
        const uint32_t tb = kDctBytes[P];
        for (uint32_t i = 0; i < MAX_TILES; i += DCT_TEST_N)
            memcpy(sPay[0] + i * tb, kDctIn[P], DCT_TEST_N * tb);
        data_cache_hit_writeback(sPay[0], MAX_TILES * tb);
        const uint64_t t1 = get_ticks();
        rspq_write(sDctOvl, 1, 64 | ((uint32_t)P << 16), PhysicalAddr(sPay[0]), PhysicalAddr(lst), MAX_TILES);
        rspq_wait();
        sBenchFused[P] = (unsigned long)TICKS_TO_US(get_ticks() - t1);
        if (P) continue;
        for (int v = 0; v < 8; v++) {
            const uint64_t t2 = get_ticks();
            rspq_write(sDctOvl, 1, 64 | ((uint32_t)v << 20), PhysicalAddr(sPay[0]), PhysicalAddr(lst), MAX_TILES);
            rspq_wait();
            sBenchFV[v] = (unsigned long)TICKS_TO_US(get_ticks() - t2);
        }
    }
    {   /* CopyCmd: 1200 tile copies at the 480i field pitch (2560), sExp[1] -> sExp[0] */
        uint32_t *L = sCpy[0];
        for (uint32_t i = 0; i < MAX_TILES; i++) {
            const uint32_t off = (i / 40) * 8 * 2560 + (i % 40) * 64;
            L[2 * i] = PhysicalAddr(sExp[1]) + off; L[2 * i + 1] = PhysicalAddr(sExp[0]) + off;
        }
        data_cache_hit_writeback(L, MAX_TILES * 8);
        const uint64_t t3 = get_ticks();
        rspq_write(sExpOvl, 5, 2560, PhysicalAddr(L), 0, MAX_TILES);
        rspq_wait();
        sBenchCopy = (unsigned long)TICKS_TO_US(get_ticks() - t3);
        /* self-test: tile rows 1-2, odd tiles shifted (+3, +1), even ones (-2, -1), from a pattern in sExp[1] */
        uint32_t *src = sExp[1], *dst = sExp[0];
        for (uint32_t i = 0; i < 640 * 240; i++) src[i] = i * 2654435761u;
        memset(dst, 0, 640 * 240 * 4);
        expInval();
        for (uint32_t k = 0; k < 80; k++) {
            const uint32_t t = 40 + k, x = (t % 40) * 16, y = (t / 40) * 8;
            const int dx = (k & 1) ? 3 : -2, dy = (k & 1) ? 1 : -1;
            L[2 * k] = PhysicalAddr(src) + ((y + dy) * 640 + x + dx) * 4; L[2 * k + 1] = PhysicalAddr(dst) + (y * 640 + x) * 4;
        }
        data_cache_hit_writeback(L, 80 * 8);
        rspq_write(sExpOvl, 5, 2560, PhysicalAddr(L), 0, 80);
        rspq_wait();
        data_cache_hit_invalidate(dst, 640 * 240 * 4);
        int bad = 0;
        for (uint32_t k = 0; k < 80; k++) {
            const uint32_t t = 40 + k, x0 = (t % 40) * 16, y0 = (t / 40) * 8;
            const int dx = (k & 1) ? 3 : -2, dy = (k & 1) ? 1 : -1;
            for (uint32_t y = y0; y < y0 + 8; y++)
                for (uint32_t x = x0; x < x0 + 16; x++)
                    if (dst[y * 640 + x] != src[(y + dy) * 640 + x + dx]) bad++;
        }
        sCopyBad = bad;
    }
    expInval();
}

static int sMaxPend = NPB;   /* frames waiting for their vblank: header +0x0C from the Mac (--ahead), 1..NPB */
static bool sCatchUp;        /* header +0x0C bit 8 (Mac phase-locked): a frame that missed its zone is placed
                              * together with the next one (one late frame costs one frame, not a chain of them) */
static uint32_t sVblPlaced;   /* for the log: vblanks that placed a frame */
/* Film (frame flags bits 5-7 = hold - 1): a picture stays up `hold` vblanks (24 fps: 3, 2, 3, 2 ...), so the next one
 * has that long to come over USB + the cart bus. The next placement waits for its zone on the cadence (a late frame
 * shortens its own hold: the cadence and the audio stay put). Holds of 1 = every vblank, as before. */
static uint32_t sZoneN, sNextZone, sHoldZones, sLastHold = 1;
#define PLACE_LEAD 60   /* half-lines (~1.9 ms) before vblank */
#define FIELD_FLIP 1    /* 480i field mapping, checked by eye (0 ghosts: each field shown one field late) */
#define FIELD_SWAP 0    /* 480i split fields: which half the VI shows per field bit; 0 checked by eye 2026-12-08 (1 = combed text) */
#define VI_CURRENT (*(volatile uint32_t *)0xA4400010)
#define VI_V_VIDEO (*(volatile uint32_t *)0xA4400028)

/* A frame's tiles come over in 16 KB pieces (~1 ms each at 16.4 MB/s), not one transfer: a big frame kept the PI
 * busy up to ~17 ms, and the controller line to the Mac (over the PI too) waited behind it. One frame at a time. */
#define DMA_CHUNK 16384
static int sDmaB = -1;
static uint32_t sDmaSrc, sDmaOff, sDmaLen;
static uint64_t sDmaT0;   /* for the log: payload DMA time per frame (cart -> RDRAM), bytes */
static uint32_t sDmaN, sDmaUsMax; static uint64_t sDmaUsSum, sDmaBytes;
static uint32_t sZoneNotReady, sZoneParity, sZoneEmpty, sBufWait;   /* for the log: zones that placed nothing, why */
static uint8_t *sDmaDst;
static void dmaPump(void) {
    if (sDmaB < 0 || piBusy()) return;
    if (sDmaOff >= sDmaLen) { if ((sMode & 256) && !dctFused()) { sNeedDec[sDmaB] = true; if (sDmaB == sPHead) dctDecode(sDmaB); } sP[sDmaB].st = P_READY; sP[sDmaB].tReady = get_ticks();
        { const uint32_t us = (uint32_t)TICKS_TO_US(sP[sDmaB].tReady - sDmaT0); sDmaN++; sDmaUsSum += us; sDmaBytes += sDmaLen; if (us > sDmaUsMax) sDmaUsMax = us; }
        sDmaB = -1; return; }
    const uint32_t n = sDmaLen - sDmaOff > DMA_CHUNK ? DMA_CHUNK : sDmaLen - sDmaOff;
    piFast(), dma_read_async(sDmaDst + sDmaOff, sDmaSrc + sDmaOff, n);
    sDmaOff += n;
}

static void directReset(void) {
    dma_wait();
    sDmaB = -1;
    sPCount = 0; sPHead = 0; sFb = NULL;
    for (int i = 0; i < NPB; i++) { sPlBusy[i] = false; sNeedDec[i] = false; }
}

static void directSetup(void) {
    sPayP[0] = sPay[0]; sPayP[1] = sPay[1];
    sPayP[2] = sMaster[0];   /* allocBuffers sizes it for the largest payload too */
    sPayP[3] = sPayD;
}

/* Start the async DMA of tiles frame `fseq`; 1 = started, 0 = no free buffer yet (retry), -1 = a delta while a
 * keyframe is needed. Only call with the PI idle. ACKs the frame before the DMA starts (the Mac stays <= 3 ahead,
 * so it never writes this slot until a later ACK, which comes after this DMA). */
static int directStart(uint32_t fseq) {
    if (sPCount >= sMaxPend || sDmaB >= 0) return 0;
    const int b = (sPHead + sPCount) % sNpb;
    if (sPlBusy[b]) { if (!rspq_syncpoint_check(sPlSync[b])) { static uint32_t lastSeq; if (fseq != lastSeq) { sBufWait++; lastSeq = fseq; } return 0; } sPlBusy[b] = false; }
    const uint32_t slot = SLOT0 + (fseq % SLOTS) * SLOT_STEP;
    const uint32_t count = io_read(slot), flags = io_read(slot + 4);
    if (count > MAX_TILES || (sWantKey && !(flags & 1))) return -1;
    const int field = (sMode & 8) ? (flags >> 1) & 1 : 0;
    if (flags & 1) sWantKey &= (sMode & 8) ? ~(1u << field) : 0;
    ioW(ACK, fseq);
    sP[b].count = count; sP[b].field = field; sP[b].tag = flags >> 8; sP[b].seq = fseq; sP[b].hold = ((flags >> 5) & 7) + 1;
    /* flags bit 4: tile copies (480i --dct): u32 count, u32 0, then 8 bytes each, before the index list */
    const uint32_t ncopy = ((flags & 16) && dctFused()) ? io_read(slot + 8) : 0;
    if (ncopy > MAX_TILES) return -1;
    sP[b].ncopy = ncopy; sP[b].off = (flags & 16) ? 16 + ncopy * 8 : 8;
    /* a frame / field over its profile's budget comes as a cheaper one (flags bits 2-3: 1 = S, 2 = M) */
    sP[b].prof = !(sMode & 256) ? 0 : ((flags >> 2) & 3) == 1 ? 1 : ((flags >> 2) & 3) == 2 ? 0 : DCT_PROF();
    sPCount++;
    if (!count && !ncopy) { sP[b].st = P_READY; sP[b].tReady = get_ticks(); return 1; }   /* nothing changed: still takes its vblank (480i: field order) */
    const uint32_t idxBytes = (count * 2 + 7) & ~7u;
    const uint32_t wireTile = (sMode & 256) ? kDctBytes[sP[b].prof] : WIRE_TILE();
    /* cache op on the header + indices only: the CPU never touches the tile data (RSP / RDP only), and a 100 KB
     * cache op took long enough to miss vblanks */
    data_cache_hit_writeback_invalidate(sPayP[b], sP[b].off + idxBytes);
    sP[b].st = P_DMA;
    sDmaB = b; sDmaDst = sPayP[b]; sDmaSrc = slot; sDmaOff = 0; sDmaLen = sP[b].off + idxBytes + count * wireTile; sDmaT0 = get_ticks();
    dmaPump();
    return 1;
}

/* Draw buffer b's half tiles (top-left tile indices | 0x8000, ascending) 2x into the field: one blit per run of
 * neighbours on a row. The RDP runs behind the RSP's decode in the queue (same rspq), so the half picture is in. */
static void halfDraw(int b, const uint16_t *h, uint32_t n, int field) {
    const uint32_t cols = sFb->width / TILE_W;
    surface_t dst = surface_make_linear((uint8_t *)sFb->buffer + field * FIELD_BYTES, FMT_RGBA32, sFb->width, 240);
    surface_t src = surface_make_linear(sHalf[b], FMT_RGBA32, 320, 120);
    rdpq_attach(&dst, NULL);
    rdpq_set_mode_standard();
    rdpq_mode_filter(FILTER_BILINEAR);   /* soft, like motion blur (point sampling made 2 x 2 blocks) */
    rdpq_mode_dithering(DITHER_NONE_NONE);
    for (uint32_t i = 0; i < n;) {
        const uint32_t u = h[i] & 0x7FFF, ty = u / cols, tx = u % cols;
        uint32_t j = i + 1;
        while (j < n && (uint32_t)(h[j] & 0x7FFF) == u + 2 * (j - i) && tx + 2 * (j - i) < cols) j++;
        const uint32_t sx = tx / 2 * TILE_W, sy = ty / 2 * TILE_H, sw = (j - i) * TILE_W;
        if ((tx | ty) & 1 || sx + sw > 320 || sy + TILE_H > 120) {   /* not a 2 x 2 group's top-left: skip it */
            LOG("half tile %lu: bad position\n", (unsigned long)u);
        } else {
            surface_t sub = surface_make_sub(&src, sx, sy, sw, TILE_H);
            rdpq_tex_blit(&sub, tx * TILE_W, ty * TILE_H, &(rdpq_blitparms_t){ .scale_x = 2.0f, .scale_y = 2.0f, .filtering = true });
        }
        i = j;
    }
    rdpq_detach();
}

/* Advance the pipeline; `zone` = the beam just entered the placement zone */
static void directAdvance(bool zone) {
    dmaPump();   /* next piece, or the frame is complete */
    if (!zone) return;
    if (sLastHold > 1 && (int32_t)(sNextZone - sZoneN) > 0 && (int32_t)(sNextZone - sZoneN) <= 8) { sHoldZones++; return; }   /* film hold */
    if (!sPCount) { sZoneEmpty++; return; }
    /* ONE frame per vblank: a later ready frame waits for the next one, so the spare buffers work as a jitter
     * buffer (placing two at once left the following vblank with nothing: 55-58 shown) */
    const int b = sPHead;
    if (sP[b].st != P_READY) { sZoneNotReady++; return; }
    if (sMode & 8) {
        /* 480i: draw a field just before the VI scans its lines. libdragon picks the lines from the field bit
         * (VI_CURRENT bit 0, the new field's from line 0); before vblank the bit is still the current field's,
         * after the wrap (line < start) already the next one's. */
        const uint32_t cur = VI_CURRENT, ln = cur & 0x3FF, bit = cur & 1;
        const uint32_t nextBit = (ln < ((VI_V_VIDEO >> 16) & 0x3FF)) ? bit : !bit;
        if (sP[b].field != ((nextBit ? 0 : 1) ^ FIELD_FLIP ^ (dctFused() ? 1 : 0) ^ (sFieldBase ? FIELD_SWAP : 0))) { sZoneParity++; return; }   /* wrong field: wait one vblank
                                                                                                * (fused: drawn a field early) */
    }
    const uint32_t count = sP[b].count, idxBytes = (count * 2 + 7) & ~7u;
    const uint16_t *idx = (const uint16_t *)(sPayP[b] + sP[b].off);
    if (sNeedDec[b]) dctDecode(b);
    const uint32_t ncopy = sP[b].ncopy;
    if (ncopy && dctFused()) {   /* tile copies (pans) first, from this field's last picture: the Mac orders them so
                                  * none reads what an earlier one wrote; the DCT tiles go on top */
        const uint32_t pitch = sFb->stride, cols = sFb->width / TILE_W;
        const uint32_t fb = PhysicalAddr(sFb->buffer) + sP[b].field * FIELD_BYTES;
        const uint8_t *e = sPayP[b] + 16;
        uint32_t *L = sCpy[b];
        for (uint32_t i = 0; i < ncopy; i++, e += 8) {   /* u16 tile, s16 dx (even), s16 dy, u16 0 */
            const uint32_t t = (e[0] << 8) | e[1];
            const int32_t dx = (int16_t)((e[2] << 8) | e[3]), dy = (int16_t)((e[4] << 8) | e[5]);
            const uint32_t dst = fb + (t / cols) * TILE_H * pitch + (t % cols) * TILE_W * 4;
            L[2 * i] = dst + dy * (int32_t)pitch + dx * 4; L[2 * i + 1] = dst;
        }
        data_cache_hit_writeback(L, ncopy * 8);
        rspq_write(sExpOvl, 5, pitch, PhysicalAddr(L), 0, ncopy);
    }
    if (count && sRspBlit) {   /* the RSP DMAs each tile into the framebuffer (24-bit: expanding it first) */
        const bool il = sMode & 8;   /* 480i: a field's tiles go on every other line */
        const bool split = il && sFieldBase;   /* 480i split fields (fieldVi): one field = one half */
        const uint32_t pitch = sFb->stride * (il && !split ? 2 : 1), cols = sFb->width / TILE_W;
        const uint32_t fb = PhysicalAddr(sFb->buffer) + (split ? sP[b].field * FIELD_BYTES : il ? sP[b].field * sFb->stride : 0);
        uint32_t nh = 0;   /* half tiles (fused only): the last nh of the list */
        for (uint32_t i = 0; i < count; i++) {   /* the RSP has no multiply / divide */
            const uint32_t t = idx[i];
            if ((t & 0x8000) && dctFused()) {   /* into the half-size picture: tile (x, y) even -> (x / 2, y / 2) */
                uint32_t u = t & 0x7FFF;
                if (u >= cols * (240 / TILE_H) || ((u % cols) | (u / cols)) & 1) { if (!sBadIdx++) LOG("half tile index %lu bad\n", (unsigned long)u); u = 0; }
                if (nh < MAX_TILES / 4) sDstH[b][nh++] = PhysicalAddr(sHalf[b]) + (u / cols / 2) * TILE_H * HALF_PITCH + (u % cols / 2) * TILE_W * 4;
            } else if (t < cols * (240 / TILE_H)) {
                sDst[b][i] = fb + (t / cols) * TILE_H * pitch + (t % cols) * TILE_W * BPP();
            } else {   /* a bad index: into a spare buffer (the second master: unused while drawing directly), never
                        * past the framebuffer */
                if (!sBadIdx++) LOG("tile index %lu out of range\n", (unsigned long)t);
                sDst[b][i] = PhysicalAddr(sMaster[sMaster[1] ? 1 : 0]);
            }
        }
        data_cache_hit_writeback(sDst[b], count * 4);
        if (nh) data_cache_hit_writeback(sDstH[b], nh * 4);
        if (dctFused()) {
            const uint32_t nf = count - nh, pay = PhysicalAddr(sPayP[b] + sP[b].off + idxBytes);
            if (nf) rspq_write(sDctOvl, 1, pitch | ((uint32_t)sP[b].prof << 16), pay, PhysicalAddr(sDst[b]), nf);
            if (nh) {
                rspq_write(sDctOvl, 1, HALF_PITCH | ((uint32_t)sP[b].prof << 16), pay + nf * kDctBytes[sP[b].prof], PhysicalAddr(sDstH[b]), nh);
                halfDraw(b, idx + nf, nh, sP[b].field);
                sHalfN += nh;
            }
        } else
        rspq_write(sExpOvl, (sMode & 64) ? 4 : (sMode & 32) ? 2 : 3, pitch | ((sMode & 128) ? 1u << 20 : 0) | ((sMode & 256) ? 3u << 20 : 0),
                   (sMode & 256) ? PhysicalAddr(sDec[b]) : PhysicalAddr(sPayP[b] + sP[b].off + idxBytes),
                   PhysicalAddr(sDst[b]), count);
    } else if (count) {
        placeTiles(sFb, idx, sPayP[b] + sP[b].off + idxBytes, count);
    }
    if (count || ncopy) {
        sPlSync[b] = rspq_syncpoint_new(); sPlBusy[b] = true;
        rspq_flush();   /* rspq only wakes the RSP on a flush / wait */
    }
    /* the next placement's zone: on the cadence (this frame's intended zone + hold), or from now if far off */
    /* more than a vblank late (480i: a missed field waits 2 for its parity), or far off: the cadence restarts from
     * here (else it stays behind for good and every hold after is skipped) */
    if ((int32_t)(sZoneN - sNextZone) > 1 || (int32_t)(sNextZone - sZoneN) > 8) sNextZone = sZoneN;
    sNextZone += sP[b].hold; sLastHold = sP[b].hold;
    sPHead = (sPHead + 1) % sNpb; sPCount--;
    if (sPCount && sNeedDec[sPHead]) dctDecode(sPHead);   /* the next frame's decode, behind this blit */
    sVblPlaced++;
    sSlackUs = TICKS_TO_US(get_ticks() - sP[b].tReady); sSlackSeq = sP[b].seq;
    if (sEvPending && sP[b].tag == sEvPending) {
        const uint64_t d = get_ticks() - sEvT;
        sE2ESum += d; sE2EN++; if (d < sE2EMin) sE2EMin = d; if (d > sE2EMax) sE2EMax = d;
        sEvPending = 0;
    }
}

/* 8-bit frames: palette (512 bytes) + indices, two buffers so the next DMA can't land under the RDP's blit */
static uint8_t *sIdx[2];   /* 640 * 240 + 512 each */

static void *bufAlloc(uint32_t n, uint32_t align) {
    void *p = memalign(align, n);
    if (!p) LOG("RAM: no room for %lu bytes\n", (unsigned long)n);
    assertf(p, "out of memory: %lu bytes", (unsigned long)n);
    return p;
}

static void allocBuffers(void) {
    sBigRam = is_memory_expanded();
    const uint32_t pay = PAY_BYTES(sBigRam ? TILE_BYTES_MAX : TILE_W * TILE_H * 2);
    for (int i = 0; i < 2; i++) sPay[i] = bufAlloc(pay, 16);
    if (sBigRam) {
        for (int i = 0; i < 2; i++) { sMaster[i] = bufAlloc(640 * 240 * 4, 64); sExp[i] = bufAlloc(EXP_WORDS * 4, 16); }
        sPayD = bufAlloc(PAY_BYTES(176), 16);
        for (int i = 0; i < NPB; i++) sDec[i] = bufAlloc(MAX_TILES * 256, 16);
        for (int i = 0; i < NPB; i++) { sHalf[i] = bufAlloc(HALF_PITCH * 120, 64); data_cache_hit_writeback_invalidate(sHalf[i], HALF_PITCH * 120); }
    } else {   /* 16-bit tiles are always drawn directly (RSP): the master only lends its room to payload 2 */
        sMaster[0] = bufAlloc(pay > 640 * 240 * 2 ? pay : 640 * 240 * 2, 64);
    }
    for (int i = 0; i < 2; i++) sIdx[i] = bufAlloc(640 * 240 + 512, 16);
    expInval();   /* no dirty CPU lines over what the RSP writes */
    heap_stats_t h; sys_get_heap_stats(&h);
    LOG("RAM %d MB (%s), heap free %d KB\n", get_memory_size() >> 20,
        sBigRam ? "Expansion Pak: all modes" : "no Expansion Pak: 16-bit modes only", (h.total - h.used) >> 10);
}

/* Without the Pak: 32-bit tiles, 24-bit wire, YUV and DCT have no buffers; other modes need room for their
 * framebuffers (the current display's come back when it closes) */
static bool modeFits(int mode) {
    if (sBigRam) return true;
    if ((mode & (32 | 64 | 256)) || ((mode & 4) && (mode & 16))) return false;
    const uint32_t w = (mode & 9) ? 640 : 320, h = (mode & 8) ? 480 : 240, bpp = (mode & 16) ? 4 : 2;
    const uint32_t nfb = (mode & 4) ? 1 : 3;   /* 16-bit tiles: direct, one framebuffer */
    heap_stats_t hs; sys_get_heap_stats(&hs);
    return w * h * bpp * nfb + 64 * 1024 <= (uint32_t)(hs.total - hs.used) + sFbBytes;
}

/* 480i drawn by the RSP: the 640x480 framebuffer is used as two 640x240 field buffers (field 0 = first half), not
 * line-interleaved, so a tile is one strided DMA (the interleaved pitch, 2 lines, is too long for the RSP's DMA and
 * took 8 row DMAs a tile: ~5 ms more per field). The VI reads its field 1:1 (Y scale 0x400) from the half this
 * handler points it at; it is registered before display_init, so it runs after libdragon's own VI handler (callbacks
 * are called newest first) and has the last word on VI_ORIGIN. */
static void fieldVi(void) {
    if (!sFieldBase) return;
    const bool field = VI_CURRENT & 1;
    *(volatile uint32_t *)0xA4400004 = sFieldBase + ((field ^ FIELD_SWAP) ? 0 : FIELD_BYTES);   /* same field choice as libdragon */
}

static void setMode(int mode) {
    if (mode == sMode) return;
    if (sMode >= 0) { directReset(); rspq_wait(); display_close(); }
    sWantKey = 3;
    /* direct display for tiles: the RSP draws 16-bit and 24-bit-wire tiles (progressive or 480i); 32-bit-wire
     * tiles go through the RDP (progressive only; 480i keeps the field masters) */
    const bool rspBlit = (mode & 4) && (!(mode & 16) || (mode & 32) || (mode & 64));
    const bool direct = rspBlit || ((mode & 4) && !(mode & 8));
    sFieldBase = 0;
    unregister_VI_handler(fieldVi);
    register_VI_handler(fieldVi);   /* before display_init: runs after libdragon's handler */
    display_init((mode & 8) ? RESOLUTION_640x480 : (mode & 1) ? RESOLUTION_640x240 : RESOLUTION_320x240,
                 (mode & 16) ? DEPTH_32_BPP : DEPTH_16_BPP, direct ? 1 : 3, GAMMA_NONE,
                 (mode & 1) ? (((mode & 2048) && !(mode & 16)) ? FILTERS_DEDITHER : FILTERS_DISABLED) : FILTERS_RESAMPLE);
                 /* libdragon: DISABLED / DEDITHER only above 320 wide; DEDITHER: the Mac dithers 16-bit pictures with
                  * the RDP's magic square, the VI rebuilds ~8 bits from it */
    sMode = mode;
    sFbBytes = ((mode & 9) ? 640u : 320u) * ((mode & 8) ? 480u : 240u) * ((mode & 16) ? 4u : 2u) * (direct ? 1u : 3u);
    sNpb = (mode & 256) ? 4 : 3;
    if (direct) {   /* the one framebuffer: cleared, shown, then drawn into directly */
        directSetup();
        sRspBlit = rspBlit;
        sFb = display_get();
        rdpq_attach_clear(sFb, NULL);
        rdpq_detach_wait();
        display_show(sFb);
        if ((mode & 8) && rspBlit && (mode & 16)) {   /* split fields (32-bit only: FIELD_BYTES) */
            *(volatile uint32_t *)0xA4400034 = 0x400;   /* VI_Y_SCALE 1:1: a field's 240 lines in a row */
            sFieldBase = PhysicalAddr(sFb->buffer);
        }
    }
}

static void waitScreen(const char *msg) {
    sWaitMsg = msg; sWaiting = true;
    surface_t *d = display_get();
    graphics_fill_screen(d, 0);
    graphics_draw_text(d, 16, 16, "SC64 stream");
    graphics_draw_text(d, 16, 32, msg);
    if (sSdN) {
        graphics_draw_text(d, 16, 64, "or from the SD card: Up/Down,");
        graphics_draw_text(d, 16, 74, "Start plays, Start again stops");
        int first = sSdSel - SD_ROWS / 2;   /* a window around the selection when the list is long */
        if (first > sSdN - SD_ROWS) first = sSdN - SD_ROWS;
        if (first < 0) first = 0;
        for (int i = first; i < sSdN && i < first + SD_ROWS; i++) {
            char line[72];
            snprintf(line, sizeof line, "%c %.36s", i == sSdSel ? '>' : ' ', sSdName[i]);
            graphics_draw_text(d, 16, 92 + 10 * (i - first), line);
        }
    } else if (sSdCard) {
        graphics_draw_text(d, 16, 64, "SD card: no .n64s files in its root");
    }
    display_show(d);
}

int main(void) {
    debug_init_usblog();
    joypad_init();
    audio_init(AUD_RATE, 4);
    rdpq_init();
    sExpOvl = rspq_overlay_register(&rsp_expand);
    sDctOvl = rspq_overlay_register(&rsp_dct);
    allocBuffers();
    if (sBigRam) {   /* the self-tests and benches use the Pak-only buffers (and test Pak-only modes) */
        expandSelfTest();
        yuvSelfTest(0); yuvSelfTest(1); for (int P = 0; P < 3; P++) dctSelfTest(P); for (int P = 0; P < 3; P++) fusedSelfTest(P); dctBench();
    }
    LOG("AUD buffer %d samples\n", audio_get_buffer_length());
    PI_REGS[5] = 0x10; piSlow();   /* lat 0x10 always; piFast() before each DMA read (~22.5 MB/s, PI prefetch gateware) */
    sdScan();
    setMode(0);
    waitScreen("waiting for frames from the Mac");

    uint32_t last = 0, shown = 0, applied = 0;
    uint64_t t0 = get_ticks(), lastFrame = t0;   /* get_ticks() is 64-bit: a uint32_t copy breaks after ~92 s */
    bool idle = true;
    for (;;) {
        /* controller 1 (N64 order: A B Z Start Up Down Left Right | Reset - L R C-up C-down C-left C-right) */
        joyService(sDmaB >= 0);

        /* Cart reads once a millisecond: every one competes with the Mac's USB writes for the SC64's SDRAM
         * (a tight loop cut the Mac's rate from 62 to 40 fps). Direct mode spins faster (VI registers only) to
         * catch the start of vblank, and reads the cart on the 1 ms grid. */
        if (sFb) {
            const uint64_t until = get_ticks() + TICKS_FROM_US(1000);
            do {
                const uint32_t vv = VI_V_VIDEO, line = VI_CURRENT & 0x3FF;
                /* the placement zone starts PLACE_LEAD half-lines (~1.9 ms) before vblank: the RDP draws from the top,
                 * rows the beam has already passed, and gets ~3.5 ms head start (a dense top third tore when it
                 * started at vblank: the RDP fills a full tile row about as fast as the beam scans it) */
                const bool inVbl = line < ((vv >> 16) & 0x3FF) || line + PLACE_LEAD >= (vv & 0x3FF);
                const int before = sPCount;
                if (!piBusy()) joyService(sDmaB >= 0);   /* between DMA pieces: the controller doesn't wait for the frame */
                if (inVbl && !sInVbl) sZoneN++;
                directAdvance(inVbl && !sInVbl);
                /* catch-up: the head was late (the next frame is ready too): place that one in this zone as well */
                if (sCatchUp && inVbl && !sInVbl && sPCount < before && sPCount) directAdvance(true);
                sInVbl = inVbl;
                {   /* 50 us between checks, but the next DMA piece starts the moment the last one ends */
                    const uint64_t w = get_ticks() + TICKS_FROM_US(50);
                    while (get_ticks() < w) {
                        if (sDmaB >= 0 && !piBusy()) { joyService(true); dmaPump(); }
                        sdPump();
                    }
                }
            } while (get_ticks() < until || piBusy() || sDmaB >= 0);   /* a frame's pieces back to back */
        } else {
            wait_ticks(TICKS_FROM_MS(1));
        }
        /* watchdog: no new frame for 3 s (the Mac's streamer died or restarts) -> fresh display + audio state and
         * the waiting screen; the next frame brings the stream back */
        if (sSd && sSdErr) { LOG("SD read error %d\n", sSdErr); sdStop(); }
        /* Start while playing from the card: stop here, with no frame DMA in flight (stopping from the controller
         * check, between a frame's DMA pieces, closed the display under the DMA and hung the console) */
        if (sSdStopReq && sDmaB < 0 && !piBusy()) { LOG("SD stop\n"); sdStop(); }
        if (sForceIdle || (!idle && get_ticks() - lastFrame > TICKS_FROM_MS(3000))) {
            if (!sForceIdle) LOG("WATCHDOG no frames for 3 s\n");
            /* the same teardown as setMode: drop the direct-drawing state first (sFb, pending placements), or the
             * main loop keeps drawing tiles into the freed 480i framebuffer under the waiting screen (hung on the
             * console after stopping an SD file) */
            LOG("IDLE 1 reset\n");
            directReset(); rspq_wait();
            sFieldBase = 0;
            LOG("IDLE 2 close\n");
            display_close(); sMode = -1;
            LOG("IDLE 3 mode\n");
            setMode(0);
            LOG("IDLE 4 screen\n");
            waitScreen(sForceIdle ? (sSdErr ? "SD: read error - waiting for the Mac" : "SD stopped - waiting for the Mac")
                                  : "stream stopped - waiting for the Mac");
            sForceIdle = false;
            last = hdrRead(4); sApplied = last;   /* the cart's header may still hold an old stream: not that one */
            sAudOn = false;
            sWantKey = 3; sDirty = false;
            idle = true;
            LOG("IDLE 5 done\n");
        }
        /* tiles: show the master whenever it has changed and a framebuffer is free; never wait for one, so
         * the next frame's DMA isn't held up (waiting cost 6-8 ms a frame: 50 fps) */
        if (sDirty) {
            surface_t *d = display_try_get();
            if (d) {
                rdpq_attach(d, NULL);
                rawCopyMode();
                if (sMode & 8) {
                    /* 480i: each field master drawn at double height, the RDP's interlace scissor keeping only
                     * its own lines (SET_SCISSOR word 1: bit 25 field mode, bit 24 odd lines) */
                    for (int f = 0; f < 2; f++) {
                        surface_t src = surface_make_linear(sMaster[f], FMT(), d->width, 240);
                        __rdpq_set_scissor(0, (1u << 25) | ((uint32_t)f << 24) | ((uint32_t)(d->width * 4) << 12) | (d->height * 4));
                        rdpq_tex_blit(&src, 0, 0, &(rdpq_blitparms_t){ .scale_y = 2.0f });
                    }
                    rdpq_set_scissor(0, 0, d->width, d->height);
                } else {
                    surface_t src = surface_make_linear(sMaster[0], FMT(), d->width, d->height);
                    rdpq_tex_blit(&src, 0, 0, NULL);
                }
                rdpq_detach_show();
                sDirty = false;
                shown++;
            }
        }
        if (hdrRead(0) != MAGIC) continue;
        {   /* phase lock: the slack first, then its seq (a reader that sees the new seq has the new slack) */
            static uint32_t lastSlackSeq;
            if (sSlackSeq != lastSlackSeq && !sSd) {
                ioW(HDR + 0x28, sSlackUs); ioW(HDR + 0x24, sSlackSeq); lastSlackSeq = sSlackSeq;
            }
        }
        {   /* latency probe: the Mac writes a counter at +0x30, the answer goes back like the JOY lines */
            static uint32_t lastPing;
            const uint32_t ping = hdrRead(0x30);
            /* with the tick it was seen at: the Mac lines the two clocks up from the quickest round trips */
            if (ping != lastPing) { LOG("PONG %lu %08lX\n", (unsigned long)ping, (unsigned long)(uint32_t)get_ticks()); lastPing = ping; }
        }
        sdPump();
        audioPump();
        if (sSd && sSdHdr[1] == 0) last = 0;   /* SD playback just started: its seq counts from 1 */
        const uint32_t seq = hdrRead(4);
        if (seq == last) goto stats;
        lastFrame = get_ticks(); idle = false; sWaiting = false;
        const int mode = hdrRead(8) & 0xFFF;   /* bit 11: VI de-dither (16-bit, 640 wide) */
        {
            const uint32_t ah = hdrRead(12), n = ah & 0xFF;
            sMaxPend = (n >= 1 && n <= 3) ? (int)n : 3;   /* <= 3 (the Mac's --ahead): the 4th DCT buffer is for the RSP */
            sCatchUp = ah & 0x100;
        }
        if (!modeFits(mode)) {   /* no Expansion Pak: say so on screen and to the Mac (stream.py stops on NEEDPAK) */
            static int shownFor = -1;
            static uint64_t logT;
            if (shownFor != mode) {
                shownFor = mode;
                if (sMode != 0) { if (sMode >= 0) { directReset(); rspq_wait(); display_close(); } sMode = -1; setMode(0); }
                waitScreen("this stream needs the Expansion Pak");
            }
            if (get_ticks() - logT > TICKS_FROM_MS(1000)) { logT = get_ticks(); LOG("NEEDPAK mode %d: RAM %d MB\n", mode, get_memory_size() >> 20); }
            last = seq;
            goto stats;
        }
        setMode(mode);
        /* tiles: read + place the changed tiles first (no framebuffer needed), then wait for a framebuffer */
        if ((mode & 4) && sFb) {   /* direct: one frame in flight at a time; the rest on later passes */
            if (seq - sApplied > SLOTS || sApplied > seq) sWantKey = 3;
            /* the card: every record in order (no one to ask for a keyframe; the file starts with them) */
            const uint32_t s2 = (sWantKey && !sSd) ? seq : sApplied + 1;
            const int r = directStart(s2);
            if (r > 0) { applied += s2 - sApplied; sApplied = s2; }
            else if (r < 0 && sSd) sApplied = s2;   /* a delta before its keyframe: skipped */
            else if (r < 0) ioW(ACK, sApplied | 0x80000000UL);
            if (sApplied == seq || r < 0) last = seq;   /* r < 0: wait for the keyframe the ACK asks for */
            goto stats;
        }
        if (mode & 4) {
            const int w = (mode & 1) ? 640 : 320, h = 240;   /* 480i: one 640x240 field per frame */
            bool ok = true;
            if (seq - sApplied > SLOTS || sApplied > seq) sWantKey = 3;
            if (sWantKey) {   /* only the newest frame can be a keyframe */
                ok = applyTiles(SLOT0 + (seq % SLOTS) * SLOT_STEP, w, h);
            } else {
                for (uint32_t s2 = sApplied + 1; ok && s2 <= seq; s2++) ok = applyTiles(SLOT0 + (s2 % SLOTS) * SLOT_STEP, w, h);
            }
            if (ok) { applied += seq - sApplied; sApplied = seq; sDirty = true; }
            ioW(ACK, sApplied | (sWantKey ? 0x80000000UL : 0));
            /* !ok: waiting for the keyframe; the master (last good picture) stays on screen */
            last = seq;
            goto stats;
        }
        surface_t *d;
        while (!(d = display_try_get())) { wait_ticks(TICKS_FROM_MS(1)); audioPump(); }
        const uint32_t len = (uint32_t)d->stride * d->height;
        const uint32_t slot = SLOT0 + (seq % SLOTS) * SLOT_STEP;
        if (mode & 2) {
            /* 8-bit: DMA palette + indices, then the RDP draws them through the palette in copy mode (TLUT):
             * the CPU loop took ~15 ms a frame (45 fps) */
            uint8_t *b = sIdx[seq & 1];
            const uint32_t n = len / 2;
            data_cache_hit_writeback_invalidate(b, n + 512);
            piFast(), dma_read(b, slot, n + 512);
            surface_t src = surface_make_linear(b + 512, FMT_CI8, d->width, d->height);
            rdpq_attach(d, NULL);
            rdpq_set_mode_copy(false);
            rdpq_mode_tlut(TLUT_RGBA16);
            rdpq_tex_upload_tlut((uint16_t *)b, 0, 256);
            rdpq_tex_blit(&src, 0, 0, NULL);
            audioPump();
            rdpq_detach_show();
        } else {
            /* framebuffers are uncached (KSEG1): no cache op, the DMA lands straight in RDRAM */
            piFast(), dma_read(d->buffer, slot, len);
            audioPump();
            display_show(d);
        }
        last = seq;
        shown++;
    stats:;
        const uint64_t now = get_ticks();
        static uint64_t sEvGap;
        if (!sEvGap) sEvGap = TICKS_FROM_MS(500);
        if (sFb && !sSd && now - sEvT > sEvGap) {   /* next test event (an unanswered one just expires) */
            /* 500 ms + 0-16.7 ms random: a whole number of frames would hit the same point of the frame every time
             * once the Mac is phase-locked, and never sample the wait for the Mac's next frame */
            sEvGap = TICKS_FROM_MS(500) + (uint64_t)(rand() % 16700) * TICKS_PER_SECOND / 1000000;
            sEvN = (sEvN + 1) & 0xFFFFFF; if (!sEvN) sEvN = 1;
            sEvT = now; sEvPending = sEvN;
            LOG("EV %lu\n", (unsigned long)sEvN);
        }
        if (now - t0 >= 5ULL * TICKS_PER_SECOND && !sSdBusy) {   /* (the log waits out an SD read: between them) */
            if (sSd) {
                const uint32_t ms = (uint32_t)TICKS_TO_MS(now - t0);
                LOG("SD rec %lu of %lu, %lu KB/s, read busy %lu %% (max %lu us), waits for a slot %lu\n", (unsigned long)sSdRec,
                    (unsigned long)sSdRecs, (unsigned long)(sSdSectors / 2 * 1000 / (ms ? ms : 1)), (unsigned long)(sSdUs / 10 / (ms ? ms : 1)),
                    (unsigned long)sSdUsMax, (unsigned long)sSdWaitSlot);
                sSdSectors = sSdUs = sSdUsMax = sSdWaitSlot = 0;
            }   /* log rarely: unread USB log output can wedge the SC64 */
            if (sFb) { shown = sVblPlaced; sVblPlaced = 0; }
            if (sE2EN) {
                LOG("E2E %lu events: event -> frame on screen ms avg %.1f min %.1f max %.1f\n", (unsigned long)sE2EN,
                       TICKS_TO_US(sE2ESum) / 1000.0f / sE2EN, TICKS_TO_US(sE2EMin) / 1000.0f, TICKS_TO_US(sE2EMax) / 1000.0f);
                sE2ESum = 0; sE2EN = 0; sE2EMin = ~0ULL; sE2EMax = 0;
            }   /* direct: vblanks that placed a frame */
            LOG("FPS %lu applied %lu seq %lu under %lu | RSP us/frame dctM %lu dctS %lu dctL %lu blit %lu (480i %lu), test bad dct %d %d %d yuv %d %d\n", (unsigned long)(shown / 5), (unsigned long)(applied / 5),
                   (unsigned long)last, (unsigned long)sAudUnder, sBenchDct[0], sBenchDct[1], sBenchDct[2], sBenchBlit, sBenchBlitI, sDctBad[0], sDctBad[1], sDctBad[2], sYuvBad[0], sYuvBad[1]);
            LOG("fused us/frame M %lu S %lu L %lu, copy %lu (test bad %d), test bad %d %d %d | M skip(dct,yuv,out) 0:%lu 1:%lu 2:%lu 3:%lu 4:%lu 5:%lu 6:%lu 7:%lu\n", sBenchFused[0], sBenchFused[1], sBenchFused[2], sBenchCopy, sCopyBad, sFusedBad[0], sFusedBad[1], sFusedBad[2],
                sBenchFV[0], sBenchFV[1], sBenchFV[2], sBenchFV[3], sBenchFV[4], sBenchFV[5], sBenchFV[6], sBenchFV[7]);
            if (sDmaN) LOG("payload DMA: %lu frames, avg %lu us %lu KB (%lu KB/ms), max %lu us\n", (unsigned long)sDmaN,
                (unsigned long)(sDmaUsSum / sDmaN), (unsigned long)(sDmaBytes / sDmaN / 1024),
                (unsigned long)(sDmaUsSum ? sDmaBytes * 1000 / 1024 / sDmaUsSum : 0), (unsigned long)sDmaUsMax);
            LOG("zones: empty %lu not-ready %lu parity %lu held %lu | DMA waited on RSP %lu | half tiles %lu\n", (unsigned long)sZoneEmpty, (unsigned long)sZoneNotReady, (unsigned long)sZoneParity, (unsigned long)sHoldZones, (unsigned long)sBufWait, (unsigned long)sHalfN);
            sHalfN = 0;
            sZoneEmpty = sZoneNotReady = sZoneParity = sBufWait = sHoldZones = 0;
            sDmaN = 0; sDmaUsSum = 0; sDmaBytes = 0; sDmaUsMax = 0;
            shown = applied = 0; t0 = now;
        }
    }
}
