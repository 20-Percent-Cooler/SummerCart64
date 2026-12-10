# usb245: faster USB link + video streaming to the N64

Host tools for this fork's FPGA changes, plus a demo that streams video from a computer to the N64 through the
SummerCart64 at 60 fps.

This is unofficial, experimental work. It is not part of upstream SummerCart64, so please don't report problems
with it to the upstream project.

## What the gateware changes do

Changes 1-4 are on the `usb245-streaming` branch, on top of SummerCart64 v2.20.2; change 5 is on `sd-overlap`:

1. **USB writes during N64 cart reads** (`fw/rtl/memory/memory_arbiter.sv`, `n64_pi.sv`, `n64_scb.sv`).
   Stock gateware blocks USB DMA writes to SDRAM while the N64 reads the cart, so USB and PI transfer times add
   up. Now, while a PI read has its prefetch FIFO full, the arbiter lets USB write SDRAM.
   Streaming a 32-bit 640x240 frame went from 16 ms to 11.5 ms of USB time.
2. **Synchronous 245 FIFO USB link** (`fw/rtl/usb/usb_ft245.sv`, `usb_ft1248.sv`, `usb_cdc_fifo.sv`).
   The board is already wired for the FT232H's 60 MHz synchronous FIFO mode. With the FT232H EEPROM set to
   "245 FIFO" and the host opening the chip in bit mode 0x40, the FPGA runs the link from the FT232H's CLKOUT.
   Measured: 27 MB/s write, 14 MB/s read, 0.6 ms command round trip. Stock FT1248 runs at about 11 MB/s through
   the macOS serial driver.
   - FT1248 stays the default until CLKOUT is seen, so the stock EEPROM keeps working with this gateware.
   - 245 mode has no DTR/DSR, so the reset is in-band: the host sends `A5 5A 52 53 54 32 C3 3C`.
3. **Faster cart reads: PI read prefetch** (`fw/rtl/n64/n64_pi.sv`). The cart puts the next 16-bit word on the bus
   as soon as the N64 has taken the last one, so it is already there when the next read strobe starts. Before,
   each word reached the pins 45-57 ns after the strobe started, which limited the fastest clean timing.
   pibench (1 MiB DMAs, 5 runs each): clean down to `pwd 02 / rls 01`, **22.4-22.9 MB/s** (stock: 16.4 MB/s).
   - Fast timings are for DMA **reads** only. Writes need `pwd 04 / pgs 07 / rls 02` or slower, and keep the
     latency at `0x10` (with `0x05`, single-word reads failed while USB was busy). `sc64stream` switches per
     transfer (`piFast()` / `piSlow()` in `main.c`).
   - Retail games use slow timings and are unaffected.
4. **64DD support removed** (`n64_dd_none` in `fw/rtl/n64/n64_dd.sv`). It freed the logic that timing needed
   after the prefetch change. The N64 sees no 64DD drive; `.ndd` disk images don't work with this firmware.
   Undo: instantiate `n64_dd` again in `n64_top.sv`.
5. **SD card reads during N64 cart reads** (branch `sd-overlap`, not in a release yet; `memory_arbiter.sv`). The SD
   card's DMA gets the same window as USB in change 1. SD read overlapped with a PI copy: 11.4 -> 12.75 MB/s.
   Playing a recording that peaks at 10.8 MB/s from the SD card: late-data zones went from 10-100 per 5 s to about
   none, audio underruns from about 8 to about 1.5 a minute. Build it yourself (`docs/06_build_guide.md`); timing
   closes at 100.5 MHz, 93 % of the slices.

Timing closes at about 103 MHz (100 MHz needed) on `usb245-streaming`. Icarus Verilog testbenches are in `fw/sim/` (`tb_ft245.sv`,
`tb_usb.sv`).

## Files

| File | What it does |
|---|---|
| `sc64.py` | Minimal SC64 USB client (CMD/CMP protocol, memory read/write). Ports: `serial`, `usb` (libusb, FT1248), `usb245` (245 FIFO mode), `tcp[:PORT]` (an emulated SC64 on localhost, default port 9064). The default differs per tool: `usb245` for `sc64fw.py`, `sc64log.py`, `sc64sd.py` and `joybridge.py`; `serial` for the others. |
| `ft_eeprom.py` | Back up, show, and switch the FT232H EEPROM's port A between FT1248 (stock) and 245 FIFO; restore a backup. |
| `sc64up.py` | Upload a ROM and boot it, like `sc64deployer upload`, but also in 245 mode, where the stock deployer can't talk to the cart. ROMs up to 64 MiB - 128 KiB; over 56 MiB the ROM must not use libdragon's USB log (it writes at 56 MiB). Verifies in 1 MiB reads. |
| `sc64sd.py` | SD card access over USB in any link mode: `info`, `ls`, `get`, `put`, `rm`, `mkdir`, `replace`, `fsck`. Writes need `--yes` and FAT32; files move in 4 MB pieces, so large files don't fill the computer's memory. The N64 must be powered off. |
| `usbbench.py` | USB speed and round-trip benchmark. |
| `sc64fw.py` | Firmware backup/update over any link, including 245 mode (where the stock deployer can't connect). |
| `sc64log.py` | Prints the N64's USB log (`debugf`), like `sc64deployer debug`, over any link. |
| `main.c`, `rsp_expand.S`, `rsp_dct.S` (+ `rsp_*.inc`), `dct_test.h`, `Makefile` | `sc64stream`: the N64 ROM that shows streamed frames and plays audio (libdragon); also plays recordings from the SD card. |
| `stream.py`, `run.sh` | The host side: decodes any ffmpeg input and streams it (or records it with `--record`); `run.sh` restarts it if it exits, and stops on exit code 3 (the stream needs the Expansion Pak). |
| `dct.py`, `gen_dct.py`, `gen_yuv.py`, `rspsched.py` | The DCT tile format, and generators for the RSP's DCT and YUV code (with a small instruction scheduler). |
| `sdrec.py` | Recording format for SD playback (`N64STRM1`); `sdrec.py info FILE` / `check FILE` inspect one. |
| `joybridge.py` | Forwards the controller on a real N64 (running `sc64stream`) to an emulator with an emulated SC64 (`--port tcp`). It holds the real cart's USB; the SD menu is off while it runs. |
| `grabwatch.py`, `speck.py` | Personal test tools: screen grabs from an HDMI capture card on a controller press, and a dropout counter for them (need Pillow). |

Python needs `pyserial`, `pyusb` (with libusb installed) and `numpy`. `stream.py` also needs `ffmpeg` on the PATH.

## Setup

1. **Flash the gateware.** Use a firmware file from the Releases page (or build it, see `docs/06_build_guide.md`)
   and flash it with the stock `sc64deployer firmware update FILE`, while the EEPROM is still stock.
   Back up the current firmware first (`sc64deployer firmware backup`).
   Once the EEPROM is in 245 mode, use `sc64fw.py backup|update FILE --port usb245` instead.
   - A firmware update resets the boot mode to the menu.
   - After it, power-cycle the N64 with the cart's USB unplugged.
   - If the cart stops answering, `sw/tools/primer.py` can reprogram it over the UART pads.
2. **Optional: 245 FIFO mode.** Run `ft_eeprom.py backup ft232h.eeprom`, then `ft_eeprom.py mode fifo`, then unplug
   and replug the cart's USB. From then on use `--port usb245` with these tools.
   - The stock `sc64deployer` can't talk to the cart in this mode.
   - Go back with `ft_eeprom.py mode ft1248` (or `ft_eeprom.py restore ft232h.eeprom`) and replug.
3. **Streaming ROM.** Build it from this branch with libdragon (`make`). The `sc64stream.z64` on the Releases page
   (v2.20.2-usb245.2) matches the `stream.py` of that tag only: it has no DCT, film mode, Expansion Pak check or SD
   playback. The ROM uses the fast cart-read timing, so it needs firmware with the PI read prefetch (release
   v2.20.2-usb245.2 or later); on older firmware, put the old timing line back in `piFast()`.
   Upload it with `sc64up.py sc64stream.z64 --port usb245` (or `sc64deployer upload` in FT1248 mode).
   Then press **Reset** on the console: a power cycle wipes the cart's SDRAM.
4. **Stream.** Run `run.sh video.mp4 --wide --tiles --loop --port usb245` (any ffmpeg input works, including `testsrc`).
   For films, `--preset 480i24` is a tested 480i set.

## Streaming modes

The SDRAM layout and the mode bits are documented at the top of `main.c`.

- `--wide --tiles`: 640x240, 16-bit. Only the 16x8 tiles that changed are sent, and the N64 places them with the
  RDP. Measured: 60 fps. The picture is dithered to 5 bits and the N64's VI de-dither filter rebuilds the gradients
  (`--dither 0` for plain truncation).
- `--rgb32` / `--rgb24` / `--yuv` (with `--tiles`): 32-bit framebuffers. Measured with the 24-bit wire:
  59.8 fps shown, one frame every vblank.
- `--yuv` sends YUV 4:2:0 (colour at half resolution both ways: half the data of `--rgb24`). `--yuv422` sends 4:2:2
  (colour at full vertical resolution: 2/3 of `--rgb24`), for clean sources with sharp coloured edges. Both are
  full-range BT.601; the N64's RSP converts them back to RGB.
- `--dct L|M|S` (with `--interlaced` or `--wide`): 4:2:2 tiles as fixed-length DCT blocks, 176 / 96 / 64 bytes a
  tile (lossy; L is the sharpest), decoded on the N64's RSP. In 480i a field over the N64's budget falls back to the
  next cheaper profile (L -> M -> S); `--max-tiles` and `--fast-tol` tune it. `--copies 1` sends tiles of a pan as
  copies of the last picture.
- `--interlaced`: 640x480i, alternating fields.
- `--film` (on by default for sources at 30 fps or less) sends each source frame once with how many vblanks to hold
  it (3:2 pulldown at 24 fps); `--film-fps F` forces a rate. `--fmv` is for 320x224 15 fps game FMV.
- Picture: `--scaler`, `--sharpen`, `--anamorphic` (16:9 squeezed into 4:3), `--crop`.
- Timing: `--lock MS` phase-locks the sends to the N64's vblank; `--ahead` sets how far the computer may run ahead.
- **Expansion Pak:** 32-bit, 24-bit, YUV and DCT tiles need it (a 480i YUV stream uses about 6 MB). 16-bit modes
  fit a stock console by the ROM's own check, but 16-bit 480i is untested without the Pak. The ROM shows "this
  stream needs the Expansion Pak" and `stream.py` exits with code 3.
- Default `320x240`: 8-bit frames with a per-frame palette.
- `--tol N`: a tile counts as unchanged if no channel moved more than N steps. Default 4 for the 8-bit formats
  (`--rgb32`, `--rgb24`, `--yuv*`, `--dct`), 0 (exact) for 16-bit.
- `--e2e`: latency test. A small box blinks top-left, and the N64 logs event-to-screen times (`E2E` lines).

Measured with the PI read prefetch, 640x240 `--yuv422` from a YouTube recording with about 79 % of the tiles
changing each frame: 58-59 fps shown on the N64, about 14.6 MB/s (48 fps before the prefetch).

Audio is 48 kHz stereo, written to an SDRAM ring alongside the frames.

## Playing from the SD card

A stream can be recorded to a file and played from the cart's SD card, with no computer attached:

1. `stream.py video.mp4 --preset 480i24 --record film.n64s` (any streaming options; no N64 needed, runs as fast as
   the encoder). `--record-secs N` stops early. `sdrec.py check film.n64s` checks the file.
2. Power the N64 off, then `sc64sd.py put film.n64s /film.n64s --yes` (FAT32). The file must be named `*.n64s` and
   sit in the card's root folder.
3. Boot `sc64stream`. The waiting screen lists the files: Up/Down picks one, Start plays it (looping), Start again
   stops. "file too fragmented" means the file needs to be copied again in one piece.

The card and the cart bus take turns on stock and `usb245-streaming` gateware (about 11.4 MB/s together), so streams
that peak near that rate stutter. The `sd-overlap` gateware (change 5 above) lets them overlap.

## Limits and known problems

- **Cart bus:** about 22.5 MB/s of clean PI reads with the prefetch (lat 0x10, pwd 0x02, pgs 0x0F, rls 0x01), enough
  for raw 640x240 16-bit or 4:2:2 (18.4 MB/s), but not 24-bit 640x240 (27.6 MB/s) or full-frame 480i. The stream
  still sends only changed tiles. Stock firmware: 16.4 MB/s.
- **480i:** a field that misses its slot waits two vblanks. With the default lock, 0-3 late fields per 5 s; busy
  scenes fall back to a cheaper DCT profile.
- **SD playback:** an audio underrun or two each time a recording loops back to the start.
- **N64 USB log output:** if nothing on the host reads the N64's USB log output, the stock FT1248 link can wedge.
  `sc64.py` drains it with a reader thread.
- **Tested on macOS only.**

## License

GPL-3.0, like the rest of SummerCart64 (see `LICENSE` in the repository root). The ROM is built with
[libdragon](https://github.com/DragonMinded/libdragon) (Unlicense).
