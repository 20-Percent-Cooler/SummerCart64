# usb245: faster USB link + video streaming to the N64

Host tools for this fork's FPGA changes, plus a demo that streams video from a computer to the N64 through the
SummerCart64 at 60 fps.

This is unofficial, experimental work. It is not part of upstream SummerCart64, so please don't report problems
with it to the upstream project.

## What the gateware changes do

All changes are on the `usb245-streaming` branch, on top of SummerCart64 v2.20.2:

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

Timing closes at about 103 MHz (100 MHz needed). Icarus Verilog testbenches are in `fw/sim/` (`tb_ft245.sv`,
`tb_usb.sv`).

## Files

| File | What it does |
|---|---|
| `sc64.py` | Minimal SC64 USB client (CMD/CMP protocol, memory read/write). Ports: `serial` (default), `usb` (libusb, FT1248), `usb245` (245 FIFO mode). |
| `ft_eeprom.py` | Back up, show, and switch the FT232H EEPROM's port A between FT1248 (stock) and 245 FIFO; restore a backup. |
| `sc64up.py` | Upload a ROM and boot it, like `sc64deployer upload`, but also in 245 mode, where the stock deployer can't talk to the cart. |
| `sc64sd.py` | SD card access over USB (ls/get/put/rm/mkdir) in any link mode. The N64 must be powered off. |
| `usbbench.py` | USB speed and round-trip benchmark. |
| `sc64fw.py` | Firmware backup/update over any link, including 245 mode (where the stock deployer can't connect). |
| `sc64log.py` | Prints the N64's USB log (`debugf`), like `sc64deployer debug`, over any link. |
| `main.c`, `rsp_expand.S`, `Makefile` | `sc64stream`: the N64 ROM that shows streamed frames and plays audio (libdragon). |
| `stream.py`, `run.sh` | The host side: decodes any ffmpeg input and streams it; `run.sh` restarts it if it exits. |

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
3. **Streaming ROM.** Build it with libdragon (`make`), or use `sc64stream.z64` from the Releases page.
   The ROM uses the fast cart-read timing, so it needs firmware with the PI read prefetch (release
   v2.20.2-usb245.2 or later); on older firmware, put the old timing line back in `piFast()`.
   Upload it with `sc64up.py sc64stream.z64 --port usb245` (or `sc64deployer upload` in FT1248 mode).
   Then press **Reset** on the console: a power cycle wipes the cart's SDRAM.
4. **Stream.** Run `run.sh video.mp4 --wide --tiles --loop --port usb245` (any ffmpeg input works, including `testsrc`).

## Streaming modes

The SDRAM layout and the mode bits are documented at the top of `main.c`.

- `--wide --tiles`: 640x240, 16-bit, exact. Only the 16x8 tiles that changed are sent, and the N64 places them
  with the RDP. Measured: 60 fps.
- `--rgb32` / `--rgb24` / `--yuv` (with `--tiles`): 32-bit framebuffers. Measured with the 24-bit wire:
  59.8 fps shown, one frame every vblank.
- `--yuv` sends YUV 4:2:0 (colour at half resolution both ways: half the data of `--rgb24`). `--yuv422` sends 4:2:2
  (colour at full vertical resolution: 2/3 of `--rgb24`), for clean sources with sharp coloured edges. Both are
  full-range BT.601; the N64's RSP converts them back to RGB.
- `--interlaced`: 640x480i, alternating fields (needs the Expansion Pak).
- Default `320x240`: 8-bit frames with a per-frame palette.
- `--tol 1`: lossy tile matching for noisy recordings (fewer tiles change per frame).
- `--e2e`: latency test. A small box blinks top-left, and the N64 logs event-to-screen times (`E2E` lines).

Measured with the PI read prefetch, 640x240 `--yuv422` from a YouTube recording with about 79 % of the tiles
changing each frame: 58-59 fps shown on the N64, about 14.6 MB/s (48 fps before the prefetch).

Audio is 48 kHz stereo, written to an SDRAM ring alongside the frames.

## Limits and known problems

- **Cart bus:** about 22.5 MB/s of clean PI reads with the prefetch (lat 0x10, pwd 0x02, pgs 0x0F, rls 0x01), enough
  for raw 640x240 16-bit or 4:2:2 (18.4 MB/s), but not 24-bit 640x240 (27.6 MB/s) or full-frame 480i. The stream
  still sends only changed tiles. Stock firmware: 16.4 MB/s.
- **480i:** the host's phase lock still drops fields in bursts now and then.
- **N64 USB log output:** if nothing on the host reads the N64's USB log output, the stock FT1248 link can wedge.
  `sc64.py` drains it with a reader thread.
- **Tested on macOS only.**

## License

GPL-3.0, like the rest of SummerCart64 (see `LICENSE` in the repository root). The ROM is built with
[libdragon](https://github.com/DragonMinded/libdragon) (Unlicense).
