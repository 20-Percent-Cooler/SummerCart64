"""Minimal SummerCart64 USB client (docs/03_usb_interface.md): CMD packets, CMP/ERR replies, memory write/read."""
import glob
import queue
import struct
import threading
import time

import serial


class UsbPort:
    """The SC64's FT232H straight through libusb (pyusb), no FTDI library. A thread reads the IN endpoint all the
    time, so the cart's output (N64 log packets, replies) never backs up in the FT232H - an undrained FT232H is what
    wedged the earlier single-threaded pyftdi backend. Writes go to the OUT endpoint from the caller's thread
    (libusb is fine with one thread per endpoint). Same calls as the pyserial bits SC64 uses."""
    VID, PID = 0x0403, 0x6014
    PKT = 512                               # high-speed bulk packet: 2 modem-status bytes + 510 data

    # the SC64's FIFO gateware (usb_ft1248.sv, 245 mode) raises its reset flag on these 8 bytes (no DTR/DSR there)
    RESET_MAGIC = bytes.fromhex("A55A52535432C33C")

    def __init__(self, timeout=2.0, sync245=False):
        """sync245: the FT232H's EEPROM is in 245 FIFO mode: switch to synchronous FIFO (bit mode 0x40, 60 MHz
        CLKOUT to the FPGA), RTS/CTS flow control as FTDI's AN_130 says; reset() is then the in-band magic."""
        import usb.core, usb.util
        self.usb = usb
        # right after another process let go, macOS can still be handing the device back to its serial driver
        # ("No such device" / busy for a moment): retry for up to 3 s
        for tries in range(15):
            d = usb.core.find(idVendor=self.VID, idProduct=self.PID)
            try:
                if d is None: raise IOError("SC64: FT232H not found on USB")
                try:
                    if d.is_kernel_driver_active(0): d.detach_kernel_driver(0)
                except Exception:
                    pass
                try:
                    cfg = d.get_active_configuration()
                except Exception:
                    cfg = None
                if cfg is None or cfg.bConfigurationValue != 1: d.set_configuration()
                usb.util.claim_interface(d, 0)
                break
            except (IOError, usb.core.USBError):
                if tries == 14: raise
                time.sleep(0.2)
        self.d = d
        self.timeout = timeout
        self._ctl(0, 0)                     # SIO_RESET
        self.sync245 = sync245
        if sync245:
            # straight to synchronous 245 FIFO, no bit mode reset first: CLKOUT keeps running across reopens
            self._ctl(0x0B, 0x40FF)
            d.ctrl_transfer(0x40, 0x02, 0, 0x0100 | 1, None, 1000)     # flow control RTS/CTS
        self._ctl(9, 1)                     # latency timer 1 ms
        self._buf = bytearray()
        self._cv = threading.Condition()
        self._modem = 0
        self.is_open = True
        self.rx_bytes = 0
        threading.Thread(target=self._pump, daemon=True).start()

    def _ctl(self, req, val):
        self.d.ctrl_transfer(0x40, req, val, 1, None, 1000)     # wIndex 1 = interface A

    def _pump(self):
        P = self.PKT
        while self.is_open:
            try:
                r = self.d.read(0x81, 64 * P, 200)
            except self.usb.core.USBTimeoutError:
                continue
            except Exception:
                if not self.is_open: break
                time.sleep(0.01); continue
            if len(r) < 2: continue
            self._modem = r[0]
            if len(r) > 2:
                mv = memoryview(r)
                data = b"".join(bytes(mv[o + 2:o + P]) for o in range(0, len(r), P))
                with self._cv:
                    self._buf += data
                    self.rx_bytes += len(data)
                    self._cv.notify_all()

    @property
    def dsr(self):
        return bool(self._modem & 0x20)

    def _set_dtr(self, v):
        self._ctl(1, 0x0101 if v else 0x0100)
        time.sleep(0.003)                   # let a status packet bring the new DSR in
    dtr = property(lambda self: None, _set_dtr)

    def inband_reset(self):
        """245 mode: the FPGA sees the magic, the MCU resets its USB side (~1 ms), then purge what came back."""
        self.write(self.RESET_MAGIC)
        time.sleep(0.005)
        self.reset_input_buffer()

    def close(self):
        self.is_open = False
        # sync245: the bit mode stays on (CLKOUT running) so the FPGA never sees the clock stop between runs
        with self._cv: self._cv.notify_all()
        try:
            self.usb.util.release_interface(self.d, 0)
            self.usb.util.dispose_resources(self.d)
        except Exception:
            pass

    def reset_input_buffer(self):
        self._ctl(0, 1)
        with self._cv: self._buf.clear()

    def reset_output_buffer(self):
        self._ctl(0, 2)

    def write(self, data):
        n = self.d.write(0x02, data, 5000)
        if n != len(data): raise IOError(f"SC64: short USB write {n}/{len(data)}")

    def read(self, n):
        with self._cv:
            end = time.time() + self.timeout
            while len(self._buf) < n and self.is_open:
                left = end - time.time()
                if left <= 0: break
                self._cv.wait(left)
            k = min(n, len(self._buf))
            out = bytes(self._buf[:k]); del self._buf[:k]
        return out


class TcpPort:
    """The ares emulator's SummerCart64 (ARES_SC64=1): the same USB protocol over a local TCP socket.
    port "tcp" (127.0.0.1:9064) or "tcp:PORT". No reset lines: reset() is a no-op."""
    sync245 = True

    def __init__(self, port=9064, timeout=2.0):
        import socket
        self.sock = socket.create_connection(("127.0.0.1", port), timeout=5)
        self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.sock.settimeout(timeout)
        self.is_open = True

    def inband_reset(self): pass

    def write(self, data):
        self.sock.sendall(data)

    def read(self, n):
        import socket
        out = b""
        while len(out) < n:
            try:
                d = self.sock.recv(n - len(out))
            except socket.timeout:
                break
            if not d:
                self.is_open = False; break
            out += d
        return out

    def close(self):
        self.is_open = False
        self.sock.close()


class SC64:
    def __init__(self, port=None):
        # default: the macOS serial driver (11 MB/s). "usb": libusb straight to the FT232H (UsbPort).
        # sc64deployer's libftdi backend can leave the serial driver dead until the SC64 is replugged.
        if port and port.startswith("tcp"):    # the ares emulator (tcp or tcp:PORT)
            self.s = TcpPort(int(port[4:]) if port[4:] else 9064)
        elif port in ("usb", "ftdi"):
            self.s = UsbPort()
        elif port == "usb245":              # EEPROM in 245 FIFO mode + the FIFO gateware
            self.s = UsbPort(sync245=True)
        else:
            port = port if port and port.startswith("/dev/") else sorted(glob.glob("/dev/cu.usbserial-SC64*"))[0]
            self.s = serial.Serial(port, timeout=2, write_timeout=5)
        self._q = None      # start_reader(): replies come through this queue
        self.reset()

    def start_reader(self):
        """A thread reads the SC64 all the time, so N64 log packets (controller, PONG) reach
        on_pkt as they arrive (~1-2 ms) instead of at the next command's reply (up to a frame later); replies go
        to reply() through a queue."""
        if self._q is not None: return
        self._q = queue.Queue()
        threading.Thread(target=self._reader, daemon=True).start()

    def _rd(self, n):
        b = b""
        while len(b) < n:
            d = self.s.read(n - len(b))     # returns early only on the 2 s timeout: keep waiting
            if d: b += d
            elif not self.s.is_open: raise IOError("SC64: port closed")
        return b

    def _reader(self):
        try:
            while True:
                hdr = self._rd(4)
                while hdr[:3] not in (b"CMP", b"ERR", b"PKT"):
                    hdr = hdr[1:] + self._rd(1)
                ln = struct.unpack(">I", self._rd(4))[0]
                body = self._rd(ln) if ln else b""
                if hdr[:3] == b"PKT":
                    try: self.on_pkt(chr(hdr[3]), body)
                    except Exception: pass
                else:
                    self._q.put((hdr, body))
        except Exception as e:      # port closed or failed: wake a waiting reply()
            self._q.put((None, e))

    def reset(self):
        """DTR high -> wait DSR high -> purge -> DTR low -> wait DSR low (245 FIFO mode: the in-band magic)."""
        s = self.s
        if getattr(s, "sync245", False):
            s.inband_reset(); return
        s.dtr = True
        t = time.time()
        while not s.dsr:
            if time.time() - t > 2: raise IOError("SC64: no DSR after DTR high")
            time.sleep(0.001)
        s.reset_input_buffer(); s.reset_output_buffer()
        s.dtr = False
        t = time.time()
        while s.dsr:
            if time.time() - t > 2: raise IOError("SC64: DSR stuck high")
            time.sleep(0.001)

    def _read_exact(self, n):
        b = self.s.read(n)
        if len(b) != n: raise IOError(f"SC64: short read {len(b)}/{n}")
        return b

    def send(self, cmd, a0=0, a1=0, data=b""):
        self.s.write(b"CMD" + cmd.encode() + struct.pack(">II", a0, a1) + data)

    def reply(self, cmd):
        """Next CMP/ERR for cmd; async PKT packets are passed to self.on_pkt (default: dropped). Skips bytes until a
        packet identifier if the stream lost its place."""
        if self._q is not None:
            try:
                hdr, body = self._q.get(timeout=5)
            except queue.Empty:
                raise IOError(f"SC64: no reply for {cmd}")
            if hdr is None: raise IOError(f"SC64: reader stopped: {body}")
            if hdr[3:] != cmd.encode(): raise IOError(f"SC64: reply {hdr} for {cmd}")
            if hdr[:3] == b"ERR": raise IOError(f"SC64: ERR for {cmd}")
            return body
        while True:
            hdr = self._read_exact(4)
            while hdr[:3] not in (b"CMP", b"ERR", b"PKT"):
                hdr = hdr[1:] + self._read_exact(1)
            ln = struct.unpack(">I", self._read_exact(4))[0]
            body = self._read_exact(ln) if ln else b""
            if hdr[:3] == b"PKT":
                self.on_pkt(chr(hdr[3]), body); continue
            if hdr[3:] != cmd.encode(): raise IOError(f"SC64: reply {hdr} for {cmd}")
            if hdr[:3] == b"ERR": raise IOError(f"SC64: ERR for {cmd}")
            return body

    def on_pkt(self, kind, body):
        pass

    def cmd(self, cmd, a0=0, a1=0, data=b""):
        self.send(cmd, a0, a1, data)
        return self.reply(cmd)

    def write(self, addr, data):
        return self.cmd("M", addr, len(data), data)

    def write_many(self, writes):
        """Several memory writes back to back, then their replies: one USB round trip instead of one each (the SC64
        runs commands in order; the replies are 8 bytes each)."""
        self.s.write(b"".join(b"CMD" + b"M" + struct.pack(">II", a, len(d)) + d for a, d in writes))
        for _ in writes: self.reply("M")

    def read(self, addr, n):
        return self.cmd("m", addr, n)
