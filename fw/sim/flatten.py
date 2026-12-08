"""Simulation copy of usb_ft1248.sv with the SV interface ports flattened to plain ports (Icarus has no modports).
Only renames: usb_scb.X -> usb_scb_X, fifo_bus.X -> fifo_bus_X; the logic is untouched."""
import re, sys
s = open(sys.argv[1]).read()
scb_out = ["fifo_flush_busy", "rx_count", "tx_count", "pwrsav", "reset_state"]
scb_in = ["fifo_flush", "write_buffer_flush", "reset_on_ack", "reset_off_ack"]
fb_out = ["rx_empty", "rx_rdata", "tx_full"]
fb_in = ["rx_read", "tx_write", "tx_wdata"]
w = {"rx_count": "[10:0] ", "tx_count": "[10:0] ", "rx_rdata": "[7:0] ", "tx_wdata": "[7:0] "}
ports = ",\n".join([f"    output logic {w.get(n,'')}usb_scb_{n}" for n in scb_out] +
                   [f"    input {w.get(n,'')}usb_scb_{n}" for n in scb_in] +
                   [f"    output logic {w.get(n,'')}fifo_bus_{n}" for n in fb_out] +
                   [f"    input {w.get(n,'')}fifo_bus_{n}" for n in fb_in])
s = s.replace("    usb_scb.usb usb_scb,\n", "").replace("    fifo_bus.fifo fifo_bus,\n", ports + ",\n")
s = re.sub(r"\busb_scb\.(\w+)", r"usb_scb_\1", s)
s = re.sub(r"\bfifo_bus\.(\w+)", r"fifo_bus_\1", s)
s = s.replace("output logic [10:0] usb_scb_rx_count", "output [10:0] usb_scb_rx_count").replace(
    "output logic [10:0] usb_scb_tx_count", "output [10:0] usb_scb_tx_count").replace(
    "output logic usb_scb_pwrsav", "output usb_scb_pwrsav").replace(
    "output logic usb_scb_reset_state", "output usb_scb_reset_state").replace(
    "output logic fifo_bus_rx_empty", "output fifo_bus_rx_empty").replace(
    "output logic [7:0] fifo_bus_rx_rdata", "output [7:0] fifo_bus_rx_rdata").replace(
    "output logic fifo_bus_tx_full", "output fifo_bus_tx_full")
open(sys.argv[2], "w").write(s)
