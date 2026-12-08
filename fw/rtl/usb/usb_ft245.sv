// FT232H synchronous 245 FIFO engine (EEPROM "245 FIFO" + host bit mode 0x40), clocked by the FT232H's 60 MHz
// CLKOUT. All pin outputs come straight from flip-flops; all pin inputs go straight into flip-flops.
//
// FT232H rules (sync FIFO): a byte moves on a CLKOUT rising edge when RXF# and RD# are low (host -> cart; OE# must
// have been low for a clock before RD# goes low: the FT232H drives the bus while OE# is low), or when TXE# and WR#
// are low (cart -> host, the FPGA drives the bus).
// Reads run at the full 60 MB/s rate (the edge's RXF#/RD# pair is checked a clock later, from the registered copies).
// Writes take three clocks a byte (20 MB/s): the byte on the bus, WR# low for one edge, then high while the TXE# of
// that edge comes back (a refused byte is sent again). dout only changes while WR# is high.
module usb_ft245 (
    input clk60,
    input rst60,                        // synchronous to clk60

    // pins (active-low names), FT232H side
    input rxf_n,                        // ACBUS0
    input txe_n,                        // ACBUS1
    output logic rd_n /* synthesis syn_useioff = 1 syn_allow_retiming = 0 syn_preserve = 1 */,     // ACBUS2
    output logic wr_n /* synthesis syn_useioff = 1 syn_allow_retiming = 0 syn_preserve = 1 */,     // ACBUS3
    output logic oe_n /* synthesis syn_useioff = 1 syn_allow_retiming = 0 syn_preserve = 1 */,     // ACBUS6
    output logic siwu_n /* synthesis syn_useioff = 1 syn_allow_retiming = 0 syn_preserve = 1 */,   // ACBUS4
    input flush_tgl,                    // toggles (system clock) when the MCU asks for "send now" after its data
    input [7:0] din,
    output logic [7:0] dout /* synthesis syn_useioff = 1 syn_allow_retiming = 0 syn_preserve = 1 */,
    output logic dout_oe /* synthesis syn_allow_retiming = 0 syn_preserve = 1 */,

    // host -> cart bytes (clk60 side of the RX bridge FIFO)
    output logic rx_write,
    output logic [7:0] rx_wdata,
    input [4:0] rx_wfree,

    // cart -> host bytes (clk60 side of the TX bridge FIFO)
    output logic tx_read,
    input [7:0] tx_rdata,
    input [7:0] tx_rdata_next,
    input [4:0] tx_ravail
);

    typedef enum logic [2:0] {
        S_READ_OE,                      // OE# low one clock before RD#
        S_READ,                         // OE# low, RD# low while there is room
        S_TO_WRITE,                     // OE# released, bus turning around; FPGA drives the bus next
        S_W_ISSUE,                      // WR# high, dout = head: pulse WR# if there is a byte
        S_W_PULSE,                      // WR# low for this edge
        S_W_CHECK,                      // WR# high: the TXE# of the pulse edge is in txe_q now
        S_TO_READ                       // bus released, OE# low next
    } e_state;

    e_state state;

    // Pin inputs are taken on the FALLING edge: the clock reaches the flip-flops ~3.2 ns after the CLKOUT pin, so a
    // rising-edge sample would land after the FT232H's next change (it drives 1-7.15 ns after its edge). The falling
    // edge samples ~9.3 ns after the FT232H's edge, inside its valid window; the rising edge then copies those values
    // (rxf_q/txe_q/din_q = the state the FT232H acted on at that rising edge, no extra latency).
    // sc64.lpf: ft245_in INPUT_DELAY 15.483 ns HOLD -9.333 ns = 1-7.15 ns after the rising edge, measured from the
    // falling edge before it (the analyser times falling-edge captures from the falling edge). dout_oe is BLOCKed:
    // it goes high two clocks before the first WR# edge and low a clock before OE# lets the FT232H drive the bus.
    logic rxf_neg /* synthesis syn_useioff = 1 syn_allow_retiming = 0 syn_preserve = 1 */;
    logic txe_neg /* synthesis syn_useioff = 1 syn_allow_retiming = 0 syn_preserve = 1 */;
    logic [7:0] din_neg /* synthesis syn_useioff = 1 syn_allow_retiming = 0 syn_preserve = 1 */;

    always_ff @(negedge clk60) begin
        rxf_neg <= rxf_n;
        txe_neg <= txe_n;
        din_neg <= din;
    end

    // registered pin inputs, and our outputs as they were at the same edge
    logic rxf_q, txe_q;
    logic [7:0] din_q;
    logic rd_q, wr_q;
    logic [6:0] burst;                  // bytes moved in this direction (fairness)

    always_ff @(posedge clk60) begin
        rxf_q <= rxf_neg;
        txe_q <= txe_neg;
        din_q <= din_neg;
        rd_q <= rd_n;
        wr_q <= wr_n;
    end

    // send immediate: the MCU's write flush (a toggle from the system clock, sent once its data has left the 8 KB
    // FIFO) -> after the bridge is empty and no write is under way, SIWU# low for 2 clocks: the FT232H sends what it
    // has now instead of at the latency timer (1 ms).
    logic [2:0] fl_sync;
    logic fl_pend;
    logic [2:0] fl_wait;
    logic [1:0] siwu_cnt;

    always_ff @(posedge clk60) begin
        fl_sync <= {fl_sync[1:0], flush_tgl};
        siwu_n <= (siwu_cnt == 2'd0);
        if (siwu_cnt != 2'd0) siwu_cnt <= siwu_cnt - 1'd1;
        if (rst60) begin
            fl_pend <= 1'b0;
            fl_wait <= 3'd0;
            siwu_cnt <= 2'd0;
        end else if (fl_sync[2] ^ fl_sync[1]) begin
            fl_pend <= 1'b1;
            fl_wait <= 3'd7;            // the bridge's write pointer takes a few clocks to show the last bytes
        end else if (fl_pend) begin
            if (fl_wait != 3'd0) fl_wait <= fl_wait - 1'd1;
            else if ((tx_ravail == 5'd0) && (state == S_READ) && wr_n) begin
                fl_pend <= 1'b0;
                siwu_cnt <= 2'd2;
            end
        end
    end

    // the FT232H gave a byte on the previous edge
    wire rx_took = !rxf_q && !rd_q;
    // the FT232H took the byte on the bus on the previous edge
    wire tx_took = !txe_q && !wr_q;
    // room: rx_wfree doesn't count up to 3 bytes still in flight
    wire rx_room = rx_wfree >= 5'd6;

    always_ff @(posedge clk60) begin
        rx_write <= 1'b0;
        tx_read <= 1'b0;

        if (rst60) begin
            state <= S_READ_OE;
            rd_n <= 1'b1;
            wr_n <= 1'b1;
            oe_n <= 1'b1;
            dout <= 8'hFF;
            dout_oe <= 1'b0;
            burst <= '0;
        end else begin
            if (rx_took) begin          // in any state: the last RD# edge of a read burst lands after it
                rx_write <= 1'b1;
                rx_wdata <= din_q;
            end

            case (state)
                S_READ_OE: begin
                    oe_n <= 1'b0;
                    rd_n <= 1'b1;
                    burst <= '0;
                    state <= S_READ;
                end

                S_READ: begin
                    if (rx_took && !(&burst)) burst <= burst + 1'd1;
                    if ((tx_ravail != 5'd0) && (rxf_q || (&burst))) begin
                        // something to send and nothing to read (or a long read burst): turn around
                        rd_n <= 1'b1;
                        oe_n <= 1'b1;
                        state <= S_TO_WRITE;
                    end else begin
                        rd_n <= !rx_room;
                    end
                end

                S_TO_WRITE: begin
                    dout_oe <= 1'b1;
                    dout <= tx_rdata;
                    burst <= '0;
                    state <= S_W_ISSUE;
                end

                S_W_ISSUE: begin
                    if ((tx_ravail != 5'd0) && !(&burst)) begin
                        wr_n <= 1'b0;
                        state <= S_W_PULSE;
                    end else begin
                        dout_oe <= 1'b0;
                        state <= S_TO_READ;
                    end
                end

                S_W_PULSE: begin
                    wr_n <= 1'b1;
                    state <= S_W_CHECK;
                end

                S_W_CHECK: begin
                    if (tx_took) begin
                        tx_read <= 1'b1;
                        burst <= burst + 1'd1;
                        if ((tx_ravail >= 5'd2) && !(&burst)) begin
                            // the next byte goes on the bus a clock before its WR# edge (S_W_ISSUE): dout always
                            // has a spare clock to reach the pin (it is BLOCKed in sc64.lpf)
                            dout <= tx_rdata_next;
                            state <= S_W_ISSUE;
                        end else begin
                            dout_oe <= 1'b0;
                            state <= S_TO_READ;
                        end
                    end else if (!rxf_q || (&burst)) begin
                        // refused (TXE# was high) and the host has data waiting: read first, the byte stays
                        dout_oe <= 1'b0;
                        state <= S_TO_READ;
                    end else begin
                        // refused: the same byte again
                        burst <= burst + 1'd1;
                        wr_n <= 1'b0;
                        state <= S_W_PULSE;
                    end
                end

                S_TO_READ: begin
                    dout_oe <= 1'b0;
                    wr_n <= 1'b1;
                    state <= S_READ_OE;
                end

                default: state <= S_READ_OE;
            endcase
        end
    end

endmodule
