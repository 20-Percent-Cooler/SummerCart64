`timescale 1ns/1ps
// usb_ft245 + bridge FIFOs against an FT232H sync FIFO model: random RXF#/TXE# stalls, random system-side stalls.
// Checks: every byte in order both ways, no bus contention, OE# low a clock before RD#.
module tb;
    `ifndef N_RX_V
`define N_RX_V 20000
`endif
`ifndef N_TX_V
`define N_TX_V 6000
`endif
`ifndef STALL
`define STALL 1
`endif
    localparam N_RX = `N_RX_V, N_TX = `N_TX_V;
    reg clk60 = 0, clk = 0;
    always #8.333 clk60 = ~clk60;
    always #5 clk = ~clk;
    reg rst60 = 1, rst = 1;

    // pins
    wire rd_n, wr_n, oe_n, dout_oe, siwu_n;
    reg flush_tgl = 0;
    wire [7:0] dout;
    reg rxf_n = 1, txe_n = 1;
    reg [7:0] ft_dout;
    wire [7:0] bus = !oe_n ? ft_dout : (dout_oe ? dout : 8'hzz);

    wire rx_write; wire [7:0] rx_wdata; wire [4:0] rx_wfree;
    wire tx_read; wire [7:0] tx_rdata, tx_rdata_next; wire [4:0] tx_ravail;
    reg sys_rx_read = 0, sys_tx_write = 0; reg [7:0] sys_tx_wdata;
    wire [7:0] sys_rx_rdata, unused; wire [4:0] sys_rx_avail, sys_tx_free;

    usb_ft245 dut (.clk60(clk60), .rst60(rst60), .rxf_n(rxf_n), .txe_n(txe_n), .rd_n(rd_n), .wr_n(wr_n), .oe_n(oe_n),
        .siwu_n(siwu_n), .flush_tgl(flush_tgl),
        .din(bus), .dout(dout), .dout_oe(dout_oe), .rx_write(rx_write), .rx_wdata(rx_wdata), .rx_wfree(rx_wfree),
        .tx_read(tx_read), .tx_rdata(tx_rdata), .tx_rdata_next(tx_rdata_next), .tx_ravail(tx_ravail));
    usb_cdc_fifo #(.AW(4)) rxf (.wclk(clk60), .wrst(rst60), .write(rx_write), .wdata(rx_wdata), .wfree(rx_wfree),
        .rclk(clk), .rrst(rst), .read(sys_rx_read), .rdata(sys_rx_rdata), .rdata_next(unused), .ravail(sys_rx_avail));
    usb_cdc_fifo #(.AW(4)) txf (.wclk(clk), .wrst(rst), .write(sys_tx_write), .wdata(sys_tx_wdata), .wfree(sys_tx_free),
        .rclk(clk60), .rrst(rst60), .read(tx_read), .rdata(tx_rdata), .rdata_next(tx_rdata_next), .ravail(tx_ravail));

    // FT232H model
    integer h2c_sent = 0, c2h_got = 0, errors = 0, oe_low_edges = 0;
    function [7:0] h2c(input integer i); h2c = (i * 37 + (i >> 8)) & 255; endfunction
    function [7:0] c2h(input integer i); c2h = (i * 11 + 5 + (i >> 7)) & 255; endfunction
    integer seed = 1;
    always @(posedge clk60) begin
        if (!rst60) begin
            // contention / protocol checks on the state just before this edge
            if (!oe_n && dout_oe) begin $display("ERROR %t: bus contention", $time); errors = errors + 1; end
            if (!rd_n && oe_low_edges < 1) begin $display("ERROR %t: RD# low without OE# low a clock before", $time); errors = errors + 1; end
            oe_low_edges = !oe_n ? oe_low_edges + 1 : 0;
            if (!rxf_n && !rd_n && !oe_n) h2c_sent = h2c_sent + 1;           // byte consumed
            if (!txe_n && !wr_n) begin                                         // byte taken
                if (bus !== c2h(c2h_got)) begin
                    $display("ERROR %t: c2h byte %0d = %02x, want %02x", $time, c2h_got, bus, c2h(c2h_got)); errors = errors + 1;
                end
                c2h_got = c2h_got + 1;
            end
        end
        // outputs change after the edge (1-7 ns)
        #3;
        rxf_n <= (h2c_sent >= N_RX) || (`STALL && $random(seed) % 16 == 0);
        txe_n <= (`STALL && $random(seed) % 8 == 0);
        ft_dout <= h2c(h2c_sent);
    end

    // system side: drain RX with stalls, feed TX with gaps
    integer rx_got = 0, tx_put = 0;
    always @(posedge clk) begin
        if (!rst) begin
            if (sys_rx_read) begin
                if (sys_rx_rdata !== h2c(rx_got)) begin
                    $display("ERROR %t: h2c byte %0d = %02x, want %02x", $time, rx_got, sys_rx_rdata, h2c(rx_got)); errors = errors + 1;
                end
                rx_got = rx_got + 1;
            end
            if (sys_tx_write) tx_put = tx_put + 1;
        end
        #1;
        sys_rx_read <= !rst && (sys_rx_avail > (sys_rx_read ? 1 : 0)) && (!`STALL || $random(seed) % 4 != 0);
        // tx_put already counts the write taken at this edge
        sys_tx_write <= !rst && (tx_put < N_TX) && (sys_tx_free > 2) && (!`STALL || $random(seed) % 3 == 0);
        sys_tx_wdata <= c2h(tx_put);
    end

    initial begin
        repeat (5) @(posedge clk60); rst60 = 0; rst = 0;
        fork : wait_done
            begin wait (rx_got >= N_RX && c2h_got >= N_TX); disable wait_done; end
            begin #10_000_000; $display("ERROR: timeout rx %0d/%0d tx %0d/%0d", rx_got, N_RX, c2h_got, N_TX); errors = errors + 1; disable wait_done; end
        join
        repeat (50) @(posedge clk60);
        // send immediate: a flush toggle -> SIWU# low for 2 clocks, only with the bridge empty and no write going
        if (siwu_n !== 1'b1) begin $display("ERROR: SIWU# low with no flush"); errors = errors + 1; end
        @(posedge clk) flush_tgl <= !flush_tgl;
        fork : siwu
            begin @(negedge siwu_n); disable siwu; end
            begin #2000; $display("ERROR: no SIWU# pulse after the flush"); errors = errors + 1; disable siwu; end
        join
        if (siwu_n === 1'b0) begin
            if (tx_ravail != 0 || !wr_n) begin $display("ERROR: SIWU# with TX data pending"); errors = errors + 1; end
            @(posedge clk60); #1;
            if (siwu_n !== 1'b0) begin $display("ERROR: SIWU# pulse shorter than 2 clocks"); errors = errors + 1; end
            @(posedge clk60); #1;
            if (siwu_n !== 1'b1) begin $display("ERROR: SIWU# pulse longer than 2 clocks"); errors = errors + 1; end
            $display("%t: SIWU# pulse ok", $time);
        end
        if (h2c_sent != N_RX || c2h_got != N_TX) begin $display("ERROR: count h2c %0d c2h %0d", h2c_sent, c2h_got); errors = errors + 1; end
        $display("h2c %0d bytes, c2h %0d bytes, %0t ns, errors %0d", rx_got, c2h_got, $time, errors);
        if (errors) $display("FAIL"); else $display("PASS");
        $finish;
    end
endmodule
