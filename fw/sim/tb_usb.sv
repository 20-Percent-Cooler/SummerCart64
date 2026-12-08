`timescale 1ns/1ps
// usb_ft1248 (flattened copy) end to end: FT1248 idle -> CLKOUT starts -> 245 mode -> bytes both ways through the
// 8 KB FIFOs -> in-band reset magic -> MCU ack -> reset clears -> write flush -> SIWU# -> CLKOUT stops -> FT1248 stays off -> CLKOUT back.
module tb;
    localparam N_RX = 30000, N_TX = 5000;
    localparam [63:0] MAGIC = 64'hA55A_5253_5432_C33C;
    reg clk = 0, reset = 1, c60_on = 0, usb_clkout = 0;
    always #5 clk = ~clk;
    always #8.333 usb_clkout = c60_on ? ~usb_clkout : 1'b0;

    wire usb_clk, usb_cs, usb_miso, usb_wr_n, usb_siwu_n, usb_oe_n;
    wire [7:0] usb_miosi;
    reg usb_pwrsav = 1;

    wire fifo_flush_busy, pwrsav, reset_state, rx_empty, tx_full;
    wire [10:0] rx_count, tx_count;
    wire [7:0] rx_rdata;
    reg fifo_flush = 0, wbf = 0, reset_on_ack = 0, reset_off_ack = 0, rx_read = 0, tx_write = 0;
    reg [7:0] tx_wdata = 0;

    usb_ft1248 dut (.clk(clk), .reset(reset),
        .usb_scb_fifo_flush_busy(fifo_flush_busy), .usb_scb_rx_count(rx_count), .usb_scb_tx_count(tx_count),
        .usb_scb_pwrsav(pwrsav), .usb_scb_reset_state(reset_state), .usb_scb_fifo_flush(fifo_flush),
        .usb_scb_write_buffer_flush(wbf), .usb_scb_reset_on_ack(reset_on_ack), .usb_scb_reset_off_ack(reset_off_ack),
        .fifo_bus_rx_empty(rx_empty), .fifo_bus_rx_rdata(rx_rdata), .fifo_bus_tx_full(tx_full),
        .fifo_bus_rx_read(rx_read), .fifo_bus_tx_write(tx_write), .fifo_bus_tx_wdata(tx_wdata),
        .usb_pwrsav(usb_pwrsav), .usb_clk(usb_clk), .usb_cs(usb_cs), .usb_miso(usb_miso), .usb_miosi(usb_miosi),
        .usb_clkout(usb_clkout), .usb_wr_n(usb_wr_n), .usb_siwu_n(usb_siwu_n), .usb_oe_n(usb_oe_n));

    // ---- FT232H model. ft245: the FT232H is in 245 mode (drives RXF#/TXE#, data while OE# low); else FT1248 (MISO
    // driven high = never ready, so the FPGA's FT1248 transactions all end at the status phase)
    reg ft245 = 0;
    reg rxf_n = 1, txe_n = 1;
    reg [7:0] ft_dout = 0;
    assign usb_clk = ft245 ? rxf_n : 1'bz;
    assign usb_cs = ft245 ? txe_n : 1'bz;
    assign usb_miso = ft245 ? 1'bz : 1'b1;
    assign usb_miosi = (ft245 && usb_oe_n === 1'b0) ? ft_dout : 8'hzz;

    integer errors = 0, h2c_sent = 0, c2h_got = 0, seed = 7;
    integer n_h2c = N_RX + 8;                       // data, then the magic
    function [7:0] h2c(input integer i);
        h2c = (i < N_RX) ? ((i * 37 + (i >> 8)) & 255) : (i < N_RX + 8) ? MAGIC[63 - 8 * (i - N_RX) -: 8] : 8'h00;
    endfunction
    function [7:0] c2h(input integer i); c2h = (i * 11 + 5 + (i >> 7)) & 255; endfunction

    // pin ownership checks (x on a pin = two drivers)
    always @(posedge clk) begin
        if (!reset && (^usb_clk === 1'bx || ^usb_cs === 1'bx || ^usb_miso === 1'bx || ^usb_miosi === 1'bx)) begin
            if (!(usb_miosi === 8'hzz)) begin
                $display("ERROR %t: contention clk=%b cs=%b miso=%b miosi=%b", $time, usb_clk, usb_cs, usb_miso, usb_miosi);
                errors = errors + 1;
            end
        end
    end

    always @(posedge usb_clkout) begin
        if (ft245) begin
            if (!rxf_n && usb_miso === 1'b0 && usb_oe_n === 1'b0) h2c_sent = h2c_sent + 1;
            if (!txe_n && usb_wr_n === 1'b0) begin
                if (usb_miosi !== c2h(c2h_got)) begin
                    $display("ERROR %t: c2h %0d = %02x want %02x", $time, c2h_got, usb_miosi, c2h(c2h_got)); errors = errors + 1;
                end
                c2h_got = c2h_got + 1;
            end
        end
        #3;
        rxf_n <= (h2c_sent >= n_h2c) || ($random(seed) % 16 == 0);
        txe_n <= ($random(seed) % 8 == 0);
        ft_dout <= h2c(h2c_sent);
    end

    // ---- system side (the MCU / DMA): drain RX, feed TX
    integer rx_got = 0, tx_put = 0;
    reg rx_read_q = 0;
    always @(posedge clk) begin
        if (rx_read_q) begin
            if (rx_rdata !== h2c(rx_got)) begin
                $display("ERROR %t: h2c %0d = %02x want %02x", $time, rx_got, rx_rdata, h2c(rx_got)); errors = errors + 1;
            end
            rx_got = rx_got + 1;
        end
        rx_read_q <= rx_read && !rx_empty;
        if (tx_write) tx_put = tx_put + 1;
        #1;
        rx_read <= !rx_empty && !rx_read && ($random(seed) % 3 != 0);
        tx_write <= dut.mode245 && (tx_put < N_TX) && !tx_full && !tx_write && ($random(seed) % 2 == 0);
        tx_wdata <= c2h(tx_put);
    end

    initial begin
        repeat (20) @(posedge clk); reset = 0;
        repeat (2000) @(posedge clk);
        if (usb_wr_n !== 1'bz || usb_oe_n !== 1'bz || usb_siwu_n !== 1'bz) begin $display("ERROR: 245 pins driven in FT1248 mode"); errors = errors + 1; end
        if (usb_cs === 1'bz) begin $display("ERROR: FT1248 SS_n not driven"); errors = errors + 1; end
        if (pwrsav !== 1'b0) begin $display("ERROR: pwrsav %b in FT1248 (PWRSAV# high)", pwrsav); errors = errors + 1; end

        // the FT232H switches to sync 245 (host: bit mode 0x40): clock first, then its pins
        c60_on = 1;
        #500;
        if (usb_clk !== 1'bz || usb_cs !== 1'bz) begin $display("ERROR: FT1248 pins still driven 500 ns after CLKOUT"); errors = errors + 1; end
        ft245 = 1;
        wait (dut.mode245);
        $display("%t: 245 mode", $time);

        fork : run
            begin wait (rx_got >= n_h2c && c2h_got >= N_TX); disable run; end
            begin #20_000_000; $display("ERROR: timeout rx %0d tx %0d", rx_got, c2h_got); errors = errors + 1; disable run; end
        join
        // write flush (MCU "send now") -> SIWU# pulse once the TX FIFOs are empty
        @(posedge clk) wbf <= 1; @(posedge clk) wbf <= 0;
        fork : siwu
            begin @(negedge usb_siwu_n); $display("%t: SIWU# pulse", $time); disable siwu; end
            begin #5000; $display("ERROR: no SIWU# after write flush"); errors = errors + 1; disable siwu; end
        join
        if (!reset_state) begin $display("ERROR: magic did not raise reset_state"); errors = errors + 1; end
        // MCU: usb_reset() then ack
        #2000; @(posedge clk) reset_on_ack <= 1; @(posedge clk) reset_on_ack <= 0;
        #600_000;
        if (!reset_state) begin $display("ERROR: reset_state dropped too early"); errors = errors + 1; end
        #200_000;
        if (reset_state) begin $display("ERROR: reset_state stuck"); errors = errors + 1; end
        @(posedge clk) reset_off_ack <= 1; @(posedge clk) reset_off_ack <= 0;

        // the host closes the device: clock stops, FT232H pins go back
        c60_on = 0; ft245 = 0;
        #3000;
        if (dut.mode245) begin $display("ERROR: still 245 mode 3 us after the clock stopped"); errors = errors + 1; end
        if (usb_wr_n !== 1'bz || usb_oe_n !== 1'bz || usb_miso !== 1'b1) begin $display("ERROR: 245 pins not released"); errors = errors + 1; end
        // the EEPROM is still in 245 mode: the FT232H keeps driving RXF#/TXE# without a clock, so FT1248 stays off
        if (usb_cs !== 1'bz || usb_clk !== 1'bz) begin $display("ERROR: FT1248 pins driven after 245 mode was seen"); errors = errors + 1; end
        if (pwrsav !== 1'b1) begin $display("ERROR: pwrsav %b after 245 mode stopped (want 1: host gone)", pwrsav); errors = errors + 1; end
        // the clock comes back (host reopens): 245 mode again
        c60_on = 1; ft245 = 1;
        wait (dut.mode245);
        $display("%t: 245 mode again", $time);
        $display("h2c %0d bytes (+magic), c2h %0d bytes, errors %0d", rx_got - 8, c2h_got, errors);
        if (errors) $display("FAIL"); else $display("PASS");
        $finish;
    end
endmodule
