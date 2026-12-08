// FT1248 (stock EEPROM) or, when the FT232H's 60 MHz CLKOUT runs (EEPROM "245 FIFO" + host bit mode 0x40),
// synchronous 245 FIFO (usb_ft245). Pins per mode:
//            FT1248            sync 245
//   ACBUS0   SCLK (out)        RXF# (in)       usb_clk
//   ACBUS1   SS_n (out)        TXE# (in)       usb_cs
//   ACBUS2   MISO (in)         RD# (out)       usb_miso
//   ACBUS3   -                 WR# (out)       usb_wr_n
//   ACBUS4   -                 SIWU# (out)     usb_siwu_n
//   ACBUS5   -                 CLKOUT (in)     usb_clkout
//   ACBUS6   -                 OE# (out)       usb_oe_n
// Without the clock everything behaves as the stock FT1248 gateware (the 245 pins stay tristated). In 245 mode
// the modem lines (DTR/DSR) don't reach the FPGA: an in-band magic (8 bytes, RESET_MAGIC) raises reset_state.
module usb_ft1248 (
    input clk,
    input reset,

    usb_scb.usb usb_scb,

    fifo_bus.fifo fifo_bus,

    input usb_pwrsav,
    inout usb_clk,
    inout usb_cs,
    inout usb_miso,
    inout [7:0] usb_miosi,

    input usb_clkout,
    output usb_wr_n,
    output usb_siwu_n,
    output usb_oe_n
);

    localparam logic [63:0] RESET_MAGIC = 64'hA55A_5253_5432_C33C;

    logic rx_full;
    logic rx_write_delayed;
    logic [7:0] rx_wdata;

    logic tx_empty;
    logic tx_read;
    logic [7:0] tx_rdata;

    logic mode245;
    logic clk60_seen;           // any CLKOUT activity: the FT1248 side lets go of ACBUS0/1 at once
    logic flush245_pend, flush245_tgl;  // write flush -> SIWU# (send immediate)
    logic seen245;              // CLKOUT has run since power-up: the EEPROM is in 245 mode; FT1248 stays off for good
                                // (when the host closes / resets the bit mode the clock stops but the FT232H still
                                // drives ACBUS0/1 as RXF#/TXE#)
    logic f_tx_rd;
    logic rxc_read;
    logic [7:0] rxc_rdata;

    logic fifo_flush;

    fifo_8kb fifo_8kb_rx_inst (
        .clk(clk),
        .reset(fifo_flush),

        .empty(fifo_bus.rx_empty),
        .read(fifo_bus.rx_read),
        .rdata(fifo_bus.rx_rdata),

        .full(rx_full),
        .write(rx_write_delayed),
        .wdata(rx_wdata),

        .count(usb_scb.rx_count)
    );

    fifo_8kb fifo_8kb_tx_inst (
        .clk(clk),
        .reset(fifo_flush),

        .empty(tx_empty),
        .read(tx_read || f_tx_rd),
        .rdata(tx_rdata),

        .full(fifo_bus.tx_full),
        .write(fifo_bus.tx_write),
        .wdata(fifo_bus.tx_wdata),

        .count(usb_scb.tx_count)
    );

    logic [1:0] usb_pwrsav_ff;
    logic [7:0] usb_miosi_out;
    logic usb_oe;

    logic ft_pwrsav;
    logic ft_clk;
    logic ft_cs;
    logic ft_miso;
    logic [7:0] ft_miosi_in;
    logic [7:0] ft_miosi_out;
    logic ft_oe;

    logic usb_clk_q;
    logic usb_cs_q;

    always_ff @(posedge clk) begin
        usb_pwrsav_ff <= {usb_pwrsav_ff[0], usb_pwrsav};
        ft_pwrsav <= usb_pwrsav_ff[1];
        usb_clk_q <= ft_clk;
        usb_cs_q <= ft_cs;
        ft_miso <= usb_miso;
        ft_miosi_in <= usb_miosi;
        usb_miosi_out <= ft_miosi_out;
        usb_oe <= ft_oe;
    end

    logic f_rd_n, f_wr_n, f_oe_n, f_dout_oe;
    logic [7:0] f_dout;

    assign usb_clk = (mode245 || clk60_seen || seen245) ? 1'bZ : usb_clk_q;
    assign usb_cs = (mode245 || clk60_seen || seen245) ? 1'bZ : usb_cs_q;
    assign usb_miso = mode245 ? f_rd_n : 1'bZ;
    assign usb_wr_n = mode245 ? f_wr_n : 1'bZ;
    logic f_siwu_n;
    assign usb_siwu_n = mode245 ? f_siwu_n : 1'bZ;
    assign usb_oe_n = mode245 ? f_oe_n : 1'bZ;
    assign usb_miosi = mode245 ? (f_dout_oe ? f_dout : 8'hZZ) : (usb_oe ? usb_miosi_out : 8'hZZ);

    typedef enum bit [2:0] {
        STATE_IDLE,
        STATE_SELECT,
        STATE_COMMAND,
        STATE_STATUS,
        STATE_DATA,
        STATE_DESELECT
    } e_state;

    typedef enum bit [7:0] {
        CMD_WRITE = 8'h00,
        CMD_READ = 8'h40,
        CMD_READ_MODEM_STATUS = 8'h20,
        CMD_WRITE_MODEM_STATUS = 8'h60,
        CMD_WRITE_BUFFER_FLUSH = 8'h08
    } e_cmd;

    e_state state;
    e_state next_state;
    e_cmd cmd;
    e_cmd next_cmd;
    logic [3:0] phase;
    logic rx_write;
    logic last_rx_failed;
    logic last_tx_failed;
    logic reset_reply;
    logic [4:0] modem_status_counter;
    logic write_modem_status_pending;
    logic write_buffer_flush_pending;
    logic pwrsav_ft;
    logic reset_state_ft;
    logic reset_state_245;

    assign usb_scb.pwrsav = mode245 ? 1'b0 : (seen245 ? 1'b1 : pwrsav_ft);
    assign usb_scb.reset_state = mode245 ? reset_state_245 : reset_state_ft;

    always_ff @(posedge clk) begin
        state <= next_state;
        cmd <= next_cmd;

        pwrsav_ft <= !ft_pwrsav;
        fifo_flush <= 1'b0;

        rx_write_delayed <= rx_write;

        phase <= {phase[2:0], phase[3]};
        if (state == STATE_IDLE) begin
            phase <= 4'b0100;
        end

        if (reset) begin
            usb_scb.fifo_flush_busy <= 1'b0;
            reset_state_ft <= 1'b0;
            last_rx_failed <= 1'b0;
            last_tx_failed <= 1'b0;
            reset_reply <= 1'b0;
            modem_status_counter <= 5'd0;
            write_modem_status_pending <= 1'b1;
            write_buffer_flush_pending <= 1'b0;
        end else begin
            if (usb_scb.fifo_flush) begin
                usb_scb.fifo_flush_busy <= 1'b1;
            end

            if (usb_scb.reset_on_ack) begin
                reset_reply <= 1'b1;
                write_modem_status_pending <= 1'b1;
            end

            if (usb_scb.reset_off_ack) begin
                reset_reply <= 1'b0;
                write_modem_status_pending <= 1'b1;
            end

            if (usb_scb.write_buffer_flush) begin
                write_buffer_flush_pending <= 1'b1;
            end

            if (state == STATE_IDLE) begin
                modem_status_counter <= modem_status_counter + 1'd1;
                if (usb_scb.fifo_flush_busy) begin
                    usb_scb.fifo_flush_busy <= 1'b0;
                    fifo_flush <= 1'b1;
                    last_rx_failed <= 1'b0;
                    last_tx_failed <= 1'b0;
                end else if (last_rx_failed && !rx_full) begin
                    last_rx_failed <= 1'b0;
                    rx_write_delayed <= 1'b1;
                end
            end

            if ((state == STATE_DATA) && (cmd == CMD_READ) && phase[3]) begin
                rx_wdata <= ft_miosi_in;
                last_rx_failed <= !ft_miso && rx_full;
            end

            if ((state == STATE_DATA) && (cmd == CMD_WRITE) && phase[3]) begin
                last_tx_failed <= ft_miso;
            end

            if (!ft_miso && (state == STATE_DATA) && phase[3]) begin
                if (cmd == CMD_READ_MODEM_STATUS) begin
                    reset_state_ft <= ft_miosi_in[0];
                end
                if (cmd == CMD_WRITE_MODEM_STATUS) begin
                    write_modem_status_pending <= 1'b0;
                end
                if (cmd == CMD_WRITE_BUFFER_FLUSH) begin
                    write_buffer_flush_pending <= 1'b0;
                end
            end
        end

        if (mode245) begin      // 245 mode: the RX bridge feeds the 8 KB RX FIFO (the FT1248 side is idle)
            rx_write_delayed <= rxc_read;
            rx_wdata <= rxc_rdata;
        end
    end

    always_comb begin
        ft_clk = 1'b0;
        ft_cs = 1'b1;
        ft_miosi_out = 8'hFF;
        ft_oe = 1'b0;

        if (state == STATE_SELECT) begin
            ft_cs = 1'b0;
        end

        if (state == STATE_COMMAND) begin
            if (phase[0] || phase[1]) begin
                ft_clk = 1'b1;
            end
            ft_cs = 1'b0;
            ft_miosi_out = cmd;
            ft_oe = 1'b1;
        end

        if (state == STATE_STATUS) begin
            if (phase[0] || phase[1]) begin
                ft_clk = 1'b1;
            end
            ft_cs = 1'b0;
        end

        if (state == STATE_DATA) begin
            if (phase[0] || phase[1]) begin
                ft_clk = 1'b1;
            end
            ft_cs = 1'b0;
            if (cmd == CMD_WRITE) begin
                ft_miosi_out = tx_rdata;
                ft_oe = 1'b1;
            end
            if (cmd == CMD_WRITE_MODEM_STATUS) begin
                ft_miosi_out = {2'b00, reset_reply, 5'b00000};
                ft_oe = 1'b1;
            end
        end
    end

    always_comb begin
        rx_write = 1'b0;
        tx_read = 1'b0;

        if (!ft_miso && phase[3]) begin
            case (state)
                STATE_STATUS: begin
                    if (cmd == CMD_WRITE && !last_tx_failed) begin
                        tx_read = 1'b1;
                    end
                end

                STATE_DATA: begin
                    if (cmd == CMD_READ && !rx_full) begin
                        rx_write = 1'b1;
                    end
                    if (cmd == CMD_WRITE && !tx_empty) begin
                        tx_read = 1'b1;
                    end
                end

                default: begin end
            endcase
        end
    end

    always_comb begin
        next_state = state;
        next_cmd = cmd;

        if (reset || mode245 || clk60_seen || seen245) begin
            next_state = STATE_IDLE;
        end else begin
            case (state)
                STATE_IDLE: begin
                    if (ft_pwrsav && !(usb_scb.fifo_flush || usb_scb.fifo_flush_busy || fifo_flush)) begin
                        if (write_modem_status_pending) begin
                            next_state = STATE_SELECT;
                            next_cmd = CMD_WRITE_MODEM_STATUS;
                        end else if (&modem_status_counter) begin
                            next_state = STATE_SELECT;
                            next_cmd = CMD_READ_MODEM_STATUS;
                        end else if (!tx_empty || last_tx_failed) begin
                            next_state = STATE_SELECT;
                            next_cmd = CMD_WRITE;
                        end else if (write_buffer_flush_pending) begin
                            next_state = STATE_SELECT;
                            next_cmd = CMD_WRITE_BUFFER_FLUSH;
                        end else if (!rx_full) begin
                            next_state = STATE_SELECT;
                            next_cmd = CMD_READ;
                        end
                    end
                end

                STATE_SELECT: begin
                    if (phase[3]) begin
                        next_state = STATE_COMMAND;
                    end
                end

                STATE_COMMAND: begin
                    if (phase[3]) begin
                        next_state = STATE_STATUS;
                    end
                end

                STATE_STATUS: begin
                    if (phase[3]) begin
                        if (ft_miso) begin
                            next_state = STATE_DESELECT;
                        end else begin
                            next_state = STATE_DATA;
                        end
                    end
                end

                STATE_DATA: begin
                    if (phase[3]) begin
                        if (ft_miso) begin
                            next_state = STATE_DESELECT;
                        end else if (cmd == CMD_READ) begin
                            if (rx_full) begin
                                next_state = STATE_DESELECT;
                            end
                        end else if (cmd == CMD_WRITE) begin
                            if (tx_empty) begin
                                next_state = STATE_DESELECT;
                            end
                        end else begin
                            next_state = STATE_DESELECT;
                        end
                    end
                end

                STATE_DESELECT: begin
                    if (phase[1]) begin
                        next_state = STATE_IDLE;
                    end
                end

                default: begin
                    next_state = STATE_IDLE;
                end
            endcase
        end
    end



    // ---- synchronous 245 FIFO -------------------------------------------------------------------------------------

    // CLKOUT detection: a counter on the 60 MHz clock, its bit 3 (7.5 MHz) watched from the system clock. Any
    // activity releases the FT1248 pins (clk60_seen); 245 mode after ~1.3 ms of clock; back to FT1248 ~1.3 us after
    // it stops.
    logic [3:0] c60_cnt = 4'd0;
    always_ff @(posedge usb_clkout) c60_cnt <= c60_cnt + 1'd1;

    logic [2:0] c60_sync = 3'd0;
    logic [6:0] c60_quiet = 7'd127;
    logic [16:0] c60_alive = 17'd0;

    assign clk60_seen = !(&c60_quiet);

    always_ff @(posedge clk) begin
        c60_sync <= {c60_sync[1:0], c60_cnt[3]};
        if (reset) begin
            c60_quiet <= 7'd127;
            c60_alive <= 17'd0;
            mode245 <= 1'b0;
            seen245 <= 1'b0;
        end else begin
            if (clk60_seen) seen245 <= 1'b1;
            if (c60_sync[2] ^ c60_sync[1]) c60_quiet <= 7'd0;
            else if (!(&c60_quiet)) c60_quiet <= c60_quiet + 1'd1;
            if (&c60_quiet) begin
                c60_alive <= 17'd0;
                mode245 <= 1'b0;
            end else if (!mode245) begin
                c60_alive <= c60_alive + 1'd1;
                if (&c60_alive) mode245 <= 1'b1;
            end
        end
    end

    // clk60 side held in reset outside 245 mode
    logic [1:0] rst60_sync = 2'b11;
    always_ff @(posedge usb_clkout) rst60_sync <= {rst60_sync[0], !mode245};
    wire rst60 = rst60_sync[1];

    // bridge FIFOs
    logic f_rx_write, f_tx_read;
    logic [7:0] f_rx_wdata, f_tx_rdata, f_tx_rdata_next;
    logic [4:0] f_rx_wfree, f_tx_ravail, rxc_avail, txc_free;     // 16-entry bridges (the chip is full)
    logic [7:0] rxc_unused;
    logic txc_write;

    usb_cdc_fifo #(.AW(4)) usb_cdc_fifo_rx_inst (
        .wclk(usb_clkout), .wrst(rst60), .write(f_rx_write), .wdata(f_rx_wdata), .wfree(f_rx_wfree),
        .rclk(clk), .rrst(!mode245), .read(rxc_read), .rdata(rxc_rdata), .rdata_next(rxc_unused), .ravail(rxc_avail)
    );

    usb_cdc_fifo #(.AW(4)) usb_cdc_fifo_tx_inst (
        .wclk(clk), .wrst(!mode245), .write(txc_write), .wdata(tx_rdata), .wfree(txc_free),
        .rclk(usb_clkout), .rrst(rst60), .read(f_tx_read), .rdata(f_tx_rdata), .rdata_next(f_tx_rdata_next),
        .ravail(f_tx_ravail)
    );

    usb_ft245 usb_ft245_inst (
        .clk60(usb_clkout),
        .rst60(rst60),
        .rxf_n(usb_clk),
        .txe_n(usb_cs),
        .rd_n(f_rd_n),
        .wr_n(f_wr_n),
        .oe_n(f_oe_n),
        .siwu_n(f_siwu_n),
        .flush_tgl(flush245_tgl),
        .din(usb_miosi),
        .dout(f_dout),
        .dout_oe(f_dout_oe),
        .rx_write(f_rx_write),
        .rx_wdata(f_rx_wdata),
        .rx_wfree(f_rx_wfree),
        .tx_read(f_tx_read),
        .tx_rdata(f_tx_rdata),
        .tx_rdata_next(f_tx_rdata_next),
        .tx_ravail(f_tx_ravail)
    );

    // RX bridge -> 8 KB RX FIFO: every other clock (the FIFO's full flag comes a clock after the write), 50 MB/s
    assign rxc_read = mode245 && (rxc_avail != 5'd0) && !rx_full && !rx_write_delayed && !fifo_flush;

    // 8 KB TX FIFO -> TX bridge: every other clock (data is out a clock after the read), 50 MB/s
    logic f_tx_rd_q;
    assign f_tx_rd = mode245 && !tx_empty && (txc_free >= 5'd3) && !f_tx_rd_q && !fifo_flush;
    assign txc_write = f_tx_rd_q;

    // send immediate: the MCU's write flush, passed on once its data has left the 8 KB TX FIFO
    always_ff @(posedge clk) begin
        if (reset || !mode245) begin
            flush245_pend <= 1'b0;
            flush245_tgl <= 1'b0;
        end else if (usb_scb.write_buffer_flush) begin
            flush245_pend <= 1'b1;
        end else if (flush245_pend && tx_empty && !f_tx_rd && !f_tx_rd_q) begin
            flush245_pend <= 1'b0;
            flush245_tgl <= !flush245_tgl;
        end
    end

    // in-band reset: RESET_MAGIC in the host's byte stream -> reset_state until the MCU has acked it + ~0.65 ms.
    // A byte-by-byte matcher (the magic's bytes are all different, so a mismatch restarts at 0 or 1).
    logic [3:0] magic_pos;
    wire [7:0] magic_byte = RESET_MAGIC[63 - {magic_pos[2:0], 3'b000} -: 8];
    logic reset_245_ack;
    logic [19:0] reset_245_cnt;

    always_ff @(posedge clk) begin
        f_tx_rd_q <= f_tx_rd;

        if (reset || !mode245) begin
            magic_pos <= 4'd0;
            reset_state_245 <= 1'b0;
            reset_245_ack <= 1'b0;
            reset_245_cnt <= 20'd0;
        end else begin
            if (rxc_read && !magic_pos[3]) begin
                if (rxc_rdata == magic_byte) magic_pos <= magic_pos + 1'd1;
                else magic_pos <= (rxc_rdata == RESET_MAGIC[63:56]) ? 4'd1 : 4'd0;
            end
            if (!reset_state_245) begin
                if (magic_pos[3]) begin
                    magic_pos <= 4'd0;
                    reset_state_245 <= 1'b1;
                    reset_245_ack <= 1'b0;
                    reset_245_cnt <= 20'd0;
                end
            end else begin
                reset_245_cnt <= reset_245_cnt + 1'd1;
                if (usb_scb.reset_on_ack && !reset_245_ack) begin
                    reset_245_ack <= 1'b1;
                    reset_245_cnt <= 20'd0;
                end
                if ((reset_245_ack && reset_245_cnt[16]) || (&reset_245_cnt)) begin
                    reset_state_245 <= 1'b0;
                end
            end
        end
    end

endmodule
