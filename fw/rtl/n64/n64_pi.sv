module n64_pi (
    input clk,
    input reset,

    mem_bus.controller mem_bus,
    n64_reg_bus.controller reg_bus,

    n64_scb.pi n64_scb,

    input n64_reset,
    input n64_nmi,
    input n64_pi_alel,
    input n64_pi_aleh,
    input n64_pi_read,
    input n64_pi_write,
    inout [15:0] n64_pi_ad
);

    // Control signals and input synchronization

    logic [1:0] n64_reset_ff;
    logic [1:0] n64_nmi_ff;
    logic [2:0] n64_pi_alel_ff;
    logic [2:0] n64_pi_aleh_ff;
    logic [1:0] n64_pi_read_ff;
    logic [2:0] n64_pi_write_ff;

    always_ff @(posedge clk) begin
        n64_reset_ff <= {n64_reset_ff[0], n64_reset};
        n64_nmi_ff <= {n64_nmi_ff[0], n64_nmi};
        n64_pi_aleh_ff <= {n64_pi_aleh_ff[1:0], n64_pi_aleh};
        n64_pi_alel_ff <= {n64_pi_alel_ff[1:0], n64_pi_alel};
        n64_pi_read_ff <= {n64_pi_read_ff[0], n64_pi_read};
        n64_pi_write_ff <= {n64_pi_write_ff[1:0], n64_pi_write};
    end

    logic pi_reset;
    logic pi_nmi;
    logic pi_aleh;
    logic pi_alel;
    logic pi_read;
    logic pi_write;

    always_comb begin
        pi_reset = n64_reset_ff[1];
        pi_nmi = n64_nmi_ff[1];
        pi_aleh = n64_pi_aleh_ff[2];
        pi_alel = n64_pi_alel_ff[2];
        pi_read = n64_pi_read_ff[1];
        pi_write = n64_pi_write_ff[2];
    end


    // PI bus state and event generator

    typedef enum bit [1:0] {
        PI_MODE_IDLE    = 2'b10,
        PI_MODE_HIGH    = 2'b11,
        PI_MODE_LOW     = 2'b01,
        PI_MODE_VALID   = 2'b00
    } e_pi_mode;

    typedef enum bit [1:0] {
        PORT_NONE,
        PORT_MEM,
        PORT_REG
    } e_port;

    e_pi_mode pi_mode;

    e_port read_port;
    e_port write_port;

    always_comb begin
        pi_mode = e_pi_mode'({pi_aleh, pi_alel});
    end

    logic last_reset;
    logic last_nmi;
    e_pi_mode last_pi_mode;
    logic last_read;
    logic last_write;

    always_ff @(posedge clk) begin
        last_reset <= pi_reset;
        last_nmi <= pi_nmi;
        last_pi_mode <= pi_mode;
        last_read <= pi_read;
        last_write <= pi_write;
    end

    logic aleh_op;
    logic alel_op;
    logic read_op;
    logic write_op;
    logic end_op;

    always_comb begin
        n64_scb.n64_reset = !last_reset && pi_reset;
        n64_scb.n64_nmi = !last_nmi && pi_nmi;
    end

    always_ff @(posedge clk) begin
        aleh_op <= pi_reset && (last_pi_mode != PI_MODE_HIGH) && (pi_mode == PI_MODE_HIGH);
        alel_op <= pi_reset && (last_pi_mode == PI_MODE_HIGH) && (pi_mode == PI_MODE_LOW);
        read_op <= pi_reset && (pi_mode == PI_MODE_VALID) && (read_port != PORT_NONE) && (last_read && !pi_read);
        write_op <= pi_reset && (pi_mode == PI_MODE_VALID) && (write_port != PORT_NONE) && (last_write && !pi_write);
        end_op <= pi_reset && (last_pi_mode == PI_MODE_VALID) && (pi_mode != PI_MODE_VALID);
    end


    // Input and output data sampling

    // One output enable per pin, so each packs into its pin's tristate register: the same enable timing on all 16
    // pins in every build (a single fabric register fanned out to 16 pads was placement-dependent).
    logic [15:0] n64_pi_ad_oe /* synthesis syn_preserve = 1 */;
    logic [15:0] n64_pi_ad_out;
    logic [15:0] n64_pi_dq_in;
    logic [15:0] n64_pi_dq_out;

    genvar pi_bit;
    generate
        for (pi_bit = 0; pi_bit < 16; pi_bit++) begin : pi_ad_tristate
            assign n64_pi_ad[pi_bit] = n64_pi_ad_oe[pi_bit] ? n64_pi_ad_out[pi_bit] : 1'bZ;
        end
    endgenerate

    always_ff @(posedge clk) begin
        n64_pi_ad_oe <= {16{pi_reset && (pi_mode == PI_MODE_VALID) && !pi_read && (read_port != PORT_NONE)}};   // one stage sooner: faster PI timings
        n64_pi_ad_out <= n64_pi_dq_out;
        n64_pi_dq_in <= n64_pi_ad;
    end


    // Debug: last accessed PI address

    logic [15:0] pi_debug_address_buffer;

    always_ff @(posedge clk) begin
        if (aleh_op) begin
            pi_debug_address_buffer <= n64_pi_dq_in;
        end
        if (alel_op) begin
            n64_scb.pi_debug_address <= {pi_debug_address_buffer, n64_pi_dq_in};
            n64_scb.pi_debug_rw_count <= 17'd0;
        end
        if (pi_reset && (pi_mode == PI_MODE_VALID)) begin
            if ((last_read && !pi_read) || (last_write && !pi_write)) begin
                n64_scb.pi_debug_rw_count <= n64_scb.pi_debug_rw_count + 1'd1;
                n64_scb.pi_debug_direction <= !pi_write;
            end
        end
    end


    // Address decoding
    // The decode works on its own copy of the address high half, a clock after aleh_op: a fabric register the
    // placer can put next to the range compares (n64_pi_dq_in sits in the I/O cell, far away). Same data, 10 ns later;
    // alel_op is hundreds of ns after aleh_op.
    logic aleh_op_q;
    logic [15:0] pi_addr_high /* synthesis syn_allow_retiming = 0 syn_preserve = 1 */;

    always_ff @(posedge clk) begin
        aleh_op_q <= aleh_op;
        if (aleh_op) pi_addr_high <= n64_pi_dq_in;
    end


    const bit [31:0] DDIPL_OFFSET       = 32'h03BC_0000;
    const bit [31:0] SAVE_OFFSET        = 32'h03FE_0000;
    const bit [31:0] FLASH_OFFSET       = 32'h0400_0000;
    const bit [31:0] BOOTLOADER_OFFSET  = 32'h04E0_0000;
    const bit [31:0] SHADOW_OFFSET      = 32'h04FE_0000;
    const bit [31:0] BUFFER_OFFSET      = 32'h0500_0000;

    logic [31:0] mem_offset;
    logic sram_selected;

    always_ff @(posedge clk) begin
        if (reset || !pi_reset || end_op) begin
            n64_scb.pi_sdram_active <= 1'b0;
            n64_scb.pi_flash_active <= 1'b0;
        end

        if (reset) begin
            read_port <= PORT_NONE;
            write_port <= PORT_NONE;
            sram_selected <= 1'b0;
            reg_bus.dd_select <= 1'b0;
            reg_bus.flashram_select <= 1'b0;
            reg_bus.cfg_select <= 1'b0;
        end else if (aleh_op_q) begin
            read_port <= PORT_NONE;
            write_port <= PORT_NONE;
            mem_offset <= 32'd0;
            sram_selected <= 1'b0;
            reg_bus.dd_select <= 1'b0;
            reg_bus.flashram_select <= 1'b0;
            reg_bus.cfg_select <= 1'b0;

            if (n64_scb.dd_enabled) begin
                if (pi_addr_high == 16'h0500) begin
                    read_port <= PORT_REG;
                    write_port <= PORT_REG;
                    reg_bus.dd_select <= 1'b1;
                end
            end

            if (n64_scb.ddipl_enabled) begin
                if (pi_addr_high >= 16'h0600 && pi_addr_high < 16'h0640) begin
                    read_port <= PORT_MEM;
                    write_port <= PORT_NONE;
                    mem_offset <= (-32'h0600_0000) + DDIPL_OFFSET;
                    n64_scb.pi_sdram_active <= 1'b1;
                end
            end

            if (n64_scb.flashram_enabled) begin
                if (pi_addr_high >= 16'h0800 && pi_addr_high < 16'h0802) begin
                    read_port <= PORT_REG;
                    write_port <= PORT_REG;
                    mem_offset <= (-32'h0800_0000) + SAVE_OFFSET;
                    reg_bus.flashram_select <= 1'b1;
                    if (n64_scb.flashram_read_mode) begin
                        read_port <= PORT_MEM;
                        n64_scb.pi_sdram_active <= 1'b1;
                    end
                end
            end else if (n64_scb.sram_enabled) begin
                if (n64_scb.sram_banked) begin
                    if (pi_addr_high >= 16'h0800 && pi_addr_high < 16'h0810) begin
                        if (pi_addr_high[3:2] != 2'b11 && pi_addr_high[1:0] == 2'b00) begin
                            read_port <= PORT_MEM;
                            write_port <= PORT_MEM;
                            mem_offset <= (-32'h0800_0000) - {pi_addr_high[3:2], 18'd0} + {pi_addr_high[3:2], 15'd0} + SAVE_OFFSET;
                            sram_selected <= 1'b1;
                            n64_scb.pi_sdram_active <= 1'b1;
                        end
                    end
                end else begin
                    if (pi_addr_high >= 16'h0800 && pi_addr_high < 16'h0802) begin
                        read_port <= PORT_MEM;
                        write_port <= PORT_MEM;
                        mem_offset <= (-32'h0800_0000) + SAVE_OFFSET;
                        sram_selected <= 1'b1;
                        n64_scb.pi_sdram_active <= 1'b1;
                    end
                end
            end

            // sdram-banks: domain 2 window 0x0C00_0000-0x0FFF_FFFF = the whole 64 MiB SDRAM (retail carts never use it),
            // so software can read the cart's memory on domain 2, whose timing some consoles don't floor (ModRetro M64:
            // domain 1 is held at retail speed). Writes only with ROM writes enabled, as for the ROM area.
            if (pi_addr_high >= 16'h0C00 && pi_addr_high < 16'h1000) begin
                read_port <= PORT_MEM;
                write_port <= n64_scb.rom_write_enabled ? PORT_MEM : PORT_NONE;
                mem_offset <= (-32'h0C00_0000);
                n64_scb.pi_sdram_active <= 1'b1;
            end

            if (n64_scb.bootloader_enabled) begin
                if (pi_addr_high >= 16'h1000 && pi_addr_high < 16'h101E) begin
                    read_port <= PORT_MEM;
                    write_port <= PORT_NONE;
                    mem_offset <= (-32'h1000_0000) + BOOTLOADER_OFFSET;
                    n64_scb.pi_flash_active <= 1'b1;
                end
            end else begin
                if (pi_addr_high >= 16'h1000 && pi_addr_high < 16'h1400) begin
                    read_port <= PORT_MEM;
                    write_port <= n64_scb.rom_write_enabled ? PORT_MEM : PORT_NONE;
                    mem_offset <= (-32'h1000_0000);
                    n64_scb.pi_sdram_active <= 1'b1;
                end
            end

            if (n64_scb.rom_shadow_enabled) begin
                if (pi_addr_high >= 16'h13FE && pi_addr_high < 16'h1400) begin
                    read_port <= PORT_MEM;
                    write_port <= PORT_NONE;
                    mem_offset <= (-32'h13FE_0000) + SHADOW_OFFSET;
                    n64_scb.pi_flash_active <= 1'b1;
                end
            end

            if (n64_scb.rom_extended_enabled) begin
                if (pi_addr_high >= 16'h1400 && pi_addr_high < 16'h14E0) begin
                    read_port <= PORT_MEM;
                    write_port <= PORT_NONE;
                    mem_offset <= (-32'h1400_0000) + FLASH_OFFSET;
                    n64_scb.pi_flash_active <= 1'b1;
                end
            end

            if (n64_scb.cfg_unlock) begin
                if (pi_addr_high >= 16'h1FFC && pi_addr_high < 16'h1FFE) begin
                    read_port <= PORT_MEM;
                    write_port <= PORT_NONE;
                    mem_offset <= (-32'h1FFC_0000) + SHADOW_OFFSET;
                    n64_scb.pi_flash_active <= 1'b1;
                end

                if (pi_addr_high >= 16'h1FFE && pi_addr_high < 16'h1FFF) begin
                    read_port <= PORT_MEM;
                    write_port <= PORT_MEM;
                    mem_offset <= (-32'h1FFE_0000) + BUFFER_OFFSET;
                end
            end

            if (pi_addr_high >= 16'h1FFF && pi_addr_high < 16'h2000) begin
                read_port <= n64_scb.cfg_unlock ? PORT_REG : PORT_NONE;
                write_port <= PORT_REG;
                reg_bus.cfg_select <= 1'b1;
            end
        end
    end


    // Mem bus read FIFO controller

    logic read_fifo_full;
    logic read_fifo_two_plus;
    logic read_fifo_room2;
    logic read_fifo_write;
    logic [15:0] read_fifo_wdata;

    logic read_fifo_empty;
    logic read_fifo_read;
    logic [15:0] read_fifo_rdata;

    logic read_fifo_wait;
    logic read_prefetched;
    logic read_missed;
    logic read_end;

    always_comb read_end = (read_port == PORT_MEM) && pi_read && !last_read;   // /RD rising: the word was taken

    n64_pi_fifo read_fifo_inst (
        .clk(clk),
        .reset(reset),

        .flush(reset || !pi_reset || alel_op),

        .full(read_fifo_full),
        .two_plus(read_fifo_two_plus),
        .room2(read_fifo_room2),
        .write(read_fifo_write),
        .wdata(read_fifo_wdata),

        .empty(read_fifo_empty),
        .read(read_fifo_read),
        .rdata(read_fifo_rdata)
    );

    always_ff @(posedge clk) begin
        read_fifo_read <= 1'b0;

        if (!pi_reset) begin
            n64_scb.pi_debug_fifo_flags[1:0] <= 2'b00;
        end

        if (reset || !pi_reset || alel_op) begin
            read_fifo_wait <= 1'b0;
        end

        // Prefetch: the next word is put on n64_pi_dq_out as soon as the FIFO has it and the last one was read
        // (/RD rising), so it is already on the pins when /RD falls. Before this, the word was popped only after the
        // synchronized /RD fall and reached the pins ~45-57 ns later: pwd 03 (64 ns) was the fastest clean timing.
        // A read whose word wasn't there in time (/RD rose first) still uses that word up: the word is dropped when it
        // arrives, so the rest of the burst stays in step (the old code also showed one wrong word and moved on).
        if (reset || !pi_reset || alel_op || (read_port != PORT_MEM)) begin
            read_prefetched <= 1'b0;
            read_missed <= 1'b0;
        end else begin
            if (read_op && !read_prefetched) begin
                read_fifo_wait <= 1'b1;
                n64_scb.pi_debug_fifo_flags[0] <= 1'b1;
                if (read_fifo_wait) begin
                    n64_scb.pi_debug_fifo_flags[1] <= 1'b1;
                end
            end

            if (!read_fifo_empty && !read_fifo_read && read_missed && !read_end) begin
                read_fifo_read <= 1'b1;
                read_missed <= 1'b0;
            end else if (!read_fifo_empty && !read_fifo_read && !read_missed && (!read_prefetched || read_end)) begin
                read_fifo_read <= 1'b1;
                read_prefetched <= 1'b1;
                read_fifo_wait <= 1'b0;
                n64_pi_dq_out <= read_fifo_rdata;
            end else if (read_end) begin
                read_missed <= read_missed || !read_prefetched;
                read_prefetched <= 1'b0;
            end
        end

        if (read_port == PORT_REG) begin
            if (read_op) begin
                n64_pi_dq_out <= reg_bus.rdata;
            end
        end
    end


    // Mem bus write FIFO controller

    logic write_fifo_full;
    logic write_fifo_write;
    logic [15:0] write_fifo_wdata;

    logic write_fifo_empty;
    logic write_fifo_read;
    logic [15:0] write_fifo_rdata;

    logic write_fifo_wait;

    n64_pi_fifo write_fifo_inst (
        .clk(clk),
        .reset(reset),

        .flush(reset),

        .full(write_fifo_full),
        .write(write_fifo_write),
        .wdata(write_fifo_wdata),

        .empty(write_fifo_empty),
        .read(write_fifo_read),
        .rdata(write_fifo_rdata)
    );

    always_ff @(posedge clk) begin
        write_fifo_write <= 1'b0;

        if (!pi_reset) begin
            n64_scb.pi_debug_fifo_flags[3:2] <= 2'b00;
        end

        if (reset) begin
            write_fifo_wait <= 1'b0;
        end

        if (write_port == PORT_MEM) begin
            if (write_op) begin
                if (write_fifo_full) begin
                    write_fifo_wait <= 1'b1;
                    n64_scb.pi_debug_fifo_flags[2] <= 1'b1;
                    if (write_fifo_wait) begin
                        n64_scb.pi_debug_fifo_flags[3] <= 1'b1;
                    end
                end else begin
                    write_fifo_write <= 1'b1;
                    write_fifo_wdata <= n64_pi_dq_in;
                end
            end

            if (!write_fifo_full && write_fifo_wait) begin
                write_fifo_write <= 1'b1;
                write_fifo_wait <= 1'b0;
                write_fifo_wdata <= n64_pi_dq_in;
            end
        end
    end


    // usb-overlap / sd-overlap: the arbiter may give USB (or the SD card's DMA) one SDRAM access while a PI read's prefetch FIFO is full (no N64 request
    // pending, nothing to write); combinational so it drops the moment the N64 takes a word
    always_comb begin
        // sdram-burst: USB/SD may go while 3+ words are buffered (the PI asks for 2 words once 2 slots are free): a
        // USB write granted then, even a row miss, ends before the N64 has read the words left
        n64_scb.pi_usb_ok = (read_port == PORT_MEM) && read_enabled && !read_fifo_room2 && write_fifo_empty && !mem_bus.request;
    end


    // Mem bus controller

    logic [31:0] starting_address;
    logic load_starting_address;
    logic read_enabled;
    logic first_write_op;
    logic read_stale;   // a read still in flight when a new address came: its word belongs to the old burst
    logic read_burst_left;          // sdram-burst: the 2nd ack is still to come after the next one
    logic [26:0] read_next_address;
    logic read_last_ack;

    assign read_next_address = load_starting_address ? starting_address[26:0] : mem_bus.address;
    assign read_last_ack = mem_bus.ack && !read_burst_left;

    // sdram-burst: an SDRAM read at a 2-word aligned address waits until 2 FIFO slots are free and fetches 2 at once
    logic read_burstable;
    assign read_burstable = !read_next_address[26] && !read_next_address[1];

    always_ff @(posedge clk) begin
        write_fifo_read <= 1'b0;
        load_starting_address <= 1'b0;
        n64_scb.sram_done <= 1'b0;

        if (reset || !pi_reset) begin
            mem_bus.request <= 1'b0;
            mem_bus.burst <= 1'b0;
            read_burst_left <= 1'b0;
            read_enabled <= 1'b0;
            read_stale <= 1'b0;
        end else begin
            if (alel_op && mem_bus.request && !mem_bus.write && !read_last_ack) begin
                read_stale <= 1'b1;
            end

            if (aleh_op) begin
                starting_address[31:16] <= n64_pi_dq_in;
            end

            if (alel_op) begin
                starting_address <= {starting_address[31:16], n64_pi_dq_in} + mem_offset;
                load_starting_address <= 1'b1;
                read_enabled <= 1'b1;
                first_write_op <= 1'b1;
            end

            if (load_starting_address) begin
                mem_bus.address <= starting_address;
            end

            if (!mem_bus.request) begin
                if ((write_port == PORT_MEM) && !write_fifo_empty) begin
                    mem_bus.request <= 1'b1;
                    mem_bus.burst <= 1'b0;
                    read_burst_left <= 1'b0;
                    mem_bus.write <= 1'b1;
                    mem_bus.wdata <= write_fifo_rdata;
                    write_fifo_read <= 1'b1;
                    read_enabled <= 1'b0;
                    if (first_write_op) begin
                        mem_bus.address <= starting_address;
                        first_write_op <= 1'b0;
                    end
                end else if ((read_port == PORT_MEM) && !read_fifo_full && read_enabled && (read_fifo_room2 || !read_burstable)) begin
                    mem_bus.request <= 1'b1;
                    mem_bus.write <= 1'b0;
                    // sdram-burst: 2 words in one request when the address is 2-word aligned, the target is SDRAM
                    // and the FIFO has room for both
                    mem_bus.burst <= read_burstable;
                    read_burst_left <= read_burstable;
                end
            end

            if (mem_bus.ack) begin
                if (!read_stale) begin
                    mem_bus.address[16:0] <= mem_bus.address[16:0] + 2'd2;
                end
                if (read_last_ack) begin
                    mem_bus.request <= 1'b0;
                    mem_bus.burst <= 1'b0;
                    read_stale <= 1'b0;
                end else begin
                    read_burst_left <= 1'b0;
                end
            end

            if (end_op) begin
                read_enabled <= 1'b0;
                n64_scb.sram_done <= sram_selected && !first_write_op;
            end
        end
    end

    always_comb begin
        read_fifo_write = !mem_bus.write && mem_bus.ack && !read_stale;   // a stale word is dropped
        read_fifo_wdata = mem_bus.rdata;
        mem_bus.wmask = 2'b11;
    end


    // Reg bus controller

    logic reg_bus_address_increment;

    always_ff @(posedge clk) begin
        reg_bus_address_increment <= read_op || write_op;

        if (aleh_op) begin
            reg_bus.address[16] <= n64_pi_dq_in[0];
        end

        if (alel_op) begin
            reg_bus.address[15:0] <= n64_pi_dq_in;
        end

        if (reg_bus_address_increment) begin
            reg_bus.address <= reg_bus.address + 2'd2;
        end

        reg_bus.read <= read_op && (read_port == PORT_REG);
        reg_bus.write <= write_op && (write_port == PORT_REG);
        reg_bus.wdata <= n64_pi_dq_in;
    end

endmodule
