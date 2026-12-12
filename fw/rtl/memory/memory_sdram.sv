module memory_sdram (
    input clk,
    input reset,

    mem_bus.memory mem_bus,

    output logic sdram_cs,
    output logic sdram_ras,
    output logic sdram_cas,
    output logic sdram_we,
    output logic [1:0] sdram_ba,
    output logic [12:0] sdram_a,
    output logic [1:0] sdram_dqm,
    inout [15:0] sdram_dq
);

    // in Hz
    localparam real FREQUENCY = 100_000_000.0;

    // in clocks
    localparam bit [2:0] CAS_LATENCY = 3'd2;

    // in nanoseconds
    localparam real T_INIT = 100_000.0;
    localparam real T_MRD = 14.0;
    localparam real T_RAS = 37.0;
    localparam real T_RC = 60.0;
    localparam real T_RCD = 15.0;
    // sdram-burst: 7.75 us (775 cycles), was 7_812.5 (rounded up to 782 cycles = 7.82 us, a hair over 64 ms / 8192):
    // the refresh can wait for a row hit or a 4-word burst and still stay under 7.9 us between refreshes
    localparam real T_REF = 7_750.0;
    localparam real T_RP = 15.0;

    localparam real T_CLK = (1.0 / FREQUENCY) * 1_000_000_000.0;

    const bit [13:0] C_INIT = 14'(int'($ceil(T_INIT / T_CLK)));
    const bit [4:0] C_MRD = 5'(int'($ceil(T_MRD / T_CLK)));
    const bit [2:0] C_RAS = 3'(int'($ceil(T_RAS / T_CLK)));
    const bit [4:0] C_RC = 5'(int'($ceil(T_RC / T_CLK)));
    const bit [4:0] C_RCD = 5'(int'($ceil(T_RCD / T_CLK)));
    const bit [13:0] C_REF = 14'(int'($ceil(T_REF / T_CLK)));
    const bit [4:0] C_RP = 5'(int'($ceil(T_RP / T_CLK)));

    const bit [4:0] INIT_PRECHARGE = 5'd0;
    const bit [4:0] INIT_REFRESH_1 = INIT_PRECHARGE + C_RP;
    const bit [4:0] INIT_REFRESH_2 = INIT_REFRESH_1 + C_RC;
    const bit [4:0] INIT_MODE_REG = INIT_REFRESH_2 + C_RC;
    const bit [4:0] INIT_DONE = INIT_MODE_REG + C_MRD;

    // /CS, /RAS, /CAS, /WE
    typedef enum bit [3:0] {
        CMD_DESL    = 4'b1111,
        CMD_NOP     = 4'b0111,
        CMD_READ    = 4'b0101,
        CMD_WRITE   = 4'b0100,
        CMD_ACT     = 4'b0011,
        CMD_PRE     = 4'b0010,
        CMD_REF     = 4'b0001,
        CMD_MRS     = 4'b0000
    } e_sdram_cmd;

    e_sdram_cmd sdram_next_cmd;
    logic [15:0] sdram_dq_input;
    logic [15:0] sdram_dq_output;
    logic sdram_dq_output_enable;

    // sdram-banks: each of the 4 banks keeps its own row open (was: one row for the whole chip, closed with a
    // precharge-all on every switch), so the N64's PI reads and the USB / SD writes in different banks stop closing
    // each other's rows. Bank = address[25:24] (16 MiB each), row = address[23:11], column = address[10:1].
    logic [1:0] request_bank;
    logic [12:0] request_row;
    logic [3:0] bank_open /* synthesis syn_allow_retiming = 0 syn_preserve = 1 */;
    logic [12:0] bank_row [4];
    logic [2:0] bank_ras_counter [4];
    logic [3:0] bank_ras_valid;     // tRAS met since the bank's ACT: it may be precharged
    logic request_bank_hit;         // the request's bank is open on the request's row
    logic precharge_all;            // CMD_PRE closes every bank (refresh) instead of the request's bank
    logic column_low;               // column[0] of a READ / WRITE: the address's, or the 2nd word of a burst

    always_ff @(posedge clk) begin
        {sdram_cs, sdram_ras, sdram_cas, sdram_we} <= 4'(sdram_next_cmd);
        sdram_dqm <= 2'b00;
        sdram_dq_input <= sdram_dq;
        sdram_dq_output <= mem_bus.wdata;
        sdram_dq_output_enable <= 1'b0;

        if (sdram_next_cmd == CMD_WRITE) begin
            sdram_dqm <= ~mem_bus.wmask;
            sdram_dq_output_enable <= 1'b1;
        end
    end

    assign sdram_dq = sdram_dq_output_enable ? sdram_dq_output : 16'hZZZZ;

    always_comb begin
        mem_bus.rdata = sdram_dq_input;
        request_bank = mem_bus.address[25:24];
        request_row = mem_bus.address[23:11];
        request_bank_hit = bank_open[request_bank] && (bank_row[request_bank] == request_row);
    end

    typedef enum bit [3:0] {
        S_POWERUP,
        S_INIT,
        S_IDLE,         // ready: any banks may be open
        S_ACTIVATING,
        S_BUSY,
        S_PRECHARGE,
        S_REFRESH,
        S_BURST,        // sdram-burst: the READ of column +1 on the open row, right after the first; 2 acks
        S_PREALL        // sdram-burst v4: the refresh's precharge-all (its own state: A10 = 1 comes from a register)
    } e_state;

    e_state state /* synthesis syn_allow_retiming = 0 syn_preserve = 1 */;
    e_state next_state;

    always_ff @(posedge clk) begin
        if (reset) begin
            state <= S_POWERUP;
        end else begin
            state <= next_state;
        end
    end

    logic [13:0] refresh_counter;
    logic [4:0] wait_counter;
    logic powerup_done;
    logic pending_refresh /* synthesis syn_allow_retiming = 0 syn_preserve = 1 */;
    logic [3:0] refresh_defer;     // cycles the pending refresh has waited for row hits (at most 15)

    always_ff @(posedge clk) begin
        refresh_counter <= refresh_counter + 1'd1;

        if (refresh_counter == C_INIT) begin
            refresh_counter <= 14'd0;
            powerup_done <= 1'b1;
        end

        if (powerup_done && refresh_counter == C_REF - 14'd1) begin
            refresh_counter <= 14'd0;
            pending_refresh <= 1'b1;
        end

        if (!pending_refresh) begin
            refresh_defer <= 4'd0;
        end else if (refresh_defer != 4'hF) begin
            refresh_defer <= refresh_defer + 1'd1;
        end

        if (sdram_next_cmd == CMD_REF) begin
            pending_refresh <= 1'b0;
        end

        if (reset) begin
            refresh_counter <= 14'd0;
            powerup_done <= 1'b0;
            pending_refresh <= 1'b0;
        end

        wait_counter <= wait_counter + 1'd1;

        if (state != next_state) begin
            wait_counter <= 5'd0;
        end

        for (int b = 0; b < 4; b++) begin
            if (bank_ras_counter[b] != 3'd7) begin
                bank_ras_counter[b] <= bank_ras_counter[b] + 1'd1;
            end
            if (bank_ras_counter[b] >= C_RAS - 2'd2) begin
                bank_ras_valid[b] <= 1'b1;
            end
        end

        if (sdram_next_cmd == CMD_ACT) begin
            bank_open[request_bank] <= 1'b1;
            bank_row[request_bank] <= request_row;
            bank_ras_counter[request_bank] <= 3'd0;
            bank_ras_valid[request_bank] <= 1'b0;
        end

        if (sdram_next_cmd == CMD_PRE) begin
            if (precharge_all) begin
                bank_open <= 4'b0000;
            end else begin
                bank_open[request_bank] <= 1'b0;
            end
        end

        if (reset) begin
            bank_open <= 4'b0000;
            bank_ras_valid <= 4'b0000;
            for (int b = 0; b < 4; b++) bank_ras_counter[b] <= 3'd0;
        end
    end

    always_ff @(posedge clk) begin
        // sdram-burst v4: BA / A don't wait for the command decision (the bank-hit compare and the state machine): they
        // only matter for ACT, READ / WRITE, PRE and MRS, and each of those is told apart by cheap, early signals.
        //  - init (S_INIT): the MRS word; A10 = 1 except at the MRS step (the init PRE closes all banks)
        //  - the request's bank closed: the row (only an ACT can follow)
        //  - S_PREALL: A10 = 1 (the refresh's precharge-all)
        //  - else: the column, A10 = 0 (READ / WRITE without auto precharge, PRE of the bank in BA)
        if (state == S_INIT) begin
            {sdram_ba, sdram_a} <= {
                2'b00,          // [BA1:BA0] Reserved = 0
                2'b00,          // [A12:A11] Reserved = 0
                (wait_counter != INIT_MODE_REG),    // [A10] Reserved = 0 for MRS; 1 = all banks for the init PRE
                1'b0,           // [A9] Write Burst Mode = Programmed Burst Length
                2'b00,          // [A8:A7] Operating Mode = Standard Operation
                CAS_LATENCY,    // [A6:A4] Latency Mode = 2
                1'b0,           // [A3] Burst Type = Sequential
                3'b000          // [A2:A0] Burst Length = 1
            };
        end else if (state == S_PREALL) begin
            {sdram_ba, sdram_a} <= {2'b00, 2'b00, 1'b1, 10'd0};    // A10 = 1: all banks
        end else if (!bank_open[request_bank]) begin
            {sdram_ba, sdram_a} <= mem_bus.address[25:11];
        end else begin
            {sdram_ba, sdram_a} <= {mem_bus.address[25:24], 3'b000, mem_bus.address[10:2], column_low};
        end
    end

    logic [(CAS_LATENCY):0] read_cmd_ack_delay;

    always_ff @(posedge clk) begin
        mem_bus.ack <= 1'b0;

        read_cmd_ack_delay <= {sdram_next_cmd == CMD_READ, read_cmd_ack_delay[(CAS_LATENCY):1]};

        if (sdram_next_cmd == CMD_WRITE || read_cmd_ack_delay[0]) begin
            mem_bus.ack <= 1'b1;
        end
    end

    always_comb begin
        sdram_next_cmd = CMD_NOP;
        next_state = state;
        precharge_all = 1'b0;
        column_low = (state == S_BURST) || mem_bus.address[1];

        case (state)
            S_POWERUP: begin
                sdram_next_cmd = CMD_DESL;
                if (powerup_done) begin
                    next_state = S_INIT;
                end
            end

            S_INIT: begin
                if (wait_counter == INIT_PRECHARGE) begin
                    sdram_next_cmd = CMD_PRE;
                    precharge_all = 1'b1;
                end
                if (wait_counter == INIT_REFRESH_1 || wait_counter == INIT_REFRESH_2) begin
                    sdram_next_cmd = CMD_REF;
                end
                if (wait_counter == INIT_MODE_REG) begin
                    sdram_next_cmd = CMD_MRS;
                end
                if (wait_counter == INIT_DONE) begin
                    next_state = S_IDLE;
                end
            end

            S_IDLE: begin
                // A due refresh lets row hits go first for up to 15 cycles (a hit right after an ACT would otherwise wait
                // out the whole precharge-all + refresh), never longer: refresh can't be starved.
                if (pending_refresh && !(mem_bus.request && request_bank_hit && refresh_defer != 4'hF)) begin
                    if (bank_open == 4'b0000) begin
                        next_state = S_REFRESH;
                        sdram_next_cmd = CMD_REF;
                    end else begin
                        next_state = S_PREALL;
                    end
                end else if (mem_bus.request) begin
                    if (request_bank_hit) begin
                        next_state = mem_bus.burst ? S_BURST : S_BUSY;    // the arbiter sets burst on reads only
                        sdram_next_cmd = mem_bus.write ? CMD_WRITE : CMD_READ;
                    end else if (bank_open[request_bank]) begin
                        if (bank_ras_valid[request_bank]) begin
                            next_state = S_PRECHARGE;
                            sdram_next_cmd = CMD_PRE;
                        end
                    end else begin
                        next_state = S_ACTIVATING;
                        sdram_next_cmd = CMD_ACT;
                    end
                end
            end

            S_ACTIVATING: begin
                if (wait_counter == C_RCD - 5'd2) begin
                    next_state = S_IDLE;
                end
            end

            S_BUSY: begin
                if (mem_bus.ack) begin
                    next_state = S_IDLE;
                end
            end

            S_BURST: begin
                if (wait_counter == 5'd0) begin
                    sdram_next_cmd = CMD_READ;      // column +1 (column_low)
                end
                if (wait_counter == 5'd2 + 5'(CAS_LATENCY)) begin
                    next_state = S_IDLE;            // the 2nd word's ack is out this cycle (request drops with it)
                end
            end

            S_PREALL: begin
                if ((bank_ras_valid | ~bank_open) == 4'b1111) begin
                    next_state = S_PRECHARGE;
                    sdram_next_cmd = CMD_PRE;
                    precharge_all = 1'b1;
                end
            end

            S_PRECHARGE: begin
                if (wait_counter == C_RP - 5'd2) begin
                    next_state = S_IDLE;
                end
            end

            S_REFRESH: begin
                if (wait_counter == C_RC - 5'd2) begin
                    next_state = S_IDLE;
                end
            end

            default: begin
                next_state = S_IDLE;
            end
        endcase
    end

endmodule
