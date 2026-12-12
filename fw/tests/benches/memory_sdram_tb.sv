// memory_sdram against a checking SDRAM model (4 banks, CAS 2, 100 MHz): every command is checked against the chip's
// rules (an ACT only on a closed bank, READ / WRITE only on the open row, tRCD, tRAS, tRP, tRC, tRRD, tWR, refresh only
// with every bank closed, refresh rate) and every read against a reference copy of the memory. Traffic: phases of
// random accesses, two interleaved sequential streams in different banks (the PI reading while USB writes) and in the
// same bank, then a cycle count for the interleaved streams (the reason for per-bank rows).
module memory_sdram_tb;

    logic clk;
    logic reset;

    mem_bus mem_bus ();

    logic sdram_cs, sdram_ras, sdram_cas, sdram_we;
    logic [1:0] sdram_ba;
    logic [12:0] sdram_a;
    logic [1:0] sdram_dqm;
    wire [15:0] sdram_dq;

    memory_sdram memory_sdram (
        .clk(clk),
        .reset(reset),
        .mem_bus(mem_bus),
        .sdram_cs(sdram_cs),
        .sdram_ras(sdram_ras),
        .sdram_cas(sdram_cas),
        .sdram_we(sdram_we),
        .sdram_ba(sdram_ba),
        .sdram_a(sdram_a),
        .sdram_dqm(sdram_dqm),
        .sdram_dq(sdram_dq)
    );

    initial begin
        clk = 1'b0;
        forever #0.5 clk = ~clk;    // 10 ns
    end

    // ---- SDRAM model ------------------------------------------------------------------------------------------------
    localparam int T_RCD = 2, T_RAS = 4, T_RP = 2, T_RC = 6, T_RRD = 2, T_WR = 2, T_RFC = 6, CAS = 2;
    localparam longint MAX_REF_GAP = 790;  // cycles: 8192 refreshes / 64 ms = one per 781 (7.8 us), small slack

    longint cyc;
    int errors;
    bit open_b [4];
    logic [12:0] row_b [4];
    longint t_act [4], t_pre [4], t_wr [4];
    longint t_last_act, t_ref, t_last_ref;
    logic [15:0] mem [bit [24:0]];   // {bank, row, column} -> word; unwritten = hash

    function automatic logic [15:0] init_word(bit [24:0] a);
        return 16'(a * 32'h9E37 ^ (a >> 7) ^ 16'h5A5A);
    endfunction

    function automatic logic [15:0] mem_read(bit [24:0] a);
        return mem.exists(a) ? mem[a] : init_word(a);
    endfunction

    logic [15:0] dq_out;
    logic dq_oe;
    logic [15:0] rd_pipe [CAS + 1];
    logic [CAS:0] rd_valid;
    assign sdram_dq = dq_oe ? dq_out : 16'hZZZZ;

    task automatic fail(string s);
        errors++;
        if (errors <= 20) $display("[%0d] SDRAM RULE: %s", cyc, s);
    endtask

    initial begin
        cyc = 0; errors = 0; t_last_act = -100; t_ref = -100; t_last_ref = 0; rd_valid = '0; dq_oe = 1'b0;
        for (int b = 0; b < 4; b++) begin open_b[b] = 0; t_act[b] = -100; t_pre[b] = -100; t_wr[b] = -100; end
    end

    always @(posedge clk) begin
        automatic logic [3:0] cmd = {sdram_cs, sdram_ras, sdram_cas, sdram_we};
        automatic int b = int'(sdram_ba);
        cyc <= cyc + 1;

        // read data: valid on the bus CAS cycles after the READ was sampled
        rd_valid <= {1'b0, rd_valid[CAS:1]};
        for (int i = 0; i < CAS; i++) rd_pipe[i] <= rd_pipe[i + 1];
        dq_oe <= rd_valid[CAS];   // READ sampled at edge k: driven after k + 1, the controller samples it at k + 2
        dq_out <= rd_pipe[CAS];

        if (!reset) case (cmd)
            4'b0011: begin  // ACT
                if (open_b[b]) fail($sformatf("ACT on open bank %0d", b));
                if (cyc - t_pre[b] < T_RP) fail($sformatf("tRP bank %0d (%0d)", b, cyc - t_pre[b]));
                if (cyc - t_act[b] < T_RC) fail($sformatf("tRC bank %0d (%0d)", b, cyc - t_act[b]));
                if (cyc - t_last_act < T_RRD) fail($sformatf("tRRD (%0d)", cyc - t_last_act));
                if (cyc - t_ref < T_RFC) fail($sformatf("tRFC (%0d)", cyc - t_ref));
                open_b[b] = 1; row_b[b] = sdram_a; t_act[b] = cyc; t_last_act = cyc;
            end
            4'b0101, 4'b0100: begin  // READ / WRITE
                if (!open_b[b]) fail($sformatf("%s on closed bank %0d", cmd == 4'b0101 ? "READ" : "WRITE", b));
                else if (cyc - t_act[b] < T_RCD) fail($sformatf("tRCD bank %0d (%0d)", b, cyc - t_act[b]));
                if (sdram_a[10]) fail("auto precharge set");
                if (cmd == 4'b0101) begin
                    rd_pipe[CAS] <= mem_read({sdram_ba, row_b[b], sdram_a[9:0]});
                    rd_valid[CAS] <= 1'b1;
                end else begin
                    automatic bit [24:0] a = {sdram_ba, row_b[b], sdram_a[9:0]};
                    automatic logic [15:0] w = mem_read(a);
                    if (!sdram_dqm[0]) w[7:0] = sdram_dq[7:0];
                    if (!sdram_dqm[1]) w[15:8] = sdram_dq[15:8];
                    mem[a] = w;
                    t_wr[b] = cyc;
                end
            end
            4'b0010: begin  // PRE
                for (int k = 0; k < 4; k++) if (sdram_a[10] || k == b) begin
                    if (open_b[k]) begin
                        if (cyc - t_act[k] < T_RAS) fail($sformatf("tRAS bank %0d (%0d)", k, cyc - t_act[k]));
                        if (cyc - t_wr[k] < T_WR) fail($sformatf("tWR bank %0d (%0d)", k, cyc - t_wr[k]));
                    end
                    open_b[k] = 0; t_pre[k] = cyc;
                end
            end
            4'b0001: begin  // REF
                for (int k = 0; k < 4; k++) begin
                    if (open_b[k]) fail($sformatf("REF with bank %0d open", k));
                    if (cyc - t_pre[k] < T_RP) fail($sformatf("tRP before REF bank %0d", k));
                end
                if (cyc - t_ref < T_RFC) fail("REF too soon after REF");
                if (t_last_ref > 0 && cyc - t_last_ref > MAX_REF_GAP) fail($sformatf("refresh gap %0d", cyc - t_last_ref));
                t_ref = cyc; t_last_ref = cyc;
            end
            default: begin end
        endcase
    end

    // ---- traffic ------------------------------------------------------------------------------------------------------
    logic [15:0] ref_mem [bit [24:0]];
    int reads, writes, bad_reads;

    function automatic bit [24:0] word_addr(logic [26:0] byte_addr);
        // controller mapping: bank [25:24], row [23:11], column [10:1]
        return {byte_addr[25:24], byte_addr[23:11], byte_addr[10:1]};
    endfunction

    task automatic access(bit wr, logic [26:0] addr, logic [15:0] data, logic [1:0] wmask);
        automatic bit [24:0] a = word_addr(addr);
        mem_bus.request <= 1'b1;
        mem_bus.write <= wr;
        mem_bus.address <= addr;
        mem_bus.wdata <= data;
        mem_bus.wmask <= wmask;
        do @(posedge clk); while (!mem_bus.ack);
        if (wr) begin
            automatic logic [15:0] w = ref_mem.exists(a) ? ref_mem[a] : init_word(a);
            if (wmask[0]) w[7:0] = data[7:0];
            if (wmask[1]) w[15:8] = data[15:8];
            ref_mem[a] = w;
            writes++;
        end else begin
            automatic logic [15:0] exp = ref_mem.exists(a) ? ref_mem[a] : init_word(a);
            reads++;
            if (mem_bus.rdata !== exp) begin
                bad_reads++;
                if (bad_reads <= 10) $display("[%0d] BAD READ %07h: got %04h expected %04h", cyc, addr, mem_bus.rdata, exp);
            end
        end
        mem_bus.request <= 1'b0;
        @(posedge clk);
    endtask

    longint t0;
    int seed;

    initial begin
        reads = 0; writes = 0; bad_reads = 0; seed = 64;
        mem_bus.request = 1'b0; mem_bus.write = 1'b0; mem_bus.address = '0; mem_bus.wdata = '0; mem_bus.wmask = 2'b11;
        reset = 1'b1;
        repeat (4) @(posedge clk);
        reset = 1'b0;
        repeat (10010) @(posedge clk);     // power-up wait (100 us) + init

        // 1. random reads and writes anywhere (bank, row, column, byte masks)
        for (int i = 0; i < 20000; i++) begin
            automatic logic [26:0] a = {1'b0, 26'($urandom(seed + i)) & 26'h3FF_FFFE};
            if (i % 3 == 0) a = {1'b0, 2'($urandom), 13'($urandom % 8), 10'($urandom), 1'b0};   // few rows: hits
            access($urandom % 2, a, 16'($urandom), ($urandom % 4 == 0) ? 2'($urandom % 3 + 1) : 2'b11);
        end
        $display("random phase: %0d reads, %0d writes, %0d bad reads, %0d rule errors", reads, writes, bad_reads, errors);

        // 2. the streaming pattern: PI reads slot A (bank 3) while USB writes slot B (bank 2), interleaved word by word
        t0 = cyc;
        for (int i = 0; i < 8192; i++) begin
            access(1'b1, 27'h200_0000 + 27'(i * 2), 16'(i * 7 + 3), 2'b11);   // USB write, bank 2
            access(1'b0, 27'h3FE_0000 + 27'(i * 2), 16'h0, 2'b11);           // PI read, bank 3
        end
        $display("interleaved streams, different banks: %0d cycles for 16384 accesses (%.2f / access)", cyc - t0,
            real'(cyc - t0) / 16384.0);

        // 3. the same in one bank, different rows (no gain expected: must stay correct)
        t0 = cyc;
        for (int i = 0; i < 4096; i++) begin
            access(1'b1, 27'h210_0000 + 27'(i * 2), 16'(i * 5 + 1), 2'b11);
            access(1'b0, 27'h200_0000 + 27'(i * 2), 16'h0, 2'b11);
        end
        $display("interleaved streams, same bank: %0d cycles for 8192 accesses (%.2f / access)", cyc - t0,
            real'(cyc - t0) / 8192.0);

        // 4. read back everything written in phase 2 and 3
        for (int i = 0; i < 8192; i++) access(1'b0, 27'h200_0000 + 27'(i * 2), 16'h0, 2'b11);
        for (int i = 0; i < 4096; i++) access(1'b0, 27'h210_0000 + 27'(i * 2), 16'h0, 2'b11);

        // 5. idle long enough for several refreshes with banks left open, then more random traffic
        repeat (5000) @(posedge clk);
        for (int i = 0; i < 5000; i++)
            access($urandom % 2, {1'b0, 26'($urandom) & 26'h3FF_FFFE}, 16'($urandom), 2'b11);

        $display("TOTAL: %0d reads, %0d writes, %0d bad reads, %0d SDRAM rule errors", reads, writes, bad_reads, errors);
        if (bad_reads == 0 && errors == 0) $display("PASS"); else $display("FAIL");
        $finish;
    end

endmodule
