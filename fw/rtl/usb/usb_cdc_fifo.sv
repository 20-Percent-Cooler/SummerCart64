// Small dual-clock byte FIFO (gray-coded pointers, distributed RAM): bridges the FT232H's 60 MHz sync FIFO clock
// and the 100 MHz system clock. Show-ahead: rdata is the head while !empty, rdata_next the entry after it.
module usb_cdc_fifo #(
    parameter AW = 5                            // 2^AW entries
) (
    input wclk,
    input wrst,
    input write,
    input [7:0] wdata,
    output logic [AW:0] wfree,                  // free entries as the write side sees them (conservative)

    input rclk,
    input rrst,
    input read,
    output [7:0] rdata,
    output [7:0] rdata_next,
    output logic [AW:0] ravail                  // entries as the read side sees them (conservative)
);

    localparam DEPTH = 1 << AW;

    logic [7:0] mem [0:DEPTH-1];

    function automatic [AW:0] bin2gray(input [AW:0] b);
        bin2gray = b ^ (b >> 1);
    endfunction

    function automatic [AW:0] gray2bin(input [AW:0] g);
        integer i;
        begin
            gray2bin[AW] = g[AW];
            for (i = AW - 1; i >= 0; i = i - 1) gray2bin[i] = gray2bin[i + 1] ^ g[i];
        end
    endfunction

    logic [AW:0] wptr, wptr_gray;
    logic [AW:0] rptr, rptr_gray;

    // write side
    logic [AW:0] rptr_gray_w1, rptr_gray_w2;
    wire [AW:0] rptr_w = gray2bin(rptr_gray_w2);

    always_ff @(posedge wclk) begin
        if (write) mem[wptr[AW-1:0]] <= wdata;
    end

    always_ff @(posedge wclk) begin
        if (wrst) begin
            wptr <= '0;
            wptr_gray <= '0;
            rptr_gray_w1 <= '0;
            rptr_gray_w2 <= '0;
        end else begin
            rptr_gray_w1 <= rptr_gray;
            rptr_gray_w2 <= rptr_gray_w1;
            if (write) begin
                wptr <= wptr + 1'd1;
                wptr_gray <= bin2gray(wptr + 1'd1);
            end
        end
    end

    assign wfree = DEPTH[AW:0] - (wptr - rptr_w);

    // read side
    logic [AW:0] wptr_gray_r1, wptr_gray_r2;
    wire [AW:0] wptr_r = gray2bin(wptr_gray_r2);

    always_ff @(posedge rclk) begin
        if (rrst) begin
            rptr <= '0;
            rptr_gray <= '0;
            wptr_gray_r1 <= '0;
            wptr_gray_r2 <= '0;
        end else begin
            wptr_gray_r1 <= wptr_gray;
            wptr_gray_r2 <= wptr_gray_r1;
            if (read) begin
                rptr <= rptr + 1'd1;
                rptr_gray <= bin2gray(rptr + 1'd1);
            end
        end
    end

    wire [AW-1:0] rnext = rptr[AW-1:0] + 1'd1;
    assign ravail = wptr_r - rptr;
    assign rdata = mem[rptr[AW-1:0]];
    assign rdata_next = mem[rnext];

endmodule
