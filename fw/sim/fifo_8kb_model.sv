// simulation model of rtl/vendor/lcmxo2/fifo_8kb.sv (Lattice FIFO8KB, 1024 bytes, data a clock after read)
module fifo_8kb (
    input clk,
    input reset,
    output empty,
    input read,
    output reg [7:0] rdata,
    output full,
    input write,
    input [7:0] wdata,
    output logic [10:0] count
);
    reg [7:0] mem [0:1023];
    reg [10:0] wp = 0, rp = 0;
    assign empty = (wp == rp);
    assign full = (wp - rp) == 11'd1024;
    always @(posedge clk) begin
        if (reset) begin wp <= 0; rp <= 0; count <= 0; end
        else begin
            if (write && !full) begin mem[wp[9:0]] <= wdata; wp <= wp + 1; end
            if (read && !empty) begin rdata <= mem[rp[9:0]]; rp <= rp + 1; end
            count <= count + (write && !full) - (read && !empty);
        end
    end
endmodule
