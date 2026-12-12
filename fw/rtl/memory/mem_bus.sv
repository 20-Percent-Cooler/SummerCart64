interface mem_bus ();

    logic request;
    logic burst;        // sdram-burst: a read of 2 words (address 2-word aligned, SDRAM only): 2 acks, one per word
    logic ack;
    logic write;
    logic [1:0] wmask;
    logic [26:0] address;
    logic [15:0] rdata;
    logic [15:0] wdata;

    modport controller (
        output request,
        output burst,
        input ack,
        output write,
        output wmask,
        output address,
        input rdata,
        output wdata
    );

    modport memory (
        input request,
        input burst,
        output ack,
        input write,
        input wmask,
        input address,
        output rdata,
        input wdata
    );

endinterface
