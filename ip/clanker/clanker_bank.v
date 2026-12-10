`timescale 1ns / 1ps
`default_nettype none

// Operand memory for one row of A (or one column of B): KMAX int8 values.
// The host writes 32-bit words (four elements, little-endian, byte strobes honoured);
// the array side reads one element per cycle, one cycle after the index is presented.
module clanker_bank #(
    parameter KMAX = 256
) (
    input  wire                    clk,
    input  wire [$clog2(KMAX)-3:0] waddr,      // word address
    input  wire [31:0]             wdata,
    input  wire [3:0]              wstrb,
    input  wire [$clog2(KMAX)-1:0] rindex,     // element index
    output wire [7:0]              rdata
);
    reg [31:0] mem [0:KMAX/4-1];
    reg [31:0] word;
    reg [1:0]  lane;

    integer n;
    initial for (n = 0; n < KMAX / 4; n = n + 1) mem[n] = 32'd0;

    always @(posedge clk) begin
        if (wstrb[0]) mem[waddr][7:0]   <= wdata[7:0];
        if (wstrb[1]) mem[waddr][15:8]  <= wdata[15:8];
        if (wstrb[2]) mem[waddr][23:16] <= wdata[23:16];
        if (wstrb[3]) mem[waddr][31:24] <= wdata[31:24];
        word <= mem[rindex[$clog2(KMAX)-1:2]];
        lane <= rindex[1:0];
    end

    assign rdata = word[8*lane +: 8];
endmodule

`default_nettype wire
