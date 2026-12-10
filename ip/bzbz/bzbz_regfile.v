`timescale 1ns / 1ps
`default_nettype none

// 31 x 32-bit registers (x0 is hard-wired to zero). Reads see a write from the same cycle,
// so the writeback stage never has to stall the decode stage.
module bzbz_regfile (
    input  wire        clk,
    input  wire        we,
    input  wire [4:0]  waddr,
    input  wire [31:0] wdata,
    input  wire [4:0]  raddr1,
    input  wire [4:0]  raddr2,
    output wire [31:0] rdata1,
    output wire [31:0] rdata2
);
    reg [31:0] regs [1:31];

    integer i;
    initial for (i = 1; i < 32; i = i + 1) regs[i] = 32'd0;

    always @(posedge clk)
        if (we && waddr != 5'd0)
            regs[waddr] <= wdata;

    assign rdata1 = (raddr1 == 5'd0) ? 32'd0 :
                    (we && waddr == raddr1) ? wdata : regs[raddr1];
    assign rdata2 = (raddr2 == 5'd0) ? 32'd0 :
                    (we && waddr == raddr2) ? wdata : regs[raddr2];
endmodule

`default_nettype wire
