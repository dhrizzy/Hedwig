`timescale 1ns / 1ps
`default_nettype none

// Unified program/data memory: port I fetches instructions, port D serves loads and stores.
// Both ports read synchronously (one cycle), which is exactly what the core expects and lets
// synthesis put the array in block RAM.
module bzbz_ram #(
    parameter WORDS = 8192,              // 32 KiB
    parameter INIT  = ""                 // optional $readmemh image
) (
    input  wire        clk,
    input  wire [31:0] i_addr,
    output reg  [31:0] i_rdata,
    input  wire [31:0] d_addr,
    input  wire [31:0] d_wdata,
    input  wire [3:0]  d_wstrb,
    output reg  [31:0] d_rdata
);
    localparam AW = $clog2(WORDS);

    reg [31:0] mem [0:WORDS-1];
    initial if (INIT != "") $readmemh(INIT, mem);

    wire [AW-1:0] iw = i_addr[AW+1:2];
    wire [AW-1:0] dw = d_addr[AW+1:2];

    always @(posedge clk) begin
        i_rdata <= mem[iw];
        d_rdata <= mem[dw];
        if (d_wstrb[0]) mem[dw][7:0]   <= d_wdata[7:0];
        if (d_wstrb[1]) mem[dw][15:8]  <= d_wdata[15:8];
        if (d_wstrb[2]) mem[dw][23:16] <= d_wdata[23:16];
        if (d_wstrb[3]) mem[dw][31:24] <= d_wdata[31:24];
    end
endmodule

`default_nettype wire
