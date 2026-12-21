`timescale 1ns / 1ps
`default_nettype none

// Machine timer: mtime counts clock cycles, irq is high while mtime >= mtimecmp.
//   +0x0 mtime low    +0x4 mtime high      (read-only here)
//   +0x8 mtimecmp low +0xC mtimecmp high   (reset to all ones, so no interrupt until it is set)
// Reads answer one cycle after the request, like every other slave on the bus.
module bzbz_timer (
    input  wire        clk,
    input  wire        rst,
    input  wire        sel,
    input  wire [1:0]  addr,          // word index
    input  wire [31:0] wdata,
    input  wire        we,
    output reg  [31:0] rdata,
    output reg         irq
);
    reg [63:0] mtime, mtimecmp;

    always @(posedge clk) begin
        if (rst) begin
            mtime    <= 64'd0;
            mtimecmp <= {64{1'b1}};
            irq      <= 1'b0;
        end else begin
            mtime <= mtime + 64'd1;
            if (sel && we && addr == 2'd2) mtimecmp[31:0]  <= wdata;
            if (sel && we && addr == 2'd3) mtimecmp[63:32] <= wdata;
            irq <= mtime >= mtimecmp;       // registered: keeps the 64-bit compare off the core's paths
        end
        case (addr)
            2'd0:    rdata <= mtime[31:0];
            2'd1:    rdata <= mtime[63:32];
            2'd2:    rdata <= mtimecmp[31:0];
            default: rdata <= mtimecmp[63:32];
        endcase
    end
endmodule

`default_nettype wire
