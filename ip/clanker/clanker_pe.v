`timescale 1ns / 1ps
`default_nettype none

// One processing element of the systolic array: multiply what flows past, keep the sum,
// and hand the operands on to the right (A) and down (B) one cycle later.
module clanker_pe (
    input  wire               clk,
    input  wire               clear,
    input  wire signed [7:0]  a_in,
    input  wire signed [7:0]  b_in,
    output reg  signed [7:0]  a_out,
    output reg  signed [7:0]  b_out,
    output reg  signed [31:0] acc
);
    always @(posedge clk) begin
        if (clear) begin
            a_out <= 8'sd0;
            b_out <= 8'sd0;
            acc   <= 32'sd0;
        end else begin
            a_out <= a_in;
            b_out <= b_in;
            acc   <= acc + a_in * b_in;
        end
    end
endmodule

`default_nettype wire
