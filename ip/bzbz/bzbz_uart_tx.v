`timescale 1ns / 1ps
`default_nettype none

// 8N1 transmitter. Write a byte with `send` while `busy` is low.
module bzbz_uart_tx #(
    parameter CLK_HZ = 25_000_000,
    parameter BAUD   = 115_200
) (
    input  wire       clk,
    input  wire       rst,
    input  wire       send,
    input  wire [7:0] data,
    output wire       busy,
    output wire       tx
);
    localparam DIV = (CLK_HZ + BAUD / 2) / BAUD;

    reg [9:0]  frame;   // {stop, data, start}, shifted out LSB first
    reg [3:0]  bits_left;
    reg [$clog2(DIV)-1:0] tick;

    assign busy = bits_left != 4'd0;
    assign tx   = busy ? frame[0] : 1'b1;

    always @(posedge clk) begin
        if (rst) begin
            bits_left <= 4'd0;
        end else if (!busy) begin
            if (send) begin
                frame     <= {1'b1, data, 1'b0};
                bits_left <= 4'd10;
                tick      <= DIV - 1;
            end
        end else if (tick != 0) begin
            tick <= tick - 1'b1;
        end else begin
            tick      <= DIV - 1;
            frame     <= {1'b1, frame[9:1]};
            bits_left <= bits_left - 4'd1;
        end
    end
endmodule

`default_nettype wire
