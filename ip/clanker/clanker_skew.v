`timescale 1ns / 1ps
`default_nettype none

// Lane i comes out i cycles late: the triangle of registers that lines operands up for the array.
module clanker_skew #(
    parameter N = 8
) (
    input  wire           clk,
    input  wire           clear,
    input  wire [8*N-1:0] in,
    output wire [8*N-1:0] out
);
    assign out[7:0] = in[7:0];

    genvar i, s;
    generate
        for (i = 1; i < N; i = i + 1) begin : lane
            reg [7:0] stage [0:i-1];
            always @(posedge clk)
                if (clear) stage[0] <= 8'd0;
                else       stage[0] <= in[8*i +: 8];
            for (s = 1; s < i; s = s + 1) begin : delay
                always @(posedge clk)
                    if (clear) stage[s] <= 8'd0;
                    else       stage[s] <= stage[s-1];
            end
            assign out[8*i +: 8] = stage[i-1];
        end
    endgenerate
endmodule

`default_nettype wire
