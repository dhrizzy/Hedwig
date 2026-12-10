`timescale 1ns / 1ps
`default_nettype none

// N x N output-stationary systolic array.
//
// Row i of A enters PE[i][0] and travels right, column j of B enters PE[0][j] and travels down.
// If row i is delayed by i cycles and column j by j cycles (see clanker_skew), A[i][k] and B[k][j]
// meet in PE[i][j] in the same cycle, so after K + 2N - 2 cycles PE[i][j] holds C[i][j].
module clanker_array #(
    parameter N = 8
) (
    input  wire              clk,
    input  wire              clear,
    input  wire [8*N-1:0]    a_left,     // one int8 per row
    input  wire [8*N-1:0]    b_top,      // one int8 per column
    output wire [32*N*N-1:0] c           // C[i][j] at bits [32*(i*N+j) +: 32]
);
    // a_h[i][j]: A value entering PE[i][j] from the left; b_v[i][j]: B value entering from above
    wire [7:0] a_h [0:N-1][0:N];
    wire [7:0] b_v [0:N][0:N-1];

    genvar i, j;
    generate
        for (i = 0; i < N; i = i + 1) begin : row
            assign a_h[i][0] = a_left[8*i +: 8];
            assign b_v[0][i] = b_top[8*i +: 8];
            for (j = 0; j < N; j = j + 1) begin : col
                wire signed [31:0] acc;
                clanker_pe pe (
                    .clk(clk), .clear(clear),
                    .a_in(a_h[i][j]), .b_in(b_v[i][j]),
                    .a_out(a_h[i][j+1]), .b_out(b_v[i+1][j]),
                    .acc(acc)
                );
                assign c[32*(i*N+j) +: 32] = acc;
            end
        end
    endgenerate
endmodule

`default_nettype wire
