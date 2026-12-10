`timescale 1ns / 1ps
`default_nettype none

// RV32M unit.
//   MUL/MULH/MULHSU/MULHU: one cycle (maps onto the FPGA's DSP multipliers)
//   DIV/DIVU/REM/REMU:     32-cycle restoring divider; `stall` is high until the result is ready
module bzbz_muldiv (
    input  wire        clk,
    input  wire        rst,
    input  wire        valid,      // a muldiv instruction is sitting in EX
    input  wire [2:0]  op,         // funct3
    input  wire [31:0] a,
    input  wire [31:0] b,
    output wire [31:0] result,
    output wire        stall
);
    // ---------------------------------------------------------------- multiply
    wire a_signed = (op == 3'b001) || (op == 3'b010);   // MULH, MULHSU
    wire b_signed = (op == 3'b001);                     // MULH
    wire signed [32:0] ma = {a_signed & a[31], a};
    wire signed [32:0] mb = {b_signed & b[31], b};
    wire signed [65:0] product = ma * mb;
    wire [31:0] mul_result = (op == 3'b000) ? product[31:0] : product[63:32];

    // ---------------------------------------------------------------- divide
    wire is_div     = op[2];
    wire div_signed = !op[0];                            // DIV, REM
    wire want_rem   = op[1];                             // REM, REMU

    reg        running, done;
    reg [5:0]  count;
    reg [31:0] quo, rem, divisor;
    reg        neg_quo, neg_rem, div_by_zero;
    reg [31:0] dividend;

    wire start = valid && is_div && !running && !done;

    wire [31:0] abs_a = (div_signed && a[31]) ? -a : a;
    wire [31:0] abs_b = (div_signed && b[31]) ? -b : b;

    wire [32:0] shifted = {rem, quo[31]};
    wire [32:0] trial   = shifted - {1'b0, divisor};

    always @(posedge clk) begin
        if (rst) begin
            running <= 1'b0;
            done    <= 1'b0;
        end else begin
            done <= 1'b0;   // the result is consumed in the cycle it is presented
            if (start) begin
                running     <= 1'b1;
                count       <= 6'd32;
                quo         <= abs_a;
                rem         <= 32'd0;
                divisor     <= abs_b;
                dividend    <= a;
                div_by_zero <= (b == 32'd0);
                neg_quo     <= div_signed && (a[31] ^ b[31]);
                neg_rem     <= div_signed && a[31];
            end else if (running) begin
                if (!trial[32]) begin
                    rem <= trial[31:0];
                    quo <= {quo[30:0], 1'b1};
                end else begin
                    rem <= shifted[31:0];
                    quo <= {quo[30:0], 1'b0};
                end
                count <= count - 6'd1;
                if (count == 6'd1) begin
                    running <= 1'b0;
                    done    <= 1'b1;
                end
            end
        end
    end

    // RISC-V defines division by zero instead of trapping: quotient = all ones, remainder = dividend.
    // Signed overflow (-2^31 / -1) falls out of the magnitude math: quotient -2^31, remainder 0.
    wire [31:0] q_final = div_by_zero ? 32'hffff_ffff : (neg_quo ? -quo : quo);
    wire [31:0] r_final = div_by_zero ? dividend      : (neg_rem ? -rem : rem);
    wire [31:0] div_result = want_rem ? r_final : q_final;

    assign result = is_div ? div_result : mul_result;
    assign stall  = valid && is_div && !done;
endmodule

`default_nettype wire
