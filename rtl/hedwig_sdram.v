`timescale 1ns / 1ps
`default_nettype none

// SDR SDRAM controller for the ULX3S's 32 MB chip (16 bits wide, 4 banks x 8192 rows x 512 columns),
// as a slave on Hedwig's data bus: a request is taken when stb && !stall, ack comes when it is done.
//
// Each 32-bit word is a burst of two 16-bit columns (burst length 2, CAS latency 2). Every access
// opens its row, reads or writes with auto-precharge and closes it again: no open-page tracking,
// so an access costs the same wherever it lands. Refresh runs every REFRESH_CYCLES, between accesses.
// The SDRAM is clocked with the inverted system clock, so it samples commands and write data in the
// middle of our cycle and its read data is stable at our next-but-one rising edge.
//
// Word address -> halfword h = {addr[24:2], 1'b0}: column h[8:0], bank h[10:9], row h[23:11].
module hedwig_sdram #(
    parameter INIT_CYCLES    = 5000,    // >= 200 us after power-up at 25 MHz
    parameter REFRESH_CYCLES = 180      // under 7.8 us at 25 MHz, with room to finish an access first
) (
    input  wire        clk,
    input  wire        rst,
    // bus side
    input  wire        stb,
    input  wire [24:0] addr,            // byte address inside the SDRAM
    input  wire [31:0] wdata,
    input  wire [3:0]  wstrb,           // 0 = read
    output wire        stall,
    output reg         ack,
    output reg  [31:0] rdata,
    // SDRAM pins
    output wire        sdram_clk,
    output reg         sdram_cke,
    output reg         sdram_csn,
    output reg         sdram_rasn,
    output reg         sdram_casn,
    output reg         sdram_wen,
    output reg  [1:0]  sdram_ba,
    output reg  [12:0] sdram_a,
    output reg  [1:0]  sdram_dqm,
    inout  wire [15:0] sdram_d
);
    assign sdram_clk = ~clk;

    // {cs_n, ras_n, cas_n, we_n}
    localparam [3:0] C_NOP = 4'b0111, C_ACT = 4'b0011, C_READ = 4'b0101, C_WRITE = 4'b0100,
                     C_PRE = 4'b0010, C_REF = 4'b0001, C_MRS = 4'b0000;
    // burst length 2, sequential, CAS latency 2, burst writes
    localparam [12:0] MODE = 13'b000_0_00_010_0_001;

    localparam S_INIT = 4'd0, S_PRE = 4'd1, S_REF1 = 4'd2, S_REF2 = 4'd3, S_MRS = 4'd4, S_IDLE = 4'd5,
               S_ACT = 4'd6, S_RW = 4'd7, S_RD = 4'd8, S_WR2 = 4'd9, S_WAIT = 4'd10, S_REFRESH = 4'd11;

    reg [3:0]  state = S_INIT;
    reg [15:0] wait_n = 0;             // cycles left in the current wait
    reg [15:0] since_ref = 0;
    reg [24:0] a_q;
    reg [31:0] wd_q;
    reg [3:0]  ws_q;
    reg [2:0]  rd_n;                   // read pipeline position
    reg        dq_oe = 1'b0;
    reg [15:0] dq_out;

    assign sdram_d = dq_oe ? dq_out : 16'bz;
    wire refresh_due = since_ref >= REFRESH_CYCLES;
    assign stall = !(state == S_IDLE && wait_n == 0 && !refresh_due);

    wire [23:0] h = {a_q[24:2], 1'b0};

    task cmd(input [3:0] c);
        {sdram_csn, sdram_rasn, sdram_casn, sdram_wen} <= c;
    endtask

    always @(posedge clk) begin
        cmd(C_NOP);
        ack   <= 1'b0;
        dq_oe <= 1'b0;
        since_ref <= refresh_due && state == S_REFRESH ? 16'd0 : since_ref + 16'd1;
        if (wait_n != 0) wait_n <= wait_n - 16'd1;

        if (rst) begin
            state     <= S_INIT;
            wait_n    <= INIT_CYCLES;
            sdram_cke <= 1'b1;
            sdram_dqm <= 2'b11;
            since_ref <= 0;
        end else if (wait_n == 0 || state == S_RD) begin
            case (state)
                S_INIT:  begin                                  // all banks precharge
                    cmd(C_PRE); sdram_a <= 13'h0400; state <= S_REF1; wait_n <= 2;
                end
                S_REF1:  begin cmd(C_REF); state <= S_REF2; wait_n <= 3; end
                S_REF2:  begin cmd(C_REF); state <= S_MRS;  wait_n <= 3; end
                S_MRS:   begin
                    cmd(C_MRS); sdram_ba <= 2'b00; sdram_a <= MODE; state <= S_IDLE; wait_n <= 2;
                end
                S_IDLE: begin
                    if (refresh_due) begin
                        cmd(C_REF); state <= S_REFRESH; wait_n <= 3;
                    end else if (stb) begin
                        a_q <= addr; wd_q <= wdata; ws_q <= wstrb;
                        cmd(C_ACT); sdram_ba <= addr[11:10]; sdram_a <= addr[24:12];
                        state <= S_RW; wait_n <= 1;              // tRCD: 20 ns, one cycle at 25 MHz
                    end
                end
                S_REFRESH: state <= S_IDLE;
                S_RW: begin
                    sdram_ba <= h[10:9];
                    sdram_a  <= {4'b0010, h[8:0]};               // A10 = 1: auto-precharge
                    if (ws_q == 4'd0) begin
                        cmd(C_READ); sdram_dqm <= 2'b00; state <= S_RD; rd_n <= 0;
                    end else begin
                        cmd(C_WRITE); dq_oe <= 1'b1; dq_out <= wd_q[15:0]; sdram_dqm <= ~ws_q[1:0];
                        state <= S_WR2;
                    end
                end
                S_RD: begin                                     // CL 2 on the inverted clock: beats at +3, +4
                    rd_n <= rd_n + 3'd1;
                    if (rd_n == 3'd2) rdata[15:0]  <= sdram_d;
                    if (rd_n == 3'd3) begin
                        rdata[31:16] <= sdram_d; ack <= 1'b1;
                        state <= S_WAIT; wait_n <= 1;           // precharge done before the next ACTIVE
                    end
                end
                S_WR2: begin
                    dq_oe <= 1'b1; dq_out <= wd_q[31:16]; sdram_dqm <= ~ws_q[3:2];
                    ack <= 1'b1; state <= S_WAIT; wait_n <= 3;  // tWR + tRP before the next ACTIVE
                end
                S_WAIT: begin sdram_dqm <= 2'b11; state <= S_IDLE; end
                default: state <= S_IDLE;
            endcase
        end
    end
endmodule

`default_nettype wire
