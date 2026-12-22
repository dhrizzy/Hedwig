`timescale 1ns / 1ps
`default_nettype none

// Behavioural SDR SDRAM for simulation (16 bits wide, 4 banks, 13-bit rows, 9-bit columns),
// written from the datasheet's command table rather than from the controller. It stores data in a
// small array (the address wraps above AW halfwords) and prints "SDRAM ERROR" for protocol
// mistakes: commands before the mode register is set, accesses to a closed row, ACTIVE on an open
// bank, READ/WRITE sooner than tRCD after ACTIVE, refresh with a bank open, refresh gaps over 7.9 us.
// Only burst length 2 and CAS latency 2 are modelled; any other mode is an error.
module sdram_model #(
    parameter AW = 18                  // halfwords kept: 2^18 = 512 KiB
) (
    input  wire        clk,
    input  wire        cke,
    input  wire        csn, rasn, casn, wen,
    input  wire [1:0]  ba,
    input  wire [12:0] a,
    input  wire [1:0]  dqm,
    inout  wire [15:0] dq
);
    reg [15:0] mem [0:(1 << AW) - 1];
    integer i;
    initial for (i = 0; i < (1 << AW); i = i + 1) mem[i] = 16'hxxxx;

    reg        mode_ok = 1'b0;
    reg        open [0:3];
    reg [12:0] row  [0:3];
    integer    act_at [0:3];
    integer    cyc = 0;
    real       last_ref = -1.0;
    initial for (i = 0; i < 4; i = i + 1) open[i] = 1'b0;

    reg [2:0]    rd_pipe = 3'b000;     // bit k: a read beat is due k+1 edges from now
    reg [AW-1:0] rd_addr, wr_addr;
    reg          wr_second = 1'b0;
    reg [1:0]    rd_dqm;
    reg [15:0]   q;
    reg          q_oe = 1'b0;
    assign dq = q_oe ? q : 16'bz;

    wire [3:0] c = {csn, rasn, casn, wen};
    wire [AW-1:0] col_addr = {row[ba], ba, a[8:0]};

    task close_bank(input integer b);
        open[b] = 1'b0;
    endtask

    always @(posedge clk) begin
        cyc = cyc + 1;
        // read data: valid shortly after the edge, held until shortly after the next one
        if (rd_pipe[1]) begin q <= #2 mem[rd_addr]; q_oe <= #2 1'b1; end
        else if (rd_pipe[2]) begin q <= #2 mem[rd_addr + 1'b1]; end
        else q_oe <= #2 1'b0;
        rd_pipe <= {rd_pipe[1:0], 1'b0};
        if (wr_second) begin
            if (!dqm[0]) mem[wr_addr + 1'b1][7:0]  <= dq[7:0];
            if (!dqm[1]) mem[wr_addr + 1'b1][15:8] <= dq[15:8];
            wr_second <= 1'b0;
        end
        if (cke) case (c)
            4'b0011: begin                                      // ACTIVE
                if (!mode_ok) $display("SDRAM ERROR: ACTIVE before the mode register was set");
                if (open[ba]) $display("SDRAM ERROR: ACTIVE on open bank %0d", ba);
                open[ba] = 1'b1; row[ba] = a; act_at[ba] = cyc;
            end
            4'b0101, 4'b0100: begin                             // READ / WRITE
                if (!open[ba]) $display("SDRAM ERROR: %s to closed bank %0d", wen ? "READ" : "WRITE", ba);
                if (cyc - act_at[ba] < 2) $display("SDRAM ERROR: tRCD violated on bank %0d", ba);
                if (a[0]) $display("SDRAM ERROR: odd column for a 2-beat burst");
                if (wen) begin
                    rd_addr <= col_addr; rd_pipe[0] <= 1'b1;
                end else begin
                    if (!dqm[0]) mem[col_addr][7:0]  <= dq[7:0];
                    if (!dqm[1]) mem[col_addr][15:8] <= dq[15:8];
                    wr_addr <= col_addr; wr_second <= 1'b1;
                end
                if (a[10]) close_bank(ba);                      // auto-precharge
            end
            4'b0010: begin                                      // PRECHARGE
                if (a[10]) for (i = 0; i < 4; i = i + 1) close_bank(i);
                else close_bank(ba);
            end
            4'b0001: begin                                      // AUTO REFRESH
                for (i = 0; i < 4; i = i + 1)
                    if (open[i]) $display("SDRAM ERROR: refresh with bank %0d open", i);
                if (mode_ok && last_ref >= 0 && $realtime - last_ref > 7900.0)
                    $display("SDRAM ERROR: %0.0f ns between refreshes", $realtime - last_ref);
                last_ref = $realtime;
            end
            4'b0000: begin                                      // LOAD MODE REGISTER
                if (a[2:0] != 3'b001 || a[6:4] != 3'b010 || a[9] != 1'b0)
                    $display("SDRAM ERROR: unsupported mode %h", a);
                mode_ok = 1'b1;
            end
            default: ;
        endcase
    end
endmodule

`default_nettype wire
