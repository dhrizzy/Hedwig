`timescale 1ns / 1ps
`default_nettype none

// Clanker: an N x N int8 systolic matrix engine with a memory-mapped register interface.
//
// It computes C = A x B for A (N x K) and B (K x N), K up to KMAX: K + 2N cycles in the array
// (N*N multiply-accumulates per cycle), then N + 2 cycles to post-process the results for the
// next layer of a network: (C + bias[j]) >>> shift, optional ReLU, saturated to int8.
// The post-processing is pipelined over rows so that bus reads are plain register reads.
//
// Bus: request in cycle t, read data valid in t+1 (same contract as the BZBZ CPU).
//
// Two ways to run it:
//   * host mode: the CPU writes A and B into the operand windows, starts, then reads C or Q.
//   * DMA mode (start with bit2 set): Clanker reads A and B from RAM itself through the m_*
//     master port, runs, and writes the int32 C matrix back to RAM. A is stored row-major and
//     B column-major, each row/column packed into ceil(K/4) words. While m_active is high
//     Clanker owns the RAM data port, so the CPU must only talk to Clanker until done.
//
//   0x0000  CTRL    W   bit0 = start, bit1 = relu, bit2 = DMA
//   0x0004  STATUS  R   bit0 = busy,  bit1 = done (sticky until the next start)
//   0x0008  K       RW  reduction length, 1..KMAX
//   0x000C  SHIFT   RW  requantize shift, 0..31
//   0x0010  CYCLES  R   cycles taken by the last run, including the DMA transfers
//   0x0014  INFO    R   {KMAX[15:0], N[15:0]}
//   0x0018  A_ADDR  RW  DMA: RAM byte address of A
//   0x001C  B_ADDR  RW  DMA: RAM byte address of B
//   0x0020  C_ADDR  RW  DMA: RAM byte address for C (N*N int32, row-major)
//   0x0100  BIAS[j] RW  int32 per output column
//   0x1000  A       W   row i, elements k..k+3 at word  i*KMAX/4 + k/4
//   0x2000  B       W   column j, elements k..k+3 at word  j*KMAX/4 + k/4  (B is stored by column)
//   0x3000  C       R   int32 C[i][j] at word i*N + j
//   0x4000  Q       R   int8 result (sign-extended) at word i*N + j, using the bias/shift/relu
//                       that were set when the run started
// Writes are ignored while busy.
module clanker #(
    parameter N    = 8,
    parameter KMAX = 256
) (
    input  wire        clk,
    input  wire        rst,
    input  wire        sel,
    input  wire [15:0] addr,
    input  wire [31:0] wdata,
    input  wire [3:0]  wstrb,
    output reg  [31:0] rdata,
    output wire        done,

    // DMA master: same one-cycle read latency as the slave side
    output wire        m_active,
    output wire [31:0] m_addr,
    output wire [31:0] m_wdata,
    output wire [3:0]  m_wstrb,
    input  wire [31:0] m_rdata
);
    localparam KB = $clog2(KMAX);     // element index bits
    localparam WB = KB - 2;           // word index bits inside a bank
    localparam NB = $clog2(N);
    localparam [15:0] N16 = N, KMAX16 = KMAX;

    // ---------------------------------------------------------------- registers
    reg              busy, done_q, relu;
    reg  [KB:0]      k_len;
    reg  [4:0]       shift;
    reg  [31:0]      cycles;
    reg  [31:0]      bias [0:N-1];
    reg  [KB+2:0]    t;               // cycles since the array run started
    reg  [31:0]      a_addr, b_addr, c_addr;
    wire [32*N*N-1:0] c;              // array results, C[i][j] at word i*N + j
    reg              dma_mode, dma_load, dma_store;

    assign done = done_q;
    wire active = busy || dma_load || dma_store;

    wire [2:0]  region = addr[14:12];
    wire [9:0]  word   = addr[11:2];
    wire        wr     = sel && (wstrb != 4'd0);

    wire start     = wr && region == 3'd0 && word == 10'd0 && wdata[0] && !active;
    wire load_done;                   // DMA: last operand word is in its bank
    wire run_start = (start && !wdata[2]) || load_done;   // the array starts
    wire store_done;

    // run timeline (t = 0 is the first cycle after start):
    //   0 .. K-1              operand indices go to the banks
    //   K + 2N - 2            last product lands in PE[N-1][N-1]
    //   K + 2N + 1 .. +N      drain: one row per cycle into the post-processing pipeline
    //   K + 3N + 2            finished
    wire [KB+2:0] drain_first = k_len + 2 * N + 1;
    wire [KB+2:0] t_end       = k_len + 3 * N + 2;
    wire          draining    = busy && t >= drain_first && t < drain_first + N;
    wire [NB-1:0] drain_row   = t - drain_first;

    integer n;
    always @(posedge clk) begin
        if (rst) begin
            busy   <= 1'b0;
            done_q <= 1'b0;
            relu   <= 1'b0;
            k_len  <= KMAX;
            shift  <= 5'd0;
            cycles <= 32'd0;
            dma_mode  <= 1'b0;
            dma_load  <= 1'b0;
            dma_store <= 1'b0;
            for (n = 0; n < N; n = n + 1) bias[n] <= 32'd0;
        end else begin
            if (wr && region == 3'd0 && !active) begin
                if (word == 10'd0) relu   <= wdata[1];
                if (word == 10'd2) k_len  <= wdata[KB:0];
                if (word == 10'd3) shift  <= wdata[4:0];
                if (word == 10'd6) a_addr <= wdata;
                if (word == 10'd7) b_addr <= wdata;
                if (word == 10'd8) c_addr <= wdata;
                if (addr[11:8] == 4'h1 && addr[7:2] < N) bias[addr[7:2]] <= wdata;
            end
            if (start) begin
                done_q   <= 1'b0;
                cycles   <= 32'd0;
                dma_mode <= wdata[2];
                dma_load <= wdata[2];
            end else if (active) begin
                cycles <= cycles + 32'd1;
            end
            if (load_done) dma_load <= 1'b0;
            if (run_start) begin
                busy <= 1'b1;
            end else if (busy && t == t_end) begin
                busy <= 1'b0;
                if (dma_mode) dma_store <= 1'b1;
                else          done_q    <= 1'b1;
            end
            if (store_done) begin
                dma_store <= 1'b0;
                done_q    <= 1'b1;
            end
        end
    end

    always @(posedge clk)
        if (run_start) t <= 0;
        else if (busy) t <= t + 1'b1;

    // ---------------------------------------------------------------- DMA
    // Load: one word read per cycle, A rows then B columns; each word lands in its bank one
    // cycle later. Store: C[s] is registered first (it comes out of a 64-way mux), then written.
    wire [KB:0] kw = (k_len + 3) >> 2;    // words per row of A / column of B
    reg         ld_issue, ld_b, ld_v, ld_b_q, ld_last_q, ld_done_q;
    reg  [WB-1:0] ld_w, ld_w_q;
    reg  [NB-1:0] ld_lane, ld_lane_q;
    reg  [31:0]   ld_addr;
    wire ld_row_end = ld_w == kw - 1;
    wire ld_last    = ld_b && ld_row_end && ld_lane == N - 1;

    always @(posedge clk) begin
        if (rst) begin
            ld_issue <= 1'b0;
        end else if (start && wdata[2]) begin
            ld_issue <= 1'b1;
            ld_b     <= 1'b0;
            ld_w     <= 0;
            ld_lane  <= 0;
            ld_addr  <= a_addr;
        end else if (ld_issue) begin
            ld_addr <= ld_addr + 32'd4;
            ld_w    <= ld_row_end ? 0 : ld_w + 1'b1;
            if (ld_row_end) begin
                ld_lane <= ld_lane + 1'b1;
                if (ld_lane == N - 1) begin
                    ld_b    <= 1'b1;
                    ld_addr <= b_addr;
                end
            end
            if (ld_last) ld_issue <= 1'b0;
        end
        ld_v      <= !rst && ld_issue;
        ld_w_q    <= ld_w;
        ld_lane_q <= ld_lane;
        ld_b_q    <= ld_b;
        ld_last_q <= ld_issue && ld_last;
        ld_done_q <= !rst && ld_v && ld_last_q;
    end
    assign load_done = ld_done_q;

    reg  [2*NB:0]   st_i;             // next C element to fetch
    reg  [2*NB-1:0] st_i_q;
    reg             st_v;
    reg  [31:0]     st_word;
    wire            st_fetch = dma_store && !st_i[2*NB];

    always @(posedge clk) begin
        if (!dma_store) st_i <= 0;
        else if (st_fetch) st_i <= st_i + 1'b1;
        st_v    <= !rst && st_fetch;
        st_i_q  <= st_i[2*NB-1:0];
        st_word <= c[32*st_i[2*NB-1:0] +: 32];
    end
    assign store_done = st_v && st_i_q == N * N - 1;

    assign m_active = ld_issue || st_v;
    assign m_addr   = st_v ? c_addr + {st_i_q, 2'b00} : ld_addr;
    assign m_wdata  = st_word;
    assign m_wstrb  = st_v ? 4'hf : 4'h0;

    // ---------------------------------------------------------------- operand banks
    wire [WB+NB-1:0] widx  = word[WB+NB-1:0];
    wire [NB-1:0]    lane  = widx[WB+NB-1:WB];
    wire [WB-1:0]    waddr = widx[WB-1:0];
    wire             in_range = word < N * KMAX / 4;

    wire [KB-1:0]  rindex = t[KB-1:0];
    reg            feeding;           // the bank output this cycle is a real element
    always @(posedge clk) feeding <= busy && (t < k_len);

    wire [8*N-1:0] a_raw, b_raw;
    genvar g;
    generate
        for (g = 0; g < N; g = g + 1) begin : banks
            clanker_bank #(.KMAX(KMAX)) a_bank (
                .clk(clk), .waddr(ld_v ? ld_w_q : waddr), .wdata(ld_v ? m_rdata : wdata),
                .wstrb(ld_v ? ((!ld_b_q && ld_lane_q == g) ? 4'hf : 4'd0) :
                       (wr && !active && region == 3'd1 && in_range && lane == g) ? wstrb : 4'd0),
                .rindex(rindex), .rdata(a_raw[8*g +: 8])
            );
            clanker_bank #(.KMAX(KMAX)) b_bank (
                .clk(clk), .waddr(ld_v ? ld_w_q : waddr), .wdata(ld_v ? m_rdata : wdata),
                .wstrb(ld_v ? (( ld_b_q && ld_lane_q == g) ? 4'hf : 4'd0) :
                       (wr && !active && region == 3'd2 && in_range && lane == g) ? wstrb : 4'd0),
                .rindex(rindex), .rdata(b_raw[8*g +: 8])
            );
        end
    endgenerate

    // ---------------------------------------------------------------- array
    wire [8*N-1:0]    a_skewed, b_skewed;

    clanker_skew #(.N(N)) skew_a (.clk(clk), .clear(run_start), .in(feeding ? a_raw : {8*N{1'b0}}), .out(a_skewed));
    clanker_skew #(.N(N)) skew_b (.clk(clk), .clear(run_start), .in(feeding ? b_raw : {8*N{1'b0}}), .out(b_skewed));
    clanker_array #(.N(N)) array (.clk(clk), .clear(run_start), .a_left(a_skewed), .b_top(b_skewed), .c(c));

    // ---------------------------------------------------------------- post-processing (2 stages)
    reg signed [31:0] biased [0:N-1];  // stage 1: row of C + bias
    reg        [NB-1:0] biased_row;
    reg                 biased_valid;
    reg        [7:0]    q_mem [0:N*N-1];

    generate
        for (g = 0; g < N; g = g + 1) begin : post
            wire signed [31:0] shifted   = biased[g] >>> shift;
            wire signed [31:0] rectified = (relu && shifted < 0) ? 32'sd0 : shifted;
            wire        [7:0]  q         = (rectified > 127)  ? 8'h7f :
                                           (rectified < -128) ? 8'h80 : rectified[7:0];
            always @(posedge clk) begin
                if (draining) biased[g] <= c[32*(drain_row*N + g) +: 32] + bias[g];
                if (biased_valid) q_mem[biased_row*N + g] <= q;
            end
        end
    endgenerate

    always @(posedge clk) begin
        biased_valid <= draining;
        biased_row   <= drain_row;
    end

    // ---------------------------------------------------------------- readout
    wire [NB*2-1:0] cidx = word[NB*2-1:0];

    always @(posedge clk) begin
        case (region)
            3'd0: begin
                if (addr[11:8] == 4'h1)
                    rdata <= (addr[7:2] < N) ? bias[addr[7:2]] : 32'd0;
                else case (word)
                    10'd0:   rdata <= {30'd0, relu, 1'b0};
                    10'd1:   rdata <= {30'd0, done_q, active};
                    10'd2:   rdata <= {{(31-KB){1'b0}}, k_len};
                    10'd3:   rdata <= {27'd0, shift};
                    10'd4:   rdata <= cycles;
                    10'd5:   rdata <= {KMAX16, N16};
                    10'd6:   rdata <= a_addr;
                    10'd7:   rdata <= b_addr;
                    10'd8:   rdata <= c_addr;
                    default: rdata <= 32'd0;
                endcase
            end
            3'd3:    rdata <= (word < N * N) ? c[32*cidx +: 32] : 32'd0;
            3'd4:    rdata <= (word < N * N) ? {{24{q_mem[cidx][7]}}, q_mem[cidx]} : 32'd0;
            default: rdata <= 32'd0;
        endcase
    end
endmodule

`default_nettype wire
