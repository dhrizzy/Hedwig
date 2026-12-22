`timescale 1ns / 1ps
`default_nettype none

// Hedwig: the BZBZ RV32IM CPU and the Clanker matrix engine on one bus.
//
// Memory map
//   0x0000_0000 - 0x0000_7FFF   RAM, 32 KiB (program + data)
//   0x8000_0000                 LEDs
//   0x8000_0004                 UART: write = send byte, read bit 0 = busy
//   0x8000_0008                 cycle counter (low 32 bits)
//   0x8000_0010 - 0x8000_001C   machine timer: mtime, mtimecmp (timer interrupt)
//   0x4000_0000 - 0x41FF_FFFF   SDRAM, 32 MiB
//   0x9000_0000 - 0x9000_FFFF   Clanker registers and operand/result windows
//
// The CPU's data port is a pipelined Wishbone-style bus: a request is taken when stb && !stall
// and answered with ack. RAM, I/O and Clanker never stall and ack in the next cycle; the SDRAM
// controller stalls while it is busy and acks when its access is done.
//
// During a Clanker DMA run Clanker drives the RAM's data port instead of the CPU. The firmware
// only polls Clanker until it is done; simulation flags any CPU access to RAM in that window.
module hedwig_soc #(
    parameter CLK_HZ  = 25_000_000,
    parameter BAUD    = 115_200,
    parameter PROGRAM = "sw/hedwig.hex",
    parameter SDRAM_INIT_CYCLES = 5000
) (
    input  wire        clk,
    input  wire        rst,
    output wire [7:0]  led,
    output wire        uart_tx,
    output wire        halted,
    output wire        trap,
    // SDRAM
    output wire        sdram_clk,
    output wire        sdram_cke,
    output wire        sdram_csn,
    output wire        sdram_rasn,
    output wire        sdram_casn,
    output wire        sdram_wen,
    output wire [1:0]  sdram_ba,
    output wire [12:0] sdram_a,
    output wire [1:0]  sdram_dqm,
    inout  wire [15:0] sdram_d
);
    wire [31:0] imem_addr, imem_rdata, dmem_addr, dmem_wdata, dmem_rdata;
    wire [3:0]  dmem_wstrb;
    wire        dmem_re, dmem_stb, dmem_stall, dmem_ack;
    wire [63:0] cycles, instret;
    wire        irq_timer, npu_done;

    bzbz_core cpu (
        .clk(clk), .rst(rst),
        .imem_addr(imem_addr), .imem_rdata(imem_rdata),
        .dmem_addr(dmem_addr), .dmem_wdata(dmem_wdata), .dmem_wstrb(dmem_wstrb),
        .dmem_re(dmem_re), .dmem_stb(dmem_stb), .dmem_stall(dmem_stall), .dmem_ack(dmem_ack),
        .dmem_rdata(dmem_rdata),
        .irq_timer(irq_timer), .irq_external(npu_done),  // Clanker's done flag is the external IRQ
        .halted(halted), .trap(trap), .cycles(cycles), .instret(instret)
    );

    // ---------------------------------------------------------------- address decode
    wire sel_ram = dmem_addr[31:28] == 4'h0;
    wire sel_io  = dmem_addr[31:28] == 4'h8;
    wire sel_npu = dmem_addr[31:28] == 4'h9;
    wire sel_sdr = dmem_addr[31:28] == 4'h4;

    // ---------------------------------------------------------------- bus handshake
    wire        sdr_stall, sdr_ack;
    wire [31:0] sdr_rdata;
    reg         fast_ack = 1'b0;            // RAM, I/O and Clanker answer in the next cycle
    always @(posedge clk) fast_ack <= dmem_stb && !sel_sdr;
    assign dmem_stall = sel_sdr && sdr_stall;
    assign dmem_ack   = fast_ack || sdr_ack;

    hedwig_sdram #(.INIT_CYCLES(SDRAM_INIT_CYCLES)) sdram (
        .clk(clk), .rst(rst),
        .stb(dmem_stb && sel_sdr), .addr(dmem_addr[24:0]), .wdata(dmem_wdata), .wstrb(dmem_wstrb),
        .stall(sdr_stall), .ack(sdr_ack), .rdata(sdr_rdata),
        .sdram_clk(sdram_clk), .sdram_cke(sdram_cke), .sdram_csn(sdram_csn), .sdram_rasn(sdram_rasn),
        .sdram_casn(sdram_casn), .sdram_wen(sdram_wen), .sdram_ba(sdram_ba), .sdram_a(sdram_a),
        .sdram_dqm(sdram_dqm), .sdram_d(sdram_d)
    );

    reg [1:0] rsel;      // which slave answers the read in the next cycle
    always @(posedge clk) rsel <= sel_npu ? 2'd2 : (sel_io && dmem_addr[4]) ? 2'd3 : sel_io ? 2'd1 : 2'd0;

    // ---------------------------------------------------------------- RAM
    wire [31:0] ram_rdata;
    wire        dma_active;
    wire [31:0] dma_addr, dma_wdata;
    wire [3:0]  dma_wstrb;

    bzbz_ram #(.WORDS(8192), .INIT(PROGRAM)) ram (
        .clk(clk), .i_addr(imem_addr), .i_rdata(imem_rdata),
        .d_addr(dma_active ? dma_addr : dmem_addr),
        .d_wdata(dma_active ? dma_wdata : dmem_wdata),
        .d_wstrb(dma_active ? dma_wstrb : sel_ram ? dmem_wstrb : 4'd0),
        .d_rdata(ram_rdata)
    );

`ifndef SYNTHESIS
    always @(posedge clk)
        if (dma_active && sel_ram && (dmem_re || dmem_wstrb != 4'd0))
            $display("ERROR: CPU accessed RAM at %h during a Clanker DMA run", dmem_addr);
`endif

    // ---------------------------------------------------------------- LEDs, UART, counter
    reg  [7:0]  led_q;
    reg  [31:0] io_rdata;
    wire        uart_busy;
    wire        io_low = sel_io && !dmem_addr[4];
    wire        io_wr  = io_low && dmem_wstrb[0];
    wire [31:0] tmr_rdata;

    bzbz_timer timer (
        .clk(clk), .rst(rst), .sel(sel_io && dmem_addr[4]), .addr(dmem_addr[3:2]), .wdata(dmem_wdata),
        .we(dmem_wstrb != 4'd0), .rdata(tmr_rdata), .irq(irq_timer)
    );

    always @(posedge clk) begin
        if (rst) led_q <= 8'd0;
        else if (io_wr && dmem_addr[3:2] == 2'd0) led_q <= dmem_wdata[7:0];
        case (dmem_addr[3:2])
            2'd0:    io_rdata <= {24'd0, led_q};
            2'd1:    io_rdata <= {31'd0, uart_busy};
            default: io_rdata <= cycles[31:0];
        endcase
    end

    bzbz_uart_tx #(.CLK_HZ(CLK_HZ), .BAUD(BAUD)) uart (
        .clk(clk), .rst(rst), .send(io_wr && dmem_addr[3:2] == 2'd1), .data(dmem_wdata[7:0]),
        .busy(uart_busy), .tx(uart_tx)
    );

    // ---------------------------------------------------------------- Clanker
    wire [31:0] npu_rdata;

    clanker #(.N(8), .KMAX(256)) npu (
        .clk(clk), .rst(rst), .sel(sel_npu), .addr(dmem_addr[15:0]), .wdata(dmem_wdata),
        .wstrb(sel_npu ? dmem_wstrb : 4'd0), .rdata(npu_rdata), .done(npu_done),
        .m_active(dma_active), .m_addr(dma_addr), .m_wdata(dma_wdata), .m_wstrb(dma_wstrb),
        .m_rdata(ram_rdata)
    );

    assign dmem_rdata = sdr_ack ? sdr_rdata : (rsel == 2'd2) ? npu_rdata : (rsel == 2'd3) ? tmr_rdata :
                        (rsel == 2'd1) ? io_rdata : ram_rdata;
    assign led = trap ? 8'hff : led_q;
endmodule

`default_nettype wire
