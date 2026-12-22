`timescale 1ns / 1ps
`default_nettype none

// Boots the Hedwig SoC on its firmware and decodes what comes out of the UART pin,
// exactly as a terminal on the other end of the cable would.
//
//   +prog=<file.hex>  firmware image (default sw/hedwig.hex)
module tb;
    localparam CLK_HZ = 25_000_000;
    localparam BAUD   = 3_125_000;    // fast UART so the simulation doesn't crawl
    localparam BIT    = CLK_HZ / BAUD;

    reg clk = 1'b0, rst = 1'b1;
    always #20 clk = ~clk;            // 25 MHz

    wire [7:0] led;
    wire       tx, halted, trap;

    wire        sd_clk, sd_cke, sd_csn, sd_rasn, sd_casn, sd_wen;
    wire [1:0]  sd_ba, sd_dqm;
    wire [12:0] sd_a;
    wire [15:0] sd_d;
    hedwig_soc #(.CLK_HZ(CLK_HZ), .BAUD(BAUD), .PROGRAM(""), .SDRAM_INIT_CYCLES(20)) soc (
        .clk(clk), .rst(rst), .led(led), .uart_tx(tx), .halted(halted), .trap(trap),
        .sdram_clk(sd_clk), .sdram_cke(sd_cke), .sdram_csn(sd_csn), .sdram_rasn(sd_rasn),
        .sdram_casn(sd_casn), .sdram_wen(sd_wen), .sdram_ba(sd_ba), .sdram_a(sd_a),
        .sdram_dqm(sd_dqm), .sdram_d(sd_d)
    );

    sdram_model sdram (.clk(sd_clk), .cke(sd_cke), .csn(sd_csn), .rasn(sd_rasn), .casn(sd_casn), .wen(sd_wen),
                       .ba(sd_ba), .a(sd_a), .dqm(sd_dqm), .dq(sd_d));

    // ---------------------------------------------------------------- serial receiver
    reg [8*512-1:0] text;
    integer nchars = 0;
    integer b;
    reg [7:0] ch;
    initial forever begin
        @(negedge tx);                                    // start bit
        repeat (BIT + BIT / 2) @(posedge clk);            // middle of data bit 0
        for (b = 0; b < 8; b = b + 1) begin
            ch[b] = tx;
            repeat (BIT) @(posedge clk);
        end
        $write("%c", ch);
        text = {text[8*511-1:0], ch};
        nchars = nchars + 1;
    end

    reg [8*256-1:0] prog;
    initial begin
        if (!$test$plusargs("novcd")) begin
            $dumpfile("build/sim.vcd");
            $dumpvars(1, tb);
            $dumpvars(1, soc);
            $dumpvars(1, soc.cpu);
            $dumpvars(1, soc.npu);
        end
        if (!$value$plusargs("prog=%s", prog)) prog = "sw/hedwig.hex";
        $readmemh(prog, soc.ram.mem);
        repeat (4) @(posedge clk);
        rst = 1'b0;
        wait (halted);
        repeat (20 * BIT) @(posedge clk);                 // let the last character finish
        $display("");
        $display("LEDS %02x  TRAP %0d  CYCLES %0d  INSTRET %0d", led, trap, soc.cycles, soc.instret);
        if (led == 8'hff && !trap) $display("PASS");
        else                       $display("FAIL");
        $finish;
    end

    integer max_cycles;
    initial begin
        if (!$value$plusargs("max=%d", max_cycles)) max_cycles = 3_000_000;
        repeat (max_cycles) @(posedge clk);
        $display("\nFAIL: timeout");
        $finish;
    end
endmodule

`default_nettype wire
