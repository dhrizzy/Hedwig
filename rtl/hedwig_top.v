`timescale 1ns / 1ps
`default_nettype none

// Hedwig on the ULX3S 85F: 25 MHz board clock, LEDs, FTDI serial at 115200 baud, 32 MiB SDRAM.
module hedwig_top (
    input  wire        clk_25mhz,
    output wire [7:0]  led,
    output wire        ftdi_rxd,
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
    reg [4:0] por = 5'd0;
    always @(posedge clk_25mhz) if (!por[4]) por <= por + 5'd1;

    hedwig_soc #(.CLK_HZ(25_000_000), .BAUD(115_200), .PROGRAM("sw/hedwig.hex")) soc (
        .clk(clk_25mhz), .rst(!por[4]), .led(led), .uart_tx(ftdi_rxd), .halted(), .trap(),
        .sdram_clk(sdram_clk), .sdram_cke(sdram_cke), .sdram_csn(sdram_csn), .sdram_rasn(sdram_rasn),
        .sdram_casn(sdram_casn), .sdram_wen(sdram_wen), .sdram_ba(sdram_ba), .sdram_a(sdram_a),
        .sdram_dqm(sdram_dqm), .sdram_d(sdram_d)
    );
endmodule

`default_nettype wire
