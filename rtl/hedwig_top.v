`timescale 1ns / 1ps
`default_nettype none

// Hedwig on the ULX3S 85F: 25 MHz board clock, LEDs, FTDI serial at 115200 baud.
module hedwig_top (
    input  wire       clk_25mhz,
    output wire [7:0] led,
    output wire       ftdi_rxd
);
    reg [4:0] por = 5'd0;
    always @(posedge clk_25mhz) if (!por[4]) por <= por + 5'd1;

    hedwig_soc #(.CLK_HZ(25_000_000), .BAUD(115_200), .PROGRAM("sw/hedwig.hex")) soc (
        .clk(clk_25mhz), .rst(!por[4]), .led(led), .uart_tx(ftdi_rxd), .halted(), .trap()
    );
endmodule

`default_nettype wire
