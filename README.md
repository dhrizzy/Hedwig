# Hedwig

Hedwig is a small RISC-V system-on-chip with a matrix accelerator attached. The
[BZBZ](https://github.com/dhrizzy/BZBZ) CPU (6-stage RV32IM) and the
[Clanker](https://github.com/dhrizzy/Clanker) engine (8x8 int8 systolic array) share one
memory-mapped bus with RAM, the LEDs and a UART. It all fits on a ULX3S 85F.

The demo firmware multiplies an 8x64 int8 matrix by a 64x8 one on Clanker and again on the CPU,
checks that all 64 results agree, and prints the cycle counts:

```
Hedwig SoC: BZBZ RV32IM + Clanker 8x8 NPU
8x64 * 64x8 int8 matrix multiply
  Clanker end to end : 4179 cycles
  Clanker compute    : 99 cycles
  CPU                : 50648 cycles
  speed-up           : 12x end to end, 511x compute only
PASS: all 64 results match
```

The testbench decodes that straight off the UART pin. The two Clanker numbers differ because
4,080 of the 4,179 end-to-end cycles are the CPU copying A and B into Clanker's operand banks,
one store per four bytes, and reading the 64 results back. The array itself finishes in 99.

## Memory map

| Address | |
|---|---|
| `0x0000_0000` to `0x0000_7FFF` | RAM, 32 KiB (program and data) |
| `0x8000_0000` | LEDs |
| `0x8000_0004` | UART: write sends a byte, bit 0 of a read means busy |
| `0x8000_0008` | cycle counter |
| `0x9000_0000` to `0x9000_FFFF` | Clanker ([register map](https://github.com/dhrizzy/Clanker#register-map)) |

Every device on the bus answers a read exactly one cycle after it's asked, and that's the only
bus rule the CPU depends on. So there's no handshake and no wait-state logic anywhere.

## Numbers

On the ECP5-85F with Yosys and nextpnr it uses 14,029 LUTs (16%), 5,517 flip-flops, 68 DSP
multipliers (64 in Clanker, 4 in the CPU) and 48 block RAMs. It closes timing at 38.2 MHz, and the
board clock is 25 MHz.

## The firmware

[`sw/hedwig.S`](sw/hedwig.S) is plain RV32IM assembly, built with BZBZ's assembler. It:

1. fills A (row-major) and B (column-major) with pseudo-random int8 values from an LCG
2. copies them into Clanker's operand banks, four bytes per store
3. sets K = 64, starts Clanker, waits for done and times it with the cycle counter
4. does the same 64 dot products on the CPU with `lb`, `mul` and `add`
5. compares the two, prints both timings and the speed-up, and lights all the LEDs if they match

## Running it

```bash
python tests/run_tests.py    # assembles the firmware, boots the SoC, checks the UART output
```

You need Icarus Verilog on your PATH (the
[OSS CAD Suite](https://github.com/YosysHQ/oss-cad-suite-build) has it).

Hedwig is a [Dobby](https://github.com/dhrizzy/Dobby) project. Open `hedwig.dobby` to simulate it
and look at the bus in the waveform viewer, or build and program the board:

```bash
dobby run hedwig.dobby synth pnr bitstream program
```

Then open the ULX3S serial port at 115200 baud and press reset.

## Files

```
rtl/          hedwig_soc.v (bus, address decode, peripherals), hedwig_top.v (ULX3S wrapper)
ip/bzbz/      the CPU, copied from BZBZ
ip/clanker/   the accelerator, copied from Clanker
sw/           hedwig.S firmware, the assembler and the reference simulator
sim/          tb_hedwig.v boots the firmware and decodes the UART line
```

## License

MIT
