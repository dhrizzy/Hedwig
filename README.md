# Hedwig

A small RISC-V system-on-chip with a neural-network accelerator on the side.
**[BZBZ](https://github.com/dhrizzy/BZBZ)** (a 5-stage RV32IM CPU) and **[Clanker](https://github.com/dhrizzy/Clanker)**
(an 8×8 int8 systolic matrix engine) share one memory-mapped bus with RAM, LEDs and a UART,
and the whole thing runs on a ULX3S 85F.

The demo firmware multiplies an 8×64 matrix by a 64×8 one twice, once on Clanker and once on
the CPU, checks that all 64 results agree and reports what each took:

```
Hedwig SoC: BZBZ RV32IM + Clanker 8x8 NPU
8x64 * 64x8 int8 matrix multiply
  Clanker : 103 cycles
  CPU     : 46552 cycles
  speed-up: 451x
PASS: all 64 results match
```

(That is real output: the simulation decodes it straight off the UART pin.)

## Memory map

| Address | |
|---|---|
| `0x0000_0000 – 0x0000_7FFF` | RAM, 32 KiB (program and data) |
| `0x8000_0000` | LEDs |
| `0x8000_0004` | UART: write sends a byte, read bit 0 = busy |
| `0x8000_0008` | cycle counter |
| `0x9000_0000 – 0x9000_FFFF` | Clanker: registers, operand windows, results ([register map](https://github.com/dhrizzy/Clanker#register-map)) |

Every slave answers a read exactly one cycle after the request, which is the only bus rule the
CPU relies on, so there is no handshake and no wait-state logic anywhere in the system.

## Results (ULX3S 85F, Yosys + nextpnr)

| | |
|---|---|
| Logic | 14,221 LUT4 (17 %), 5,440 FF |
| DSP | 68 MULT18X18D (64 in Clanker, 4 in the CPU multiplier) |
| Memory | 48 DP16KD (32 KiB RAM + Clanker operand banks) |
| Fmax | 30 MHz (board clock 25 MHz) |

## How the demo works

[`sw/hedwig.S`](sw/hedwig.S) is plain RV32IM assembly, assembled with BZBZ's own assembler:

1. fill A (row-major) and B (column-major) with pseudo-random int8 from an LCG
2. copy them into Clanker's operand banks, four elements per store
3. set `K = 64`, start, poll `STATUS.done`, and time it with the cycle counter
4. compute the same 64 dot products on the CPU with `lb` / `mul` / `add`
5. compare, print both timings and the speed-up, light all LEDs on success

## Running it

```bash
python tests/run_tests.py      # assemble the firmware, boot the SoC, check the UART output
```

Hedwig is a [Dobby](https://github.com/dhrizzy/Dobby) project. Open `hedwig.dobby` to simulate
it and watch the bus in the waveform viewer, or build and program the board:

```bash
dobby run hedwig.dobby synth pnr bitstream program
```

Then open a terminal on the ULX3S serial port at 115200 baud and press the reset button.

## Layout

```
rtl/          hedwig_soc.v (bus, decode, peripherals), hedwig_top.v (ULX3S wrapper)
ip/bzbz/      the CPU, from BZBZ
ip/clanker/   the accelerator, from Clanker
sw/           hedwig.S firmware, assembler, reference ISS
sim/          tb_hedwig.v - boots the firmware and decodes the UART line
```

## License

MIT
