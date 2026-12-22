# Hedwig

Hedwig is a small RISC-V system-on-chip with a matrix accelerator attached. The
[BZBZ](https://github.com/dhrizzy/BZBZ) CPU (6-stage RV32IM) and the
[Clanker](https://github.com/dhrizzy/Clanker) engine (8x8 int8 systolic array) share one
memory-mapped bus with RAM, the LEDs and a UART. It all fits on a ULX3S 85F.

The demo firmware multiplies an 8x64 int8 matrix by a 64x8 one four ways, checks that all four
give the same 64 results, and prints the cycle counts. This is the actual output; the testbench
decodes it straight off the UART pin:

```
Hedwig SoC: BZBZ RV32IM + Clanker 8x8 NPU
8x64 * 64x8 int8 matrix multiply
  CPU, simple loop          : 50648 cycles
  CPU, optimised loop       : 31421 cycles
  Clanker, CPU copies data  : 4179 cycles
    of which the array runs : 99 cycles
  Clanker, DMA              : 437 cycles
  speed-up vs optimised CPU : 71x with DMA, 7x with CPU copy
  speed-up vs simple CPU    : 115x with DMA, 12x with CPU copy
PASS: all 64 results match in all four runs
```

The headline is 71x: Clanker with DMA against the better of the two CPU loops. The optimised
loop loads four int8 values per `lw` and sign-extends them with shifts; the simple one does a
`lb` per element. When the CPU copies the operands into Clanker itself, the array's 99 cycles
are lost in 4,080 cycles of copying, one store per four bytes. With DMA, Clanker reads a word
per cycle straight from RAM and writes the results back on its own.

## A real network: MNIST

`sw/c/mnist.c` runs a small handwritten-digit classifier, an int8 MLP with 196 inputs (MNIST
downsampled to 14x14), 32 hidden units and 10 outputs, on the first 64 images of the MNIST test
set. It runs every image twice, once in plain C on the CPU and once on Clanker, where each batch
of 8 images is 4 DMA runs for the hidden layer (Clanker does the bias, shift, ReLU and int8
saturation) and 2 for the output layer.

```
Hedwig MNIST: int8 MLP 196-32-10, first 64 test images
  CPU     : 61/64 correct, 60109 cycles per image, 0 differ from the Python int8 model
  Clanker : 61/64 correct, 1239 cycles per image, 0 differ from the Python int8 model
  speed-up: 48x
PASS: both match the Python int8 model on every image
```

At the 25 MHz board clock that is 416 images per second on the CPU and 20,178 on Clanker.

[`nn/train.py`](nn/train.py) trains the network in PyTorch, quantizes it to int8 and writes
`sw/c/mnist_data.h` (weights, the 64 images, their labels and the predictions of an integer-only
Python model that does exactly the arithmetic Hedwig does). On all 10,000 test images that int8
model scores 93.82% (the float network: 93.93%); the firmware must reproduce its predictions
exactly, and on the 64 images it carries it does.

```bash
python nn/train.py          # PyTorch; downloads MNIST, rewrites sw/c/mnist_data.h
python tests/run_c.py mnist # RISC-V GCC + Icarus Verilog: build the firmware, run it, check it
```

## SDRAM

[`rtl/hedwig_sdram.v`](rtl/hedwig_sdram.v) drives the ULX3S's 32 MiB SDRAM (16 bits wide, 4 banks).
Each 32-bit word is a burst of two columns at CAS latency 2; every access opens its row and
closes it with auto-precharge, and a refresh goes in every 7.2 us between accesses. The SDRAM is
clocked with the inverted system clock, so it samples commands mid-cycle.

[`sim/sdram_model.v`](sim/sdram_model.v) is a behavioural SDRAM written from the datasheet's
command table rather than from the controller. It stores the data and reports protocol errors:
accesses to a closed row, ACTIVE on an open bank, tRCD violations, refresh with a bank open or
too long without one, commands before the mode register is set.

`sw/c/sdram_test.c` writes 256 KiB of pseudo-random words (eight times the on-chip RAM), reads
them back and checks byte and halfword stores:

```
Hedwig SDRAM test: 256 KiB
  write: 10 cycles per word
  read : 16 cycles per word
  errors: 0
PASS: SDRAM reads back what was written
```

Those counts include the C loop around each access. Code still runs from the 32 KiB block RAM;
the SDRAM is for data.

```bash
python tests/run_c.py sdram_test
```

## Memory map

| Address | |
|---|---|
| `0x0000_0000` to `0x0000_7FFF` | RAM, 32 KiB (program and data) |
| `0x8000_0000` | LEDs |
| `0x8000_0004` | UART: write sends a byte, bit 0 of a read means busy |
| `0x8000_0008` | cycle counter |
| `0x4000_0000` to `0x41FF_FFFF` | SDRAM, 32 MiB |
| `0x8000_0010` to `0x8000_001C` | machine timer: `mtime`, `mtimecmp` |
| `0x9000_0000` to `0x9000_FFFF` | Clanker ([register map](https://github.com/dhrizzy/Clanker#register-map)) |

The CPU's data port is a pipelined Wishbone-style bus: a request is taken when `stb && !stall`
and answered with `ack`. The block RAM, the I/O registers and Clanker never stall and answer in
the next cycle, so they cost nothing extra. The SDRAM controller stalls while it is busy and acks
when its access is done.

During a DMA run Clanker drives the RAM's data port instead of the CPU, so the firmware only
polls Clanker until it is done; the simulation reports any CPU access to RAM in that window as
an error. Clanker's done flag is also wired to the CPU's external interrupt input.

## Numbers

On the ECP5-85F with Yosys and nextpnr it uses 16,757 LUTs (20%), 6,293 flip-flops, 68 DSP
multipliers (64 in Clanker, 4 in the CPU) and 48 block RAMs, SDRAM controller included. It closes
timing at 43.5 MHz, and the
board clock is 25 MHz.

## The firmware

[`sw/hedwig.S`](sw/hedwig.S) is plain RV32IM assembly, built with BZBZ's assembler. It fills A
(row-major) and B (column-major) with pseudo-random int8 values from an LCG, then:

1. copies A and B into Clanker's operand banks, starts it, waits for done and copies C back out
2. points Clanker's DMA at A, B and a result buffer in RAM and starts it in DMA mode
3. runs the simple CPU loop (`lb`, `mul`, `add`, addresses recomputed each step)
4. runs the optimised CPU loop (`lw` four values at a time, pointers bumped, loads scheduled
   ahead of their use)
5. compares all four results, prints the timings and lights every LED if they all match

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
rtl/          hedwig_soc.v (bus, address decode, peripherals), hedwig_sdram.v, hedwig_top.v (ULX3S)
ip/bzbz/      the CPU, copied from BZBZ
ip/clanker/   the accelerator, copied from Clanker
sw/           hedwig.S firmware, the assembler and the reference simulator
sw/c/         C flow (crt0, linker script, build.py) and the MNIST firmware
nn/           train.py: PyTorch training and int8 export
sim/          tb_hedwig.v boots the firmware and decodes the UART line; sdram_model.v
```

## License

MIT
