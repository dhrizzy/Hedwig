# Hedwig demo firmware.
#
# Multiplies an 8x64 int8 matrix by a 64x8 one four ways and reports the cycles each took:
#   1. CPU, simple loop: lb per element, addresses recomputed every step
#   2. CPU, optimised loop: lw four int8 at a time, sign-extended with shifts
#   3. Clanker, with the CPU copying A and B in and C out through the register windows
#   4. Clanker in DMA mode, reading A and B from RAM and writing C back by itself
# All four results are compared with the simple loop's. LEDs: 0xff = all match, 0x81 = mismatch.

        .equ LED,     0x80000000
        .equ UART,    0x80000004
        .equ CYCLES,  0x80000008
        .equ NPU,     0x90000000
        .equ N,       8
        .equ K,       64
        .equ KMAX,    256
        .equ ABUF,    0x4000          # A, row-major:    A[i][k] at ABUF + i*K + k
        .equ BBUF,    0x4200          # B, column-major: B[k][j] at BBUF + j*K + k
        .equ CBUF,    0x4400          # results, C[i][j] at buf + 4*(i*N + j): simple CPU loop
        .equ OBUF,    0x4500          #   optimised CPU loop
        .equ NBUF,    0x4600          #   Clanker, copied out by the CPU
        .equ DBUF,    0x4700          #   Clanker, written by its DMA

start:  li    sp, 0x7ff0
        la    a0, banner
        call  puts

# ------------------------------------------------------------------ random operands
        li    t0, 0x2545f491          # LCG state
        li    t5, 1664525
        li    t6, 1013904223
        li    t1, ABUF
        li    t2, 2*N*K               # A and B are contiguous
fill:   mul   t0, t0, t5
        add   t0, t0, t6
        srli  t3, t0, 24
        sb    t3, 0(t1)
        addi  t1, t1, 1
        addi  t2, t2, -1
        bnez  t2, fill

        li    s0, NPU
        li    s4, CYCLES

# ------------------------------------------------------------------ 3. Clanker, CPU copies
        lw    s5, 0(s4)               # end-to-end start: before the operand copy
        li    a0, ABUF
        li    a1, 0x1000              # A window
        call  load_operand
        li    a0, BBUF
        li    a1, 0x2000              # B window
        call  load_operand
        li    t0, K
        sw    t0, 8(s0)               # K
        sw    zero, 12(s0)            # SHIFT

        lw    s1, 0(s4)               # compute start
        li    t0, 1
        sw    t0, 0(s0)               # go
npu_wait:
        lw    t0, 4(s0)
        andi  t0, t0, 2
        beqz  t0, npu_wait
        lw    t0, 0(s4)
        sub   s1, t0, s1              # s1 = array only, START to DONE
        li    t1, 0x3000
        add   t1, s0, t1              # C window
        li    t2, NBUF
        li    t3, N*N
copy_c: lw    a0, 0(t1)
        sw    a0, 0(t2)
        addi  t1, t1, 4
        addi  t2, t2, 4
        addi  t3, t3, -1
        bnez  t3, copy_c
        lw    t0, 0(s4)
        sub   s5, t0, s5              # s5 = Clanker with CPU copy, end to end

# ------------------------------------------------------------------ 4. Clanker, DMA
# Only Clanker registers are touched until it is done: it owns the RAM data port meanwhile.
        lw    s7, 0(s4)
        li    t0, ABUF
        sw    t0, 0x18(s0)            # A_ADDR
        li    t0, BBUF
        sw    t0, 0x1c(s0)            # B_ADDR
        li    t0, DBUF
        sw    t0, 0x20(s0)            # C_ADDR
        li    t0, 5                   # start + DMA
        sw    t0, 0(s0)
dma_wait:
        lw    t0, 4(s0)
        andi  t0, t0, 2
        beqz  t0, dma_wait
        lw    t0, 0(s4)
        sub   s7, t0, s7              # s7 = Clanker with DMA, end to end

# ------------------------------------------------------------------ 1. CPU, simple loop
        lw    s2, 0(s4)
        li    t0, 0                   # i
cpu_i:  li    t1, 0                   # j
cpu_j:  li    t2, 0                   # k
        li    t3, 0                   # acc
        li    a0, K
        mul   a1, t0, a0
        li    a2, ABUF
        add   a1, a1, a2              # &A[i][0]
        mul   a3, t1, a0
        li    a2, BBUF
        add   a3, a3, a2              # &B[0][j]
cpu_k:  add   a4, a1, t2
        lb    a4, 0(a4)
        add   a5, a3, t2
        lb    a5, 0(a5)
        mul   a4, a4, a5
        add   t3, t3, a4
        addi  t2, t2, 1
        blt   t2, a0, cpu_k
        slli  a4, t0, 3
        add   a4, a4, t1
        slli  a4, a4, 2
        li    a2, CBUF
        add   a4, a4, a2
        sw    t3, 0(a4)
        addi  t1, t1, 1
        li    a2, N
        blt   t1, a2, cpu_j
        addi  t0, t0, 1
        blt   t0, a2, cpu_i
        lw    t0, 0(s4)
        sub   s2, t0, s2              # s2 = simple CPU loop

# ------------------------------------------------------------------ 2. CPU, optimised loop
# One lw brings four int8 of A and one brings four of B; each byte is sign-extended with a
# shift pair. The loads sit three instructions ahead of their first use, past the load-use
# bubbles, and pointers are bumped instead of recomputed.
        lw    s6, 0(s4)
        li    a6, ABUF                # row of A
        li    a7, OBUF                # next result
        li    s8, N                   # rows left
opt_i:  li    s9, BBUF                # column of B
        li    s10, N                  # columns left
opt_j:  mv    a1, a6
        mv    a3, s9
        li    t3, 0                   # acc
        li    t2, K/4                 # words left
opt_k:  lw    a4, 0(a1)
        lw    a5, 0(a3)
        addi  a1, a1, 4
        addi  a3, a3, 4
        slli  t0, a4, 24
        srai  t0, t0, 24
        slli  t1, a5, 24
        srai  t1, t1, 24
        mul   t0, t0, t1
        add   t3, t3, t0
        slli  t0, a4, 16
        srai  t0, t0, 24
        slli  t1, a5, 16
        srai  t1, t1, 24
        mul   t0, t0, t1
        add   t3, t3, t0
        slli  t0, a4, 8
        srai  t0, t0, 24
        slli  t1, a5, 8
        srai  t1, t1, 24
        mul   t0, t0, t1
        add   t3, t3, t0
        srai  t0, a4, 24
        srai  t1, a5, 24
        mul   t0, t0, t1
        add   t3, t3, t0
        addi  t2, t2, -1
        bnez  t2, opt_k
        sw    t3, 0(a7)
        addi  a7, a7, 4
        addi  s9, s9, K
        addi  s10, s10, -1
        bnez  s10, opt_j
        addi  a6, a6, K
        addi  s8, s8, -1
        bnez  s8, opt_i
        lw    t0, 0(s4)
        sub   s6, t0, s6              # s6 = optimised CPU loop

# ------------------------------------------------------------------ compare with the simple loop
        li    s3, 0                   # mismatches
        li    t0, 0
cmp:    slli  t1, t0, 2
        li    t2, CBUF
        add   t2, t2, t1
        lw    a0, 0(t2)               # reference
        lw    a1, OBUF-CBUF(t2)
        lw    a2, NBUF-CBUF(t2)
        lw    a3, DBUF-CBUF(t2)
        beq   a0, a1, cmp_1
        addi  s3, s3, 1
cmp_1:  beq   a0, a2, cmp_2
        addi  s3, s3, 1
cmp_2:  beq   a0, a3, cmp_3
        addi  s3, s3, 1
cmp_3:  addi  t0, t0, 1
        li    t1, N*N
        blt   t0, t1, cmp

# ------------------------------------------------------------------ report
        la    a0, msg_simple
        mv    a1, s2
        call  print_line
        la    a0, msg_opt
        mv    a1, s6
        call  print_line
        la    a0, msg_copy
        mv    a1, s5
        call  print_line
        la    a0, msg_array
        mv    a1, s1
        call  print_line
        la    a0, msg_dma
        mv    a1, s7
        call  print_line

        la    a0, msg_vs_opt          # speed-ups over the optimised CPU loop
        call  puts
        divu  a0, s6, s7
        call  print_uint
        la    a0, msg_x_dma
        call  puts
        divu  a0, s6, s5
        call  print_uint
        la    a0, msg_x_copy
        call  puts
        la    a0, msg_vs_simple       # and over the simple one
        call  puts
        divu  a0, s2, s7
        call  print_uint
        la    a0, msg_x_dma
        call  puts
        divu  a0, s2, s5
        call  print_uint
        la    a0, msg_x_copy
        call  puts

        bnez  s3, failed
        la    a0, msg_pass
        call  puts
        li    t0, LED                 # after the call: putc uses t0
        li    t1, 0xff
        sw    t1, 0(t0)
        ecall
failed: la    a0, msg_fail
        call  puts
        mv    a0, s3
        call  print_uint
        la    a0, msg_nl
        call  puts
        li    t0, LED
        li    t1, 0x81
        sw    t1, 0(t0)
        ecall

# load_operand(src = a0, window = a1): copy 8 rows/columns of K int8 into a Clanker bank
load_operand:
        li    t0, 0                   # row / column
lo_row: li    t1, 0                   # byte offset within it
lo_w:   lw    t2, 0(a0)
        slli  t3, t0, 8               # * KMAX bytes per bank
        add   t3, t3, t1
        add   t3, t3, a1
        add   t3, t3, s0
        sw    t2, 0(t3)
        addi  a0, a0, 4
        addi  t1, t1, 4
        li    t4, K
        blt   t1, t4, lo_w
        addi  t0, t0, 1
        li    t4, N
        blt   t0, t4, lo_row
        ret

# ------------------------------------------------------------------ console helpers
putc:   li    t0, UART
putc_w: lw    t1, 0(t0)
        bnez  t1, putc_w
        sw    a0, 0(t0)
        ret

puts:   addi  sp, sp, -8
        sw    ra, 4(sp)
        sw    s0, 0(sp)
        mv    s0, a0
puts_l: lbu   a0, 0(s0)
        beqz  a0, puts_d
        call  putc
        addi  s0, s0, 1
        j     puts_l
puts_d: lw    s0, 0(sp)
        lw    ra, 4(sp)
        addi  sp, sp, 8
        ret

print_uint:
        addi  sp, sp, -24
        sw    ra, 20(sp)
        mv    t2, sp
        li    t3, 10
pu_div: remu  t4, a0, t3
        addi  t4, t4, 48
        sb    t4, 0(t2)
        addi  t2, t2, 1
        divu  a0, a0, t3
        bnez  a0, pu_div
pu_out: addi  t2, t2, -1
        lbu   a0, 0(t2)
        sw    t2, 16(sp)
        call  putc
        lw    t2, 16(sp)
        bne   t2, sp, pu_out
        lw    ra, 20(sp)
        addi  sp, sp, 24
        ret

# print_line(label = a0, cycles = a1): "<label><cycles> cycles\r\n"
print_line:
        addi  sp, sp, -8
        sw    ra, 4(sp)
        sw    a1, 0(sp)
        call  puts
        lw    a0, 0(sp)
        call  print_uint
        la    a0, msg_cycles
        call  puts
        lw    ra, 4(sp)
        addi  sp, sp, 8
        ret

banner:        .string "\r\nHedwig SoC: BZBZ RV32IM + Clanker 8x8 NPU\r\n8x64 * 64x8 int8 matrix multiply\r\n"
msg_simple:    .string "  CPU, simple loop          : "
msg_opt:       .string "  CPU, optimised loop       : "
msg_copy:      .string "  Clanker, CPU copies data  : "
msg_array:     .string "    of which the array runs : "
msg_dma:       .string "  Clanker, DMA              : "
msg_cycles:    .string " cycles\r\n"
msg_vs_opt:    .string "  speed-up vs optimised CPU : "
msg_vs_simple: .string "  speed-up vs simple CPU    : "
msg_x_dma:     .string "x with DMA, "
msg_x_copy:    .string "x with CPU copy\r\n"
msg_pass:      .string "PASS: all 64 results match in all four runs\r\n"
msg_fail:      .string "FAIL: mismatches = "
msg_nl:        .string "\r\n"
