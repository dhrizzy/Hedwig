# Startup for C programs on Hedwig: stack at the top of RAM, .bss cleared, main(), then ecall,
# which stops the core (no trap handler is installed yet).
        .section .text.start
        .globl  _start
_start: la      sp, __stack_top
        la      t0, __bss_start
        la      t1, __bss_end
1:      bgeu    t0, t1, 2f
        sw      zero, 0(t0)
        addi    t0, t0, 4
        j       1b
2:      call    main
        ecall
3:      j       3b
