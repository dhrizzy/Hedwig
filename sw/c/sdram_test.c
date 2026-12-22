/* SDRAM test: fill 256 KiB (eight times the on-chip RAM) with pseudo-random words, read them all
 * back, then check byte and halfword writes (the SDRAM's byte masks). Prints the cycle cost of a
 * read and a write and lights every LED if nothing was wrong. */

#define LED    (*(volatile unsigned *)0x80000000)
#define UART   (*(volatile unsigned *)0x80000004)
#define CYCLES (*(volatile unsigned *)0x80000008)
#define SDRAM  ((volatile unsigned *)0x40000000)
#define WORDS  (256 * 1024 / 4)

static void putc_uart(char c)
{
    while (UART & 1)
        ;
    UART = (unsigned char)c;
}

static void puts_uart(const char *s)
{
    while (*s)
        putc_uart(*s++);
}

static void put_uint(unsigned v)
{
    char buf[11];
    int n = 0;
    do {
        buf[n++] = '0' + v % 10;
        v /= 10;
    } while (v);
    while (n)
        putc_uart(buf[--n]);
}

static unsigned next(unsigned x) { return x * 1664525u + 1013904223u; }

int main(void)
{
    unsigned errors = 0, x = 12345;
    puts_uart("\r\nHedwig SDRAM test: 256 KiB\r\n");

    unsigned t0 = CYCLES;
    for (unsigned i = 0; i < WORDS; i++) {
        x = next(x);
        SDRAM[i] = x;
    }
    unsigned t_write = CYCLES - t0;

    x = 12345;
    t0 = CYCLES;
    for (unsigned i = 0; i < WORDS; i++) {
        x = next(x);
        errors += SDRAM[i] != x;
    }
    unsigned t_read = CYCLES - t0;

    /* byte and halfword stores must touch only their own bytes */
    volatile unsigned char *b = (volatile unsigned char *)&SDRAM[100];
    volatile unsigned short *h = (volatile unsigned short *)&SDRAM[200];
    SDRAM[100] = 0x11223344;
    SDRAM[200] = 0x55667788;
    b[1] = 0xAA;
    b[3] = 0xBB;
    h[1] = 0xCCDD;
    errors += SDRAM[100] != 0xBB22AA44;
    errors += SDRAM[200] != 0xCCDD7788;
    errors += b[2] != 0x22 || h[0] != 0x7788;

    puts_uart("  write: ");
    put_uint(t_write / WORDS);
    puts_uart(" cycles per word\r\n  read : ");
    put_uint(t_read / WORDS);
    puts_uart(" cycles per word\r\n  errors: ");
    put_uint(errors);
    puts_uart("\r\n");
    if (errors == 0) {
        puts_uart("PASS: SDRAM reads back what was written\r\n");
        LED = 0xff;
    } else {
        puts_uart("FAIL\r\n");
        LED = 0x81;
    }
    return 0;
}
