/* MNIST on Hedwig: the same int8 MLP (196 -> 32 -> 10) run on the CPU and on Clanker.
 *
 * Both paths must give exactly the predictions of the Python int8 model (nn/train.py), which are
 * built into mnist_data.h next to the weights and the first 64 test images.
 *
 * Clanker works on 8x8 output tiles. Layer 1 takes a batch of 8 images (A, 8 x 196) against
 * 8 hidden units at a time (B, 196 x 8): four DMA runs per batch, each with bias, shift and ReLU
 * done by Clanker's post-processing, the int8 results read from its Q window. Layer 2 is the
 * 8 x 32 hidden batch against 8 outputs at a time: two runs, int32 results written to RAM by DMA,
 * plus the output bias on the CPU.
 */
#include "mnist_data.h"

#define LED    (*(volatile unsigned *)0x80000000)
#define UART   (*(volatile unsigned *)0x80000004)
#define CYCLES (*(volatile unsigned *)0x80000008)
#define NPU    ((volatile unsigned *)0x90000000)

enum { CTRL = 0, STATUS = 1, K = 2, SHIFT = 3, A_ADDR = 6, B_ADDR = 7, C_ADDR = 8, BIAS = 0x40, Q = 0x1000 };
enum { BATCH = 8 };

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

static int argmax(const int *v, int n)
{
    int best = 0;
    for (int i = 1; i < n; i++)
        if (v[i] > v[best])
            best = i;
    return best;
}

/* ------------------------------------------------------------------ CPU */
static int classify_cpu(const signed char *x)
{
    signed char h[N_HIDDEN];
    int out[N_OUT];
    for (int j = 0; j < N_HIDDEN; j++) {
        const signed char *w = &w1t[j * N_IN];
        int acc = b1[j];
        for (int k = 0; k < N_IN; k++)
            acc += x[k] * w[k];
        acc >>= SHIFT1;                       /* arithmetic shift, as Clanker does */
        h[j] = acc < 0 ? 0 : acc > 127 ? 127 : acc;
    }
    for (int o = 0; o < N_OUT; o++) {
        const signed char *w = &w2t[o * N_HIDDEN];
        int acc = b2[o];
        for (int j = 0; j < N_HIDDEN; j++)
            acc += h[j] * w[j];
        out[o] = acc;
    }
    return argmax(out, N_OUT);
}

/* ------------------------------------------------------------------ Clanker */
static int c_tile[BATCH * BATCH];
static signed char hidden[BATCH][N_HIDDEN] __attribute__((aligned(4)));

/* One DMA run: A (8 x k, row-major) times B (k x 8, column-major). While it runs Clanker owns
   the RAM's data port, so the wait loop touches nothing but Clanker's registers. */
static void npu_run(const void *a, const void *b, int k, int shift, int relu, const int *bias)
{
    for (int j = 0; j < BATCH; j++)
        NPU[BIAS + j] = bias ? bias[j] : 0;
    NPU[K] = k;
    NPU[SHIFT] = shift;
    NPU[A_ADDR] = (unsigned)a;
    NPU[B_ADDR] = (unsigned)b;
    NPU[C_ADDR] = (unsigned)c_tile;
    NPU[CTRL] = 1 | (relu << 1) | 4;
    while (!(NPU[STATUS] & 2))
        ;
}

static void classify_npu(const signed char *x, unsigned char *pred)
{
    for (int t = 0; t < N_HIDDEN / BATCH; t++) {
        npu_run(x, &w1t[t * BATCH * N_IN], N_IN, SHIFT1, 1, &b1[t * BATCH]);
        for (int i = 0; i < BATCH; i++)
            for (int j = 0; j < BATCH; j++)
                hidden[i][t * BATCH + j] = (signed char)NPU[Q + i * BATCH + j];
    }
    int out[BATCH][16];
    for (int t = 0; t < 2; t++) {
        npu_run(hidden, &w2t[t * BATCH * N_HIDDEN], N_HIDDEN, 0, 0, 0);
        for (int i = 0; i < BATCH; i++)
            for (int j = 0; j < BATCH; j++)
                out[i][t * BATCH + j] = c_tile[i * BATCH + j];
    }
    for (int i = 0; i < BATCH; i++) {
        for (int o = 0; o < N_OUT; o++)
            out[i][o] += b2[o];
        pred[i] = argmax(out[i], N_OUT);
    }
}

/* ------------------------------------------------------------------ main */
static void report(const char *name, const unsigned char *pred, unsigned cycles, int *mismatch)
{
    int correct = 0;
    *mismatch = 0;
    for (int n = 0; n < N_IMAGES; n++) {
        correct += pred[n] == labels[n];
        *mismatch += pred[n] != expected[n];
    }
    puts_uart(name);
    put_uint(correct);
    puts_uart("/");
    put_uint(N_IMAGES);
    puts_uart(" correct, ");
    put_uint(cycles / N_IMAGES);
    puts_uart(" cycles per image, ");
    put_uint(*mismatch);
    puts_uart(" differ from the Python int8 model\r\n");
}

int main(void)
{
    static unsigned char pred_cpu[N_IMAGES], pred_npu[N_IMAGES];
    puts_uart("\r\nHedwig MNIST: int8 MLP 196-32-10, first 64 test images\r\n");

    unsigned t0 = CYCLES;
    for (int n = 0; n < N_IMAGES; n++)
        pred_cpu[n] = classify_cpu(&images[n * N_IN]);
    unsigned t_cpu = CYCLES - t0;

    t0 = CYCLES;
    for (int n = 0; n < N_IMAGES; n += BATCH)
        classify_npu(&images[n * N_IN], &pred_npu[n]);
    unsigned t_npu = CYCLES - t0;

    int bad_cpu, bad_npu;
    report("  CPU     : ", pred_cpu, t_cpu, &bad_cpu);
    report("  Clanker : ", pred_npu, t_npu, &bad_npu);
    puts_uart("  speed-up: ");
    put_uint(t_cpu / t_npu);
    puts_uart("x\r\n");
    if (bad_cpu == 0 && bad_npu == 0) {
        puts_uart("PASS: both match the Python int8 model on every image\r\n");
        LED = 0xff;
    } else {
        puts_uart("FAIL\r\n");
        LED = 0x81;
    }
    return 0;
}
