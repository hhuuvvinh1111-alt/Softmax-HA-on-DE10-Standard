/* =============================================================================
 * soc_softmax.c
 * -----------------------------------------------------------------------------
 * Chuong trinh dieu khien va benchmark IP Softmax tren DE10-Standard (Cyclone V)
 * Hop nhat:
 *   - Lop phan cung DE10-Standard: F2H SDRAM unlock, LW Bridge, mSGDMA, Q4.12->Q1.15
 *   - Bo benchmark 9 mode tu dong, xorshift32, Top-5, KL divergence, bang tong ket
 *
 * Luong du lieu phan cung:
 *   DDR (Input Q4.12) --[rx_dma (MM->ST)]--> ip_softmax_0
 *                     --[tx_dma (ST->MM)]--> DDR (Output Q1.15)
 *
 * Bien dich tren DE10-Standard Linux:
 *   gcc -O2 -Wall soc_softmax.c -o soc_softmax -lm
 *
 * Cach chay (can quyen root):
 *   sudo ./soc_softmax              (Chay benchmark tu dong tat ca 9 mode)
 *   sudo ./soc_softmax bench        (Chay benchmark tu dong tat ca 9 mode)
 *   sudo ./soc_softmax 8192         (Chay don vector ngau nhien N = 8192)
 *   sudo ./soc_softmax input.hex    (Chay don vector doc tu file .hex)
 * =============================================================================
 */

#define _DEFAULT_SOURCE
#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>
#include <fcntl.h>
#include <unistd.h>
#include <sys/mman.h>
#include <math.h>
#include <time.h>

/* ---------------------------------------------------------------------------
 * 1. DIA CHI PHAN CUNG (tu Qsys Address Map - DE10-Standard)
 * ------------------------------------------------------------------------- */
#define LW_BRIDGE_BASE          0xFF200000UL
#define LW_BRIDGE_SPAN          0x00200000UL

#define IP_SOFTMAX_BASE         0x00000000UL
#define DMA_SOFTMAX_RX_CSR      0x00000040UL
#define DMA_SOFTMAX_TX_CSR      0x00000060UL
#define DMA_SOFTMAX_TX_DESC     0x00000080UL
#define DMA_SOFTMAX_RX_DESC     0x00000090UL

/* ---------------------------------------------------------------------------
 * 2. THANH GHI mSGDMA CHUAN
 * ------------------------------------------------------------------------- */
#define MSGDMA_CSR_STATUS           0x00
#define MSGDMA_CSR_CONTROL          0x04

#define MSGDMA_STATUS_BUSY                  (1u << 0)
#define MSGDMA_STATUS_DESC_BUF_EMPTY        (1u << 1)
#define MSGDMA_STATUS_DESC_BUF_FULL         (1u << 2)
#define MSGDMA_STATUS_RESP_BUF_EMPTY        (1u << 3)
#define MSGDMA_STATUS_RESP_BUF_FULL         (1u << 4)
#define MSGDMA_STATUS_STOPPED               (1u << 5)
#define MSGDMA_STATUS_RESETTING             (1u << 6)
#define MSGDMA_STATUS_STOPPED_ON_ERROR      (1u << 7)
#define MSGDMA_STATUS_STOPPED_ON_EARLY_TERM (1u << 8)
#define MSGDMA_STATUS_IRQ                   (1u << 9)

#define MSGDMA_CTRL_RESET              (1u << 1)

#define MSGDMA_DESC_READ_ADDR    0x00
#define MSGDMA_DESC_WRITE_ADDR   0x04
#define MSGDMA_DESC_LENGTH       0x08
#define MSGDMA_DESC_CONTROL      0x0C

#define MSGDMA_DESC_GEN_SOP      (1u << 8)
#define MSGDMA_DESC_GEN_EOP      (1u << 9)
#define MSGDMA_DESC_END_ON_EOP   (1u << 12)
#define MSGDMA_DESC_GO           (1u << 31)

/* ---------------------------------------------------------------------------
 * 3. THANH GHI IP SOFTMAX (theo softmax_wrapper.sv)
 * ------------------------------------------------------------------------- */
#define SM_REG_CTRL      0x00   /* Word 0: bit0=START (pulse), bit2=IRQ_EN     */
#define SM_REG_STATUS    0x04   /* Word 1: bit0=busy, bit1=done (W1C), bit2=err*/
#define SM_REG_N         0x08   /* Word 2: Chieu dai vector N (1..32768)       */
#define SM_REG_CYCLES    0x0C   /* Word 3: Bo dem chu ky clock (50 MHz)        */

#define SM_CTRL_START    (1u << 0)
#define SM_CTRL_SOFT_RST (1u << 1)
#define SM_CTRL_IRQ_EN   (1u << 2)
#define SM_STAT_BUSY     (1u << 0)
#define SM_STAT_DONE     (1u << 1)
#define SM_STAT_ERR      (1u << 2)

/* ---------------------------------------------------------------------------
 * 4. THAM SO BAI TOAN, Q-FORMAT & BENCHMARK
 * ------------------------------------------------------------------------- */
#define K_DIM            32
#define BEAT_BYTES       64              /* 512-bit = 32 x 16-bit = 64 Bytes  */
#define N_MAX            32768
#define DEFAULT_N        4096

#define IN_SCALE         4096.0          /* Q4.12 (FRAC_W = 12)               */
#define OUT_SCALE        32768.0         /* Q1.15 (FRAC_O_W = 15)             */
#define ONE_LSB_Q115     (1.0 / 32768.0) /* 1 LSB cua Q1.15                   */
#define Q412_MIN_VAL     (-5.5)          /* Gioi han an toan pre_process (SAFE_LIM = -22528) */
#define Q412_MAX_VAL     (5.5)           /* Gioi han an toan pre_process (SAFE_LIM = +22528) */
#define FPGA_CLK_HZ      50000000.0      /* 50 MHz                            */

#define NUM_ROWS         4096
#define BATCH_ROWS       64              /* Xu ly theo lo 64 hang (~24 MB max RAM) */
#define MODE8_SAMPLES    10000
#define ROW_LEN          4096
#define MODE8_ROW_LEN    8192
#define ROW_BYTES        (ROW_LEN * sizeof(int16_t)) /* 8192 Bytes / row      */
#define TOP_K            5
#define KL_EPS           1e-12
#define NUM_MODES        9

/* ---------------------------------------------------------------------------
 * 5. VUNG DDR DUNG CHUNG VOI PHAN CUNG
 * ------------------------------------------------------------------------- */
#define RESERVED_DDR_PHYS_BASE  0x3E000000UL
#define RESERVED_DDR_SIZE       0x00100000UL   /* 1 MB                      */

#define OFF_IN                  0x00000UL      /* Toi da 32768 * 2 = 64 KB  */
#define OFF_OUT                 0x20000UL      /* Toi da 32768 * 2 = 64 KB  */

/* ---------------------------------------------------------------------------
 * 6. FILE DAU RA & DEBUG (cho che do don vector)
 * ------------------------------------------------------------------------- */
#define RNG_SEED             42U
#define RNG_RANGE_MIN        (-5.0)
#define RNG_RANGE_MAX        (5.0)
#define PREVIEW_LEN          8

#define OUTPUT_DIR           "."
#define GOLDEN_OUT_FILE      "golden_output.txt"
#define HW_OUT_FILE          "hw_output.txt"
#define GOLDEN_OUT_HEX_FILE  "golden_output_hex.txt"
#define HW_OUT_HEX_FILE      "hw_output_hex.txt"

static int g_verbose = 0;
#define DBG(fmt, ...) do { if (g_verbose) printf(fmt, ##__VA_ARGS__); } while (0)

/* =============================================================================
 * CHUYEN DOI Q4.12 <-> DOUBLE & Q1.15 -> DOUBLE
 * ============================================================================= */
static inline double q412_to_double(int16_t raw)
{
    return (double)raw / IN_SCALE;
}

static inline int16_t double_to_q412(double v)
{
    double q = v * IN_SCALE;
    if (q >  32767.0) q =  32767.0;
    if (q < -32768.0) q = -32768.0;
    return (int16_t)lround(q);
}

static inline double q115_to_double(int16_t raw)
{
    if (raw < 0) return 0.0;
    return (double)raw / OUT_SCALE;
}

/* =============================================================================
 * PRNG XORSHIFT32 (Deterministic)
 * ============================================================================= */
static uint32_t xorshift32(uint32_t *state)
{
    uint32_t x = *state;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    *state = x;
    return x;
}

static double xorshift_uniform(uint32_t *rng, double lo, double hi)
{
    uint32_t r = xorshift32(rng) >> 8;
    double f = (double)r / (double)(1U << 24);
    return lo + f * (hi - lo);
}

static double xorshift_gaussian(uint32_t *rng, double sigma)
{
    double u1 = xorshift_uniform(rng, 1e-9, 1.0);
    double u2 = xorshift_uniform(rng, 0.0,  1.0);
    double z  = sqrt(-2.0 * log(u1)) * cos(2.0 * 3.14159265358979323846 * u2);
    return z * sigma;
}

/* =============================================================================
 * DO THOI GIAN (NANOSECOND & SECOND)
 * ============================================================================= */
static long long get_ns(struct timespec t1, struct timespec t2)
{
    return (long long)(t2.tv_sec - t1.tv_sec) * 1000000000LL
         + (t2.tv_nsec - t1.tv_nsec);
}

static double dbg_now_sec(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec + (double)ts.tv_nsec * 1e-9;
}

/* =============================================================================
 * CAU TRUC VA HAM TRUY CAP PHAN CUNG
 * ============================================================================= */
typedef struct {
    int      mem_fd;
    void    *lw_virt;
    void    *ddr_virt;
    uint32_t ddr_phys;
} hw_ctx_t;

static inline uint32_t rd32(void *base, uint32_t off)
{
    return *(volatile uint32_t *)((uint8_t *)base + off);
}

static inline void wr32(void *base, uint32_t off, uint32_t val)
{
    *(volatile uint32_t *)((uint8_t *)base + off) = val;
}

static inline void *ddr_v(hw_ctx_t *ctx, uint32_t off)
{
    return (uint8_t *)ctx->ddr_virt + off;
}

static inline uint32_t ddr_p(hw_ctx_t *ctx, uint32_t off)
{
    return ctx->ddr_phys + off;
}

/* =============================================================================
 * DEBUG: GIAI MA THANH GHI STATUS & THONG KE VECTOR
 * ============================================================================= */
static void dbg_dump_softmax_status(hw_ctx_t *ctx, const char *tag)
{
    if (!g_verbose) return;
    void *base = (uint8_t *)ctx->lw_virt + IP_SOFTMAX_BASE;
    uint32_t st  = rd32(base, SM_REG_STATUS);
    uint32_t n   = rd32(base, SM_REG_N);
    uint32_t cyc = rd32(base, SM_REG_CYCLES);
    printf("    [DBG][Softmax][%-14s] STATUS=0x%08X  busy=%u done=%u err=%u N=%u cycles=%u\n",
           tag, st,
           (st & SM_STAT_BUSY) ? 1u : 0u,
           (st & SM_STAT_DONE) ? 1u : 0u,
           (st & SM_STAT_ERR)  ? 1u : 0u,
           n, cyc);
}

static void dbg_dump_dma_status(hw_ctx_t *ctx, uint32_t csr_off, const char *tag)
{
    void *csr = (uint8_t *)ctx->lw_virt + csr_off;
    uint32_t st = rd32(csr, MSGDMA_CSR_STATUS);
    fprintf(stderr, "    [DBG][msgDMA][%-14s] csr=0x%03X STATUS=0x%08X "
            "(busy=%u desc_empty=%u stopped=%u resetting=%u err=%u)\n",
            tag, csr_off, st,
            (st & MSGDMA_STATUS_BUSY) ? 1u : 0u,
            (st & MSGDMA_STATUS_DESC_BUF_EMPTY) ? 1u : 0u,
            (st & MSGDMA_STATUS_STOPPED) ? 1u : 0u,
            (st & MSGDMA_STATUS_RESETTING) ? 1u : 0u,
            (st & MSGDMA_STATUS_STOPPED_ON_ERROR) ? 1u : 0u);
}

static void dbg_vector_stats(const char *name, const int16_t *vec, uint32_t n, double scale)
{
    if (!g_verbose) return;
    int16_t vmin = vec[0], vmax = vec[0];
    int64_t sum = 0, sum_abs = 0;
    for (uint32_t i = 0; i < n; i++) {
        int16_t v = vec[i];
        if (v < vmin) vmin = v;
        if (v > vmax) vmax = v;
        sum += v;
        sum_abs += (v < 0) ? -(int64_t)v : (int64_t)v;
    }
    double mean     = (double)sum / n / scale;
    double mean_abs = (double)sum_abs / n / scale;
    printf("    [DBG][Vector] %-12s min=%6d(%.4f) max=%6d(%.4f) mean=%.6f mean|x|=%.6f\n",
           name, vmin, vmin / scale, vmax, vmax / scale, mean, mean_abs);
}

/* =============================================================================
 * SOFT-RESET mSGDMA
 * ============================================================================= */
static int msgdma_soft_reset(hw_ctx_t *ctx, uint32_t csr_off, const char *tag)
{
    void *csr = (uint8_t *)ctx->lw_virt + csr_off;
    uint32_t timeout = 200000;

    DBG("    [DBG][msgDMA][%-14s] RESET (STATUS truoc: 0x%08X)\n",
        tag, rd32(csr, MSGDMA_CSR_STATUS));

    wr32(csr, MSGDMA_CSR_CONTROL, MSGDMA_CTRL_RESET);
    while ((rd32(csr, MSGDMA_CSR_STATUS) & MSGDMA_STATUS_RESETTING) && --timeout) ;
    if (!timeout) {
        fprintf(stderr, "[msgdma][%s] TIMEOUT cho RESETTING=0\n", tag);
        dbg_dump_dma_status(ctx, csr_off, tag);
        return -1;
    }

    wr32(csr, MSGDMA_CSR_CONTROL, 0);
    DBG("    [DBG][msgDMA][%-14s] RESET xong (STATUS sau: 0x%08X)\n",
        tag, rd32(csr, MSGDMA_CSR_STATUS));
    return 0;
}

static int hw_reset_all_dma(hw_ctx_t *ctx)
{
    DBG("\n[DBG] ===== SOFT-RESET TAT CA KENH mSGDMA =====\n");
    if (msgdma_soft_reset(ctx, DMA_SOFTMAX_RX_CSR, "RX_DMA") != 0) return -1;
    if (msgdma_soft_reset(ctx, DMA_SOFTMAX_TX_CSR, "TX_DMA") != 0) return -1;
    return 0;
}

/* =============================================================================
 * MO / DONG ANH XA + MO KHOA CONG F2H SDRAM
 * ============================================================================= */
static int hw_open(hw_ctx_t *ctx)
{
    memset(ctx, 0, sizeof(*ctx));
    ctx->mem_fd = open("/dev/mem", O_RDWR | O_SYNC);
    if (ctx->mem_fd < 0) { perror("open /dev/mem"); return -1; }

    ctx->lw_virt = mmap(NULL, LW_BRIDGE_SPAN, PROT_READ | PROT_WRITE,
                        MAP_SHARED, ctx->mem_fd, LW_BRIDGE_BASE);
    if (ctx->lw_virt == MAP_FAILED) {
        perror("mmap LW bridge");
        close(ctx->mem_fd);
        return -1;
    }

    ctx->ddr_virt = mmap(NULL, RESERVED_DDR_SIZE, PROT_READ | PROT_WRITE,
                         MAP_SHARED, ctx->mem_fd, RESERVED_DDR_PHYS_BASE);
    if (ctx->ddr_virt == MAP_FAILED) {
        perror("mmap DDR");
        munmap(ctx->lw_virt, LW_BRIDGE_SPAN);
        close(ctx->mem_fd);
        return -1;
    }
    ctx->ddr_phys = (uint32_t)RESERVED_DDR_PHYS_BASE;

    /* MO KHOA CONG F2H SDRAM (fpgaportrst chi co 14 bit [13:0] = 0x3FFF) */
    void *sdr = mmap(NULL, 0x10000, PROT_READ | PROT_WRITE,
                     MAP_SHARED, ctx->mem_fd, 0xFFC20000);
    if (sdr != MAP_FAILED) {
        volatile uint32_t *fpgaportrst = (uint32_t *)((uint8_t *)sdr + 0x5080);
        volatile uint32_t *staticcfg   = (uint32_t *)((uint8_t *)sdr + 0x505C);
        uint32_t cur_rst = *fpgaportrst;
        if ((cur_rst & 0x3FFFU) != 0x3FFFU) {
            *fpgaportrst = 0x00000000;
            *staticcfg |= (1U << 3);
            while ((*staticcfg & (1U << 3)) != 0) { }
            *fpgaportrst = 0x3FFFU;
            printf("[INFO] Da mo khoa cong F2H SDRAM (truoc=0x%08X, sau=0x%08X)!\n",
                   cur_rst, *fpgaportrst);
        } else {
            printf("[INFO] Cong F2H SDRAM da mo san (0x%08X).\n", cur_rst);
        }
        munmap(sdr, 0x10000);
    }

    return 0;
}

static void hw_close(hw_ctx_t *ctx)
{
    if (ctx->lw_virt)  munmap(ctx->lw_virt, LW_BRIDGE_SPAN);
    if (ctx->ddr_virt) munmap(ctx->ddr_virt, RESERVED_DDR_SIZE);
    if (ctx->mem_fd >= 0) close(ctx->mem_fd);
}

/* =============================================================================
 * MSGDMA START / WAIT
 * ============================================================================= */
static int msgdma_start(hw_ctx_t *ctx, uint32_t csr_off, uint32_t desc_off,
                        uint32_t src_phys, uint32_t dst_phys, uint32_t len_bytes,
                        uint32_t ctrl_flags, const char *tag)
{
    void *csr  = (uint8_t *)ctx->lw_virt + csr_off;
    void *desc = (uint8_t *)ctx->lw_virt + desc_off;
    uint32_t timeout = 2000000;

    while ((rd32(csr, MSGDMA_CSR_STATUS) & MSGDMA_STATUS_BUSY) && --timeout) ;
    if (!timeout) {
        fprintf(stderr, "[msgdma][%s] TIMEOUT cho idle\n", tag);
        dbg_dump_dma_status(ctx, csr_off, tag);
        return -1;
    }

    DBG("    [DBG][msgDMA][%-14s] START src=0x%08X dst=0x%08X len=%u ctrl=0x%08X\n",
        tag, src_phys, dst_phys, len_bytes, ctrl_flags);

    wr32(desc, MSGDMA_DESC_READ_ADDR,  src_phys);
    wr32(desc, MSGDMA_DESC_WRITE_ADDR, dst_phys);
    wr32(desc, MSGDMA_DESC_LENGTH,     len_bytes);
    wr32(desc, MSGDMA_DESC_CONTROL,    ctrl_flags);
    return 0;
}

static int msgdma_wait(hw_ctx_t *ctx, uint32_t csr_off, const char *tag)
{
    void *csr = (uint8_t *)ctx->lw_virt + csr_off;
    uint32_t timeout = 5000000;

    while ((rd32(csr, MSGDMA_CSR_STATUS) & MSGDMA_STATUS_BUSY) && --timeout) ;
    if (!timeout) {
        fprintf(stderr, "[msgdma][%s] TIMEOUT cho done\n", tag);
        dbg_dump_dma_status(ctx, csr_off, tag);
        return -1;
    }
    return 0;
}

/* =============================================================================
 * THUC THI 1 VECTOR TREN PHAN CUNG (Do chinh xac thoi gian E2E)
 * ============================================================================= */
static int softmax_hw_exec_core(hw_ctx_t *ctx, const int16_t *in_vec, int16_t *out_vec,
                                uint32_t n, uint32_t *out_cycles, long long *out_e2e_ns)
{
    void *sm_base = (uint8_t *)ctx->lw_virt + IP_SOFTMAX_BASE;
    uint32_t total_beats = (n + K_DIM - 1) / K_DIM;
    uint32_t byte_len    = total_beats * BEAT_BYTES;

    /* Xoa padding beat cuoi neu n khong chia het cho K_DIM */
    if (byte_len > n * sizeof(int16_t)) {
        memset((uint8_t *)ddr_v(ctx, OFF_IN) + n * sizeof(int16_t),
               0, byte_len - n * sizeof(int16_t));
    }

    struct timespec t0, t1;
    clock_gettime(CLOCK_MONOTONIC, &t0);

    /* 1. Nap du lieu dau vao tu RAM sang DDR danh rieng */
    memcpy(ddr_v(ctx, OFF_IN), in_vec, n * sizeof(int16_t));
    __sync_synchronize();

    /* 2. Soft-reset 2 kenh DMA + IP Softmax ve trang thai sach */
    if (msgdma_soft_reset(ctx, DMA_SOFTMAX_RX_CSR, "RX_DMA") != 0) return -1;
    if (msgdma_soft_reset(ctx, DMA_SOFTMAX_TX_CSR, "TX_DMA") != 0) return -1;
    wr32(sm_base, SM_REG_CTRL, SM_CTRL_SOFT_RST);
    (void)rd32(sm_base, SM_REG_STATUS); /* dam bao pulse reset da hoan tat */
    wr32(sm_base, SM_REG_STATUS, SM_STAT_DONE);
    wr32(sm_base, SM_REG_N, n);

    /* 3. Khoi dong TX_DMA (ST -> MM) truoc de san sang hung du lieu */
    if (msgdma_start(ctx, DMA_SOFTMAX_TX_CSR, DMA_SOFTMAX_TX_DESC,
                     0, ddr_p(ctx, OFF_OUT), byte_len,
                     MSGDMA_DESC_GO | MSGDMA_DESC_END_ON_EOP, "TX_DMA") != 0)
        return -1;

    /* 4. Bat START cho IP Softmax truoc khi RX_DMA bom du lieu */
    wr32(sm_base, SM_REG_CTRL, SM_CTRL_START);
    dbg_dump_softmax_status(ctx, "sau START");

    /* 5. Khoi dong RX_DMA (MM -> ST) */
    if (msgdma_start(ctx, DMA_SOFTMAX_RX_CSR, DMA_SOFTMAX_RX_DESC,
                     ddr_p(ctx, OFF_IN), 0, byte_len,
                     MSGDMA_DESC_GO | MSGDMA_DESC_GEN_SOP | MSGDMA_DESC_GEN_EOP, "RX_DMA") != 0)
        return -1;

    if (msgdma_wait(ctx, DMA_SOFTMAX_RX_CSR, "RX_DMA") != 0) {
        g_verbose = 1;
        dbg_dump_softmax_status(ctx, "RX_TIMEOUT");
        dbg_dump_dma_status(ctx, DMA_SOFTMAX_TX_CSR, "TX_DMA_STATE");
        return -1;
    }
    if (msgdma_wait(ctx, DMA_SOFTMAX_TX_CSR, "TX_DMA") != 0) {
        g_verbose = 1;
        dbg_dump_softmax_status(ctx, "TX_TIMEOUT");
        dbg_dump_dma_status(ctx, DMA_SOFTMAX_RX_CSR, "RX_DMA_STATE");
        return -1;
    }

    /* 6. Cho co DONE cua IP Softmax */
    uint32_t timeout = 2000000;
    while (!(rd32(sm_base, SM_REG_STATUS) & SM_STAT_DONE) && --timeout) ;
    if (!timeout) {
        g_verbose = 1;
        fprintf(stderr, "[Softmax] TIMEOUT cho SM_STAT_DONE\n");
        dbg_dump_softmax_status(ctx, "DONE_TIMEOUT");
        dbg_dump_dma_status(ctx, DMA_SOFTMAX_RX_CSR, "RX_DMA_STATE");
        dbg_dump_dma_status(ctx, DMA_SOFTMAX_TX_CSR, "TX_DMA_STATE");
        return -1;
    }

    uint32_t st = rd32(sm_base, SM_REG_STATUS);
    if (st & SM_STAT_ERR) {
        fprintf(stderr, "[Softmax] PHAT HIEN LOI PHAN CUNG (STATUS=0x%08X)\n", st);
        return -1;
    }

    if (out_cycles) *out_cycles = rd32(sm_base, SM_REG_CYCLES);

    /* Xoa co DONE */
    wr32(sm_base, SM_REG_STATUS, SM_STAT_DONE);

    /* 7. Doc ket qua tu DDR ra buffer */
    memcpy(out_vec, ddr_v(ctx, OFF_OUT), n * sizeof(int16_t));

    clock_gettime(CLOCK_MONOTONIC, &t1);
    if (out_e2e_ns) *out_e2e_ns = get_ns(t0, t1);

    dbg_dump_softmax_status(ctx, "sau DONE");
    return 0;
}

static int softmax_hw_run_single(hw_ctx_t *ctx, const int16_t *in_vec, int16_t *out_vec,
                                 uint32_t n, uint32_t *out_cycles, double *out_hw_ms)
{
    if (hw_reset_all_dma(ctx) != 0) return -1;
    memset(ddr_v(ctx, OFF_OUT), 0, ((n + K_DIM - 1) / K_DIM) * BEAT_BYTES);
    long long e2e_ns = 0;
    if (softmax_hw_exec_core(ctx, in_vec, out_vec, n, out_cycles, &e2e_ns) != 0)
        return -1;
    if (out_hw_ms) *out_hw_ms = (double)e2e_ns / 1e6;
    dbg_vector_stats("Out (HW)", out_vec, n, OUT_SCALE);
    return 0;
}

/* =============================================================================
 * GOLDEN SOFTMAX CHUAN TREN CPU (DOUBLE PRECISION) & TOP-K / KL DIVERGENCE
 * ============================================================================= */
static void compute_ideal_softmax(const int16_t *in_q412, double *ideal_out, int n)
{
    double max_x = q412_to_double(in_q412[0]);
    for (int i = 1; i < n; i++) {
        double v = q412_to_double(in_q412[i]);
        if (v > max_x) max_x = v;
    }
    double sum_exp = 0.0;
    for (int i = 0; i < n; i++) {
        double e = exp(q412_to_double(in_q412[i]) - max_x);
        ideal_out[i] = e;
        sum_exp += e;
    }
    for (int i = 0; i < n; i++) ideal_out[i] /= sum_exp;
}

static void topk_insert(double values[TOP_K], int indices[TOP_K],
                        double value, int index)
{
    for (int pos = 0; pos < TOP_K; pos++) {
        if (value > values[pos]) {
            for (int j = TOP_K - 1; j > pos; j--) {
                values[j]  = values[j - 1];
                indices[j] = indices[j - 1];
            }
            values[pos]  = value;
            indices[pos] = index;
            return;
        }
    }
}

static int topk_overlap(const int a[TOP_K], const int b[TOP_K])
{
    int common = 0;
    for (int i = 0; i < TOP_K; i++)
        for (int j = 0; j < TOP_K; j++)
            if (a[i] == b[j]) {
                common++;
                break;
            }
    return common;
}

/* KL(golden || HW); chuan hoa HW va chan san KL_EPS truoc khi lay log() */
static double kl_golden_hw(const double *golden, const int16_t *hw_raw,
                           int n, double hw_sum)
{
    double q_sum = 0.0;
    for (int i = 0; i < n; i++) {
        double q = hw_sum > 0.0
            ? q115_to_double(hw_raw[i]) / hw_sum
            : 1.0 / (double)n;
        if (q < KL_EPS) q = KL_EPS;
        q_sum += q;
    }

    double kl = 0.0;
    for (int i = 0; i < n; i++) {
        double p = golden[i];
        double q = hw_sum > 0.0
            ? q115_to_double(hw_raw[i]) / hw_sum
            : 1.0 / (double)n;
        if (q < KL_EPS) q = KL_EPS;
        q /= q_sum;
        if (p > 0.0) kl += p * log(p / q);
    }
    return kl;
}

/* =============================================================================
 * 9 CHE DO BENCHMARK (DA CHUAN HOA TRONG DAI AN TOAN Q4.12 [-5.5, +5.5])
 * ============================================================================= */
static const char *mode_names[NUM_MODES] = {
    "Original   (Q4.12 ~ [-4, +4)    - 2x xorshift)",
    "Uniform_S  (Deu    [-2, +2)     - Nho, RTL hoat dong tot)",
    "Uniform_F  (Deu    [-5.5, +5.5] - Day dai an toan pre_process)",
    "Gaussian   (Sigma=2, clipped Q4.12 [-5.5, +5.5])",
    "Dominant   (Spike +5.4          - 1 phan tu vuot troi)",
    "Near_Zero  ([-0.03, +0.03)      - Gia tri gan bang nhau)",
    "Ascending  (Tang dan -2..+5.5   - Max cuoi row)",
    "Descending (Giam dan +5.5..-2   - Max dau row)",
    "FullRange_10000 ([-5.5, +5.5], 10k x 8096 elem)"
};

static void generate_row(int mode, int16_t *row_ptr, int row_idx,
                         int row_len, uint32_t *rng_state)
{
    uint32_t *rng = rng_state;
    switch (mode) {
    case 0:
        for (int c = 0; c < row_len; c++) {
            int32_t a = (int32_t)(xorshift32(rng) & 0x3FFFU) - (1 << 13);
            int32_t b = (int32_t)(xorshift32(rng) & 0x3FFFU) - (1 << 13);
            row_ptr[c] = (int16_t)(a + b);
        }
        break;

    case 1:
        for (int c = 0; c < row_len; c++)
            row_ptr[c] = double_to_q412(xorshift_uniform(rng, -2.0, 2.0));
        break;

    case 2:
        for (int c = 0; c < row_len; c++)
            row_ptr[c] = double_to_q412(xorshift_uniform(rng, Q412_MIN_VAL, Q412_MAX_VAL));
        break;

    case 3:
        for (int c = 0; c < row_len; c++) {
            double v = xorshift_gaussian(rng, 2.0);
            if (v > Q412_MAX_VAL) v = Q412_MAX_VAL;
            if (v < Q412_MIN_VAL) v = Q412_MIN_VAL;
            row_ptr[c] = double_to_q412(v);
        }
        break;

    case 4: {
        int spike_pos = (row_idx * 1234567 + 89) % row_len;
        for (int c = 0; c < row_len; c++) {
            if (c == spike_pos)
                row_ptr[c] = double_to_q412(5.4);
            else
                row_ptr[c] = double_to_q412(xorshift_uniform(rng, -1.0, 1.0));
        }
        break;
    }

    case 5:
        for (int c = 0; c < row_len; c++)
            row_ptr[c] = double_to_q412(xorshift_uniform(rng, -0.03, 0.03));
        break;

    case 6:
        for (int c = 0; c < row_len; c++) {
            double v = -2.0 + 7.5 * (double)c / (double)(row_len - 1);
            row_ptr[c] = double_to_q412(v);
        }
        break;

    case 7:
        for (int c = 0; c < row_len; c++) {
            double v = 5.5 - 7.5 * (double)c / (double)(row_len - 1);
            row_ptr[c] = double_to_q412(v);
        }
        break;

    case 8:
        for (int c = 0; c < row_len; c++)
            row_ptr[c] = double_to_q412(xorshift_uniform(rng, Q412_MIN_VAL, Q412_MAX_VAL));
        break;

    default:
        for (int c = 0; c < row_len; c++)
            row_ptr[c] = 0;
        break;
    }
}

/* =============================================================================
 * STRUCT LUU KET QUA & IN BANG CAN CHINH
 * ============================================================================= */
typedef struct {
    int      mode;
    int      row_len;
    int      ok;
    double   cpu_ms;
    double   fpga_ms;
    double   ip_core_ms;
    double   mean_cycles;
    double   speedup;
    double   latency_ms_per_row;
    double   throughput_rows_per_sec;
    double   throughput_elems_per_sec;
    double   payload_bandwidth_gbs;
    double   sum_prob_mean;
    double   sum_prob_err_mean;
    double   l1_mean_pct;
    double   l1_min_pct;
    double   l1_max_pct;
    double   mae;
    double   mse;
    double   rmse;
    double   max_abs_err;
    double   mean_rel_err;
    double   max_rel_err;
    double   kl_mean;
    uint64_t relative_points_used;
    uint64_t relative_points_filtered;
    int      argmax_match;
    int      argmax_total;
    int      top5_set_match;
    uint64_t top5_overlap_sum;
    double   top5_overlap_pct;
} ModeResult;

#define COL_L     34
#define COL_R     26
#define COL_TOTAL (COL_L + 3 + COL_R)

static void print_sep(void)
{
    printf("    +");
    for (int i = 0; i < COL_L; i++) putchar('-');
    printf("+");
    for (int i = 0; i < COL_R; i++) putchar('-');
    printf("+\n");
}

static void print_title(const char *title)
{
    printf("    | %-*s |\n", COL_TOTAL, title);
}

#define ROW_STR(label, fmt, ...) \
    printf("    | %-*s | %*s |\n", COL_L, (label), COL_R, \
           (snprintf(_vbuf, sizeof(_vbuf), fmt, ##__VA_ARGS__), _vbuf))

static void print_mode_table(const ModeResult *r)
{
    char _vbuf[64];
    char title[64];

    print_sep();
    snprintf(title, sizeof(title), "Mode %d results (DE10-Standard Q4.12 -> Q1.15)", r->mode);
    print_title(title);
    print_sep();

    char sample_label[40];
    snprintf(sample_label, sizeof(sample_label), "Samples (rows x %d elem)", r->row_len);
    ROW_STR(sample_label,                     "%d rows",          r->argmax_total);
    ROW_STR("CPU Softmax (double)",           "%.3f ms",          r->cpu_ms);
    ROW_STR("FPGA E2E (DDR + mSGDMA + IP)",   "%.3f ms",          r->fpga_ms);
    ROW_STR("FPGA IP Core (50 MHz cycles)",   "%.3f ms (%.0f cyc)", r->ip_core_ms, r->mean_cycles);
    ROW_STR("Speedup  CPU / FPGA E2E",        "%.3fx",            r->speedup);
    print_sep();
    ROW_STR("Latency per row (E2E)",          "%.4f ms",          r->latency_ms_per_row);
    ROW_STR("Throughput",                     "%.2f rows/s",      r->throughput_rows_per_sec);
    ROW_STR("Throughput",                     "%.3e elem/s",      r->throughput_elems_per_sec);
    ROW_STR("Payload / DMA BW (in + out)",    "%.4f GB/s",        r->payload_bandwidth_gbs);
    print_sep();
    ROW_STR("SumProb mean",                   "%.9f",             r->sum_prob_mean);
    ROW_STR("SumProb abs error mean",         "%.3e",             r->sum_prob_err_mean);
    print_sep();
    ROW_STR("L1 mean  / max per row",         "%.4f%% / %.4f%%",  r->l1_mean_pct, r->l1_max_pct);
    ROW_STR("MAE",                            "%.4e",             r->mae);
    ROW_STR("MSE",                            "%.4e",             r->mse);
    ROW_STR("RMSE",                           "%.4e",             r->rmse);
    ROW_STR("Max absolute error",             "%.4e",             r->max_abs_err);
    print_sep();
    ROW_STR("Rel error mean  (>= 1 LSB)",     "%.4f%%",           r->mean_rel_err);
    ROW_STR("Rel error max   (>= 1 LSB)",     "%.4f%%",           r->max_rel_err);
    ROW_STR("Rel points kept",                "%llu",             (unsigned long long)r->relative_points_used);
    ROW_STR("Rel points dropped",             "%llu",             (unsigned long long)r->relative_points_filtered);
    print_sep();
    ROW_STR("Argmax match",                   "%d / %d",          r->argmax_match, r->argmax_total);
    ROW_STR("Top-5 exact set match",          "%d / %d (%.2f%%)", r->top5_set_match, r->argmax_total,
            100.0 * (double)r->top5_set_match / (double)r->argmax_total);
    ROW_STR("Top-5 overlap (mean)",           "%.2f%%",           r->top5_overlap_pct);
    ROW_STR("KL divergence (gold || HW)",     "%.6e / row",       r->kl_mean);
    print_sep();
    printf("\n");
}

/* =============================================================================
 * CHAY MOT MODE BENCHMARK
 * ============================================================================= */
static ModeResult run_mode(int mode,
                           int16_t  *mat_in,
                           int16_t  *mat_out,
                           double   *ideal_mat,
                           hw_ctx_t *ctx)
{
    ModeResult res;
    memset(&res, 0, sizeof(res));
    int row_len = (mode == 8) ? MODE8_ROW_LEN : ROW_LEN;
    size_t row_bytes = (size_t)row_len * sizeof(int16_t);
    res.mode = mode;
    res.row_len = row_len;
    int run_rows = (mode == 8) ? MODE8_SAMPLES : NUM_ROWS;
    size_t total_elems = (size_t)run_rows * (size_t)row_len;
    uint32_t rng = 0x20261203U;

    long long gen_ns  = 0;
    long long cpu_ns  = 0;
    long long fpga_ns = 0;
    uint64_t  total_cycles = 0;

    double global_abs_sum = 0.0, global_sq_sum = 0.0;
    double global_rel_sum = 0.0;
    double global_kl_sum  = 0.0;
    double global_max_abs = 0.0, global_max_rel = 0.0;
    double sum_abs_sum_err = 0.0;
    double sum_sum_p = 0.0, min_sum_p = 1e9, max_sum_p = 0.0;
    double sum_l1 = 0.0, min_l1 = 1e9, max_l1 = 0.0;
    int argmax_match   = 0;
    int top5_set_match = 0;
    uint64_t top5_overlap_sum = 0;

    char fname[64];
    snprintf(fname, sizeof(fname), "result_mode%d.txt", mode);
    FILE *fout = fopen(fname, "w");
    if (fout) {
        fprintf(fout, "Mode [%d]: %s\n", mode, mode_names[mode]);
        fprintf(fout, "Platform: DE10-Standard | Format: Q4.12 -> Q1.15 | Relative-error includes golden >= 1 LSB (2^-15).\n\n");
        fprintf(fout, "Row | SumProbHW | L1(%%) | MAE | MSE | RMSE | MaxAbs | MeanRel(%%) | MaxRel(%%) | RelUsed | RelDropped | Argmax | Top5Set | Top5Common | KL(golden||HW)\n");
    }

    if (hw_reset_all_dma(ctx) != 0) {
        printf("    [Mode %d] mSGDMA reset FAIL!\n", mode);
        res.ok = 0;
        if (fout) fclose(fout);
        return res;
    }

    for (int batch_start = 0; batch_start < run_rows; batch_start += BATCH_ROWS) {
        int batch_rows = run_rows - batch_start;
        if (batch_rows > BATCH_ROWS) batch_rows = BATCH_ROWS;

        struct timespec t0, t1;
        clock_gettime(CLOCK_MONOTONIC, &t0);
        for (int r = 0; r < batch_rows; r++) {
            generate_row(mode, mat_in + (size_t)r * row_len,
                         batch_start + r, row_len, &rng);
        }
        clock_gettime(CLOCK_MONOTONIC, &t1);
        gen_ns += get_ns(t0, t1);

        clock_gettime(CLOCK_MONOTONIC, &t0);
        for (int r = 0; r < batch_rows; r++) {
            compute_ideal_softmax(mat_in + (size_t)r * row_len,
                                  ideal_mat + (size_t)r * row_len,
                                  row_len);
        }
        clock_gettime(CLOCK_MONOTONIC, &t1);
        cpu_ns += get_ns(t0, t1);

        for (int r = 0; r < batch_rows; r++) {
            uint32_t row_cycles = 0;
            long long row_ns    = 0;
            if (softmax_hw_exec_core(ctx,
                                     mat_in + (size_t)r * row_len,
                                     mat_out + (size_t)r * row_len,
                                     (uint32_t)row_len, &row_cycles, &row_ns) != 0) {
                printf("\n    [Mode %d] Loi phan cung tai row %d!\n", mode, batch_start + r);
                res.ok = 0;
                if (fout) fclose(fout);
                return res;
            }
            fpga_ns      += row_ns;
            total_cycles += row_cycles;
        }
        printf("\r    [Mode %d] ... %d / %d rows",
               mode, batch_start + batch_rows, run_rows);

        for (int r = 0; r < batch_rows; r++) {
            int global_row = batch_start + r;
            const int16_t *out_ptr = mat_out + (size_t)r * row_len;
            const double  *idl_ptr = ideal_mat + (size_t)r * row_len;

            double row_sum_hw = 0.0, row_l1 = 0.0, row_sq = 0.0;
            double row_max_abs = 0.0, row_rel_sum = 0.0, row_max_rel = 0.0;
            uint64_t row_rel_used = 0, row_rel_filtered = 0;
            int hw_argmax = 0, idl_argmax = 0;
            double hw_top_values[TOP_K]  = {-1.0, -1.0, -1.0, -1.0, -1.0};
            double idl_top_values[TOP_K] = {-1.0, -1.0, -1.0, -1.0, -1.0};
            int hw_top_indices[TOP_K]    = {-1, -1, -1, -1, -1};
            int idl_top_indices[TOP_K]   = {-1, -1, -1, -1, -1};

            for (int c = 0; c < row_len; c++) {
                double hw_p  = q115_to_double(out_ptr[c]);
                double idl_p = idl_ptr[c];
                double err   = fabs(hw_p - idl_p);

                row_sum_hw     += hw_p;
                row_l1         += err;
                row_sq         += err * err;
                global_abs_sum += err;
                global_sq_sum  += err * err;
                if (err > row_max_abs)    row_max_abs    = err;
                if (err > global_max_abs) global_max_abs = err;

                if (idl_p >= ONE_LSB_Q115) {
                    double rel_pct = 100.0 * err / idl_p;
                    row_rel_sum  += rel_pct;
                    row_rel_used++;
                    global_rel_sum += rel_pct;
                    res.relative_points_used++;
                    if (rel_pct > row_max_rel)    row_max_rel    = rel_pct;
                    if (rel_pct > global_max_rel) global_max_rel = rel_pct;
                } else {
                    row_rel_filtered++;
                    res.relative_points_filtered++;
                }

                if (hw_p  > q115_to_double(out_ptr[hw_argmax])) hw_argmax  = c;
                if (idl_p > idl_ptr[idl_argmax])                idl_argmax = c;
                topk_insert(hw_top_values, hw_top_indices, hw_p, c);
                topk_insert(idl_top_values, idl_top_indices, idl_p, c);
            }

            double row_l1_pct   = row_l1 * 100.0;
            double row_mae      = row_l1 / (double)row_len;
            double row_mse      = row_sq / (double)row_len;
            double row_rmse     = sqrt(row_mse);
            double row_mean_rel = row_rel_used
                                  ? row_rel_sum / (double)row_rel_used : 0.0;
            int am_ok = (hw_argmax == idl_argmax);
            if (am_ok) argmax_match++;
            int top5_common = topk_overlap(hw_top_indices, idl_top_indices);
            int top5_ok = (top5_common == TOP_K);
            if (top5_ok) top5_set_match++;
            top5_overlap_sum += (uint64_t)top5_common;
            double row_kl = kl_golden_hw(idl_ptr, out_ptr, row_len, row_sum_hw);
            global_kl_sum += row_kl;

            sum_abs_sum_err += fabs(1.0 - row_sum_hw);
            sum_sum_p += row_sum_hw;
            if (row_sum_hw < min_sum_p) min_sum_p = row_sum_hw;
            if (row_sum_hw > max_sum_p) max_sum_p = row_sum_hw;
            sum_l1 += row_l1_pct;
            if (row_l1_pct < min_l1) min_l1 = row_l1_pct;
            if (row_l1_pct > max_l1) max_l1 = row_l1_pct;

            if (fout) {
                fprintf(fout,
                    "%5d | %.8f | %.5f | %.5e | %.5e | %.5e | %.5e"
                    " | %.5f | %.5f | %llu | %llu | %s | %s | %d/5 | %.6e\n",
                    global_row, row_sum_hw, row_l1_pct,
                    row_mae, row_mse, row_rmse, row_max_abs,
                    row_mean_rel, row_max_rel,
                    (unsigned long long)row_rel_used,
                    (unsigned long long)row_rel_filtered,
                    am_ok ? "PASS" : "FAIL",
                    top5_ok ? "PASS" : "FAIL", top5_common, row_kl);
            }
        }
    }

    if (fout) fclose(fout);
    printf("\r                                                          \r");

    res.ok          = 1;
    res.cpu_ms      = (double)cpu_ns  / 1e6;
    res.fpga_ms     = (double)fpga_ns / 1e6;
    res.mean_cycles = (double)total_cycles / (double)run_rows;
    res.ip_core_ms  = ((double)total_cycles / FPGA_CLK_HZ) * 1000.0;
    res.speedup     = (fpga_ns > 0) ? (double)cpu_ns / (double)fpga_ns : 0.0;

    double fpga_s = (double)fpga_ns / 1e9;
    res.latency_ms_per_row       = res.fpga_ms / (double)run_rows;
    res.throughput_rows_per_sec  = fpga_s > 0.0 ? (double)run_rows / fpga_s : 0.0;
    res.throughput_elems_per_sec = fpga_s > 0.0 ? (double)total_elems / fpga_s : 0.0;
    res.payload_bandwidth_gbs    = fpga_s > 0.0
        ? ((double)run_rows * (double)row_bytes * 2.0) / fpga_s / 1e9 : 0.0;

    res.sum_prob_mean     = sum_sum_p / (double)run_rows;
    res.sum_prob_err_mean = sum_abs_sum_err / (double)run_rows;
    res.l1_mean_pct       = sum_l1 / (double)run_rows;
    res.l1_min_pct        = min_l1;
    res.l1_max_pct        = max_l1;
    res.mae               = global_abs_sum / (double)total_elems;
    res.mse               = global_sq_sum  / (double)total_elems;
    res.rmse              = sqrt(res.mse);
    res.max_abs_err       = global_max_abs;
    res.max_rel_err       = global_max_rel;
    res.mean_rel_err      = res.relative_points_used
        ? global_rel_sum / (double)res.relative_points_used : 0.0;
    res.argmax_match      = argmax_match;
    res.argmax_total      = run_rows;
    res.top5_set_match    = top5_set_match;
    res.top5_overlap_sum  = top5_overlap_sum;
    res.top5_overlap_pct  = 100.0 * (double)top5_overlap_sum
                            / ((double)run_rows * (double)TOP_K);
    res.kl_mean           = global_kl_sum / (double)run_rows;

    printf("    [Mode %d] Gen: %.1f ms | CPU: %.2f ms | FPGA E2E: %.2f ms (IP: %.2f ms)"
           " | Speedup: %.2fx | SumProb: %.6f | L1: %.4f%%"
           " | MAE: %.3e | ArgMatch: %d/%d | Top5: %d/%d | KL: %.3e\n",
           mode, (double)gen_ns / 1e6, res.cpu_ms, res.fpga_ms, res.ip_core_ms,
           res.speedup, res.sum_prob_mean, res.l1_mean_pct, res.mae,
           res.argmax_match, res.argmax_total,
           res.top5_set_match, res.argmax_total, res.kl_mean);

    print_mode_table(&res);
    return res;
}

/* =============================================================================
 * IN BANG TONG KET TAT CA 9 MODE
 * ============================================================================= */
static void print_table_border(FILE *out, const int *widths, size_t count)
{
    fputs("  +", out);
    for (size_t c = 0; c < count; c++) {
        for (int i = 0; i < widths[c] + 2; i++) fputc('-', out);
        fputc('+', out);
    }
    fputc('\n', out);
}

static void print_final_summary(FILE *out, const ModeResult results[NUM_MODES])
{
    static const int perf_widths[]    = {5, 8, 10, 12, 12, 8, 11, 12, 12, 10};
    static const int quality_widths[] = {5, 10, 10, 10, 10, 11, 11, 11, 13, 13, 13, 11};

    fprintf(out, "\nBANG TONG KET TAT CA %d MODE - PERFORMANCE (DE10-STANDARD)\n", NUM_MODES);
    print_table_border(out, perf_widths, sizeof(perf_widths) / sizeof(perf_widths[0]));
    fprintf(out,
        "  | %-5s | %8s | %10s | %12s | %12s | %8s | %11s | %12s | %12s | %10s |\n",
        "Mode", "Rows", "CPU ms", "FPGA E2E ms", "IP Core ms", "Speedup",
        "Latency ms", "Rows/s", "Elems/s", "BW GB/s");
    print_table_border(out, perf_widths, sizeof(perf_widths) / sizeof(perf_widths[0]));
    for (int m = 0; m < NUM_MODES; m++) {
        const ModeResult *r = &results[m];
        char mode_label[8];
        snprintf(mode_label, sizeof(mode_label), "[%d]", m);
        if (!r->ok) {
            fprintf(out,
                "  | %-5s | %8s | %10s | %12s | %12s | %8s | %11s | %12s | %12s | %10s |\n",
                mode_label, "FAILED", "-", "-", "-", "-", "-", "-", "-", "-");
            continue;
        }
        fprintf(out,
            "  | %-5s | %8d | %10.3f | %12.3f | %12.3f | %8.2fx | %11.4f | %12.2f | %12.3e | %10.4f |\n",
            mode_label, r->argmax_total, r->cpu_ms, r->fpga_ms, r->ip_core_ms,
            r->speedup, r->latency_ms_per_row, r->throughput_rows_per_sec,
            r->throughput_elems_per_sec, r->payload_bandwidth_gbs);
    }
    print_table_border(out, perf_widths, sizeof(perf_widths) / sizeof(perf_widths[0]));

    fprintf(out, "\nBANG TONG KET TAT CA %d MODE - ACCURACY / AGREEMENT (Q4.12 -> Q1.15)\n", NUM_MODES);
    print_table_border(out, quality_widths, sizeof(quality_widths) / sizeof(quality_widths[0]));
    fprintf(out,
        "  | %-5s | %10s | %10s | %10s | %10s | %11s | %11s | %11s | %13s | %13s | %13s | %11s |\n",
        "Mode", "SumProb", "SumErr", "L1 mean %", "L1 max %",
        "MAE", "MSE", "RMSE", "Argmax strict", "Top5 exact", "Top5 overlap", "KL/row");
    print_table_border(out, quality_widths, sizeof(quality_widths) / sizeof(quality_widths[0]));
    for (int m = 0; m < NUM_MODES; m++) {
        const ModeResult *r = &results[m];
        char mode_label[8];
        snprintf(mode_label, sizeof(mode_label), "[%d]", m);
        if (!r->ok) {
            fprintf(out,
                "  | %-5s | %10s | %10s | %10s | %10s | %11s | %11s | %11s | %13s | %13s | %13s | %11s |\n",
                mode_label, "FAILED", "-", "-", "-", "-", "-", "-", "-", "-", "-", "-");
            continue;
        }
        char argmax_text[32];
        char top5_text[32];
        snprintf(argmax_text, sizeof(argmax_text), "%d/%d",
                 r->argmax_match, r->argmax_total);
        snprintf(top5_text, sizeof(top5_text), "%d/%d",
                 r->top5_set_match, r->argmax_total);
        fprintf(out,
            "  | %-5s | %10.6f | %10.3e | %10.4f | %10.4f | %11.3e | %11.3e | %11.3e | %13s | %13s | %12.2f%% | %11.3e |\n",
            mode_label, r->sum_prob_mean, r->sum_prob_err_mean,
            r->l1_mean_pct, r->l1_max_pct, r->mae, r->mse, r->rmse,
            argmax_text, top5_text, r->top5_overlap_pct, r->kl_mean);
    }
    print_table_border(out, quality_widths, sizeof(quality_widths) / sizeof(quality_widths[0]));
    fprintf(out,
        "Top5 exact = identical top-5 sets (rank order ignored); Top5 overlap = mean shared top-5 items.\n");
    fprintf(out, "KL = mean per-row KL(golden || HW), with normalized HW probabilities and epsilon %.0e.\n",
            KL_EPS);
    fprintf(out,
        "Note: Output format is Q1.15 (1 LSB = 3.05e-5), whereas softmax_ddr reference was Q1.31.\n");
}

/* =============================================================================
 * CHE DO DON VECTOR (GIU NGUYEN TUONG THICH VOI BAN GOC)
 * ============================================================================= */
static int load_vector_hex(const char *filename, int16_t *vec, uint32_t max_elems, uint32_t *out_n)
{
    FILE *f = fopen(filename, "r");
    if (!f) {
        fprintf(stderr, "Khong mo duoc file '%s': ", filename);
        perror("");
        return -1;
    }

    char line[4096];
    uint32_t idx = 0;
    while (fgets(line, sizeof(line), f) && idx < max_elems) {
        if (line[0] == '#' || line[0] == '/' || line[0] == '\n' || line[0] == '\r')
            continue;
        char *p = line;
        while (idx < max_elems) {
            unsigned int val;
            int consumed = 0;
            if (sscanf(p, " 0x%X%n", &val, &consumed) == 1 ||
                sscanf(p, " %X%n", &val, &consumed) == 1) {
                vec[idx++] = (int16_t)(uint16_t)val;
                p += consumed;
            } else {
                break;
            }
        }
    }
    fclose(f);

    if (idx == 0) {
        fprintf(stderr, "File '%s' khong co du lieu hop le.\n", filename);
        return -1;
    }
    *out_n = idx;
    printf("Da doc %u phan tu tu '%s'\n", idx, filename);
    return 0;
}

static void fill_random_q412(int16_t *vec, uint32_t n, double lo, double hi)
{
    for (uint32_t i = 0; i < n; i++) {
        double r = lo + (hi - lo) * ((double)rand() / ((double)RAND_MAX + 1.0));
        vec[i] = double_to_q412(r);
    }
}

static void golden_softmax_q412_to_q115(const int16_t *in_vec, int16_t *out_vec, uint32_t n)
{
    double *tmp = (double *)malloc(sizeof(double) * n);
    double maxv = -1e300;
    for (uint32_t i = 0; i < n; i++) {
        tmp[i] = (double)in_vec[i] / IN_SCALE;
        if (tmp[i] > maxv) maxv = tmp[i];
    }

    double sum = 0.0;
    for (uint32_t i = 0; i < n; i++) {
        tmp[i] = exp(tmp[i] - maxv);
        sum += tmp[i];
    }

    for (uint32_t i = 0; i < n; i++) {
        double q = (tmp[i] / sum) * OUT_SCALE;
        if (q > 32767.0) q = 32767.0;
        if (q < 0.0)     q = 0.0;
        out_vec[i] = (int16_t)lround(q);
    }
    free(tmp);
}

static void save_vector_q_txt(const char *filename, const int16_t *vec, uint32_t n,
                              double scale, const char *label)
{
    char path[512];
    snprintf(path, sizeof(path), "%s/%s", OUTPUT_DIR, filename);
    FILE *f = fopen(path, "w");
    if (!f) { perror(path); return; }
    fprintf(f, "# %s - N=%u, real = raw / %.0f\n", label, n, scale);
    for (uint32_t i = 0; i < n; i++) {
        fprintf(f, "%.6f\n", (double)vec[i] / scale);
    }
    fclose(f);
    printf("Da luu %s -> %s\n", label, path);
}

static void save_vector_hex_txt(const char *filename, const int16_t *vec, uint32_t n,
                                const char *label)
{
    char path[512];
    snprintf(path, sizeof(path), "%s/%s", OUTPUT_DIR, filename);
    FILE *f = fopen(path, "w");
    if (!f) { perror(path); return; }
    fprintf(f, "# %s - N=%u, HEX 16-bit\n", label, n);
    for (uint32_t i = 0; i < n; i++) {
        fprintf(f, "0x%04X\n", (uint16_t)vec[i]);
    }
    fclose(f);
    printf("Da luu %s (HEX) -> %s\n", label, path);
}

static void compare_q_vectors(const char *label, const int16_t *hw,
                              const int16_t *golden, uint32_t n, double scale)
{
    int64_t sum_abs_err_q = 0;
    int max_abs_err_q = 0;
    uint32_t max_idx = 0, n_mismatch = 0;

    for (uint32_t i = 0; i < n; i++) {
        int d  = (int)hw[i] - (int)golden[i];
        int ad = d < 0 ? -d : d;
        sum_abs_err_q += ad;
        if (ad > max_abs_err_q) { max_abs_err_q = ad; max_idx = i; }
        if (ad > 1) n_mismatch++;
    }

    double mean_err = (double)sum_abs_err_q / (double)n / scale;
    double max_err  = (double)max_abs_err_q / scale;

    printf("\n--- So sanh %s: HW vs Golden, %u phan tu ---\n", label, n);
    printf("  Sai so TB  : %.6f\n", mean_err);
    printf("  Sai so max : %.6f (idx=%u, hw=%d, golden=%d)\n",
           max_err, max_idx, hw[max_idx], golden[max_idx]);
    printf("  Lech >1 LSB: %u / %u (%.2f%%)\n",
           n_mismatch, n, 100.0 * n_mismatch / n);

    uint32_t lim = (n < PREVIEW_LEN) ? n : PREVIEW_LEN;
    printf("  Preview [0:%u) HW     : ", lim);
    for (uint32_t i = 0; i < lim; i++) printf("%.5f ", hw[i] / scale);
    printf("\n  Preview [0:%u) Golden : ", lim);
    for (uint32_t i = 0; i < lim; i++) printf("%.5f ", golden[i] / scale);
    printf("\n");
}

static int run_single_vector_mode(const char *arg)
{
    g_verbose = 1;
    int16_t *in_vec     = (int16_t *)malloc(N_MAX * sizeof(int16_t));
    int16_t *out_hw     = (int16_t *)malloc(N_MAX * sizeof(int16_t));
    int16_t *out_golden = (int16_t *)malloc(N_MAX * sizeof(int16_t));
    if (!in_vec || !out_hw || !out_golden) {
        fprintf(stderr, "Khong du bo nho!\n");
        free(in_vec); free(out_hw); free(out_golden);
        return 1;
    }

    uint32_t n = DEFAULT_N;
    printf("========================================================================\n");
    printf(" IP SOFTMAX (DE10-STANDARD) - SINGLE VECTOR MODE\n");
    printf("========================================================================\n");

    char *endptr = NULL;
    long val = strtol(arg, &endptr, 10);
    if (*arg != '\0' && *endptr == '\0') {
        if (val <= 0 || val > N_MAX) {
            fprintf(stderr, "Loi: N phai nam trong [1..%d]\n", N_MAX);
            free(in_vec); free(out_hw); free(out_golden);
            return 1;
        }
        n = (uint32_t)val;
        srand(RNG_SEED);
        fill_random_q412(in_vec, n, RNG_RANGE_MIN, RNG_RANGE_MAX);
        printf("Da sinh ngau nhien %u phan tu (Q4.12, seed=%u)\n", n, RNG_SEED);
    } else {
        if (load_vector_hex(arg, in_vec, N_MAX, &n) != 0) {
            free(in_vec); free(out_hw); free(out_golden);
            return 1;
        }
    }
    dbg_vector_stats("In (Q4.12)", in_vec, n, IN_SCALE);

    double t0 = dbg_now_sec();
    golden_softmax_q412_to_q115(in_vec, out_golden, n);
    double cpu_ms = (dbg_now_sec() - t0) * 1000.0;
    dbg_vector_stats("Out (Golden)", out_golden, n, OUT_SCALE);

    hw_ctx_t ctx;
    if (hw_open(&ctx) != 0) {
        free(in_vec); free(out_hw); free(out_golden);
        return 1;
    }

    uint32_t hw_cycles = 0;
    double hw_ms = 0.0;
    if (softmax_hw_run_single(&ctx, in_vec, out_hw, n, &hw_cycles, &hw_ms) != 0) {
        fprintf(stderr, "Loi khi chay phan cung.\n");
        hw_close(&ctx);
        free(in_vec); free(out_hw); free(out_golden);
        return 1;
    }
    hw_close(&ctx);

    double ip_ms = (hw_cycles / FPGA_CLK_HZ) * 1000.0;
    printf("\n========================================================================\n");
    printf(" TONG KET THOI GIAN THUC THI (N = %u)\n", n);
    printf("========================================================================\n");
    printf(" CPU (Golden)           : %10.4f ms\n", cpu_ms);
    printf(" FPGA (Wall time + DMA) : %10.4f ms\n", hw_ms);
    printf(" FPGA IP Core (Cycles)  : %10.4f ms (%u cycles @ 50 MHz)\n", ip_ms, hw_cycles);
    printf("========================================================================\n");

    compare_q_vectors("Softmax (Q1.15)", out_hw, out_golden, n, OUT_SCALE);

    save_vector_q_txt(GOLDEN_OUT_FILE,     out_golden, n, OUT_SCALE, "CPU - Out (Q1.15)");
    save_vector_q_txt(HW_OUT_FILE,         out_hw,     n, OUT_SCALE, "HW - Out (Q1.15)");
    save_vector_hex_txt(GOLDEN_OUT_HEX_FILE, out_golden, n, "CPU - Out (HEX)");
    save_vector_hex_txt(HW_OUT_HEX_FILE,     out_hw,     n, "HW - Out (HEX)");

    free(in_vec); free(out_hw); free(out_golden);
    return 0;
}

/* =============================================================================
 * CHE DO BENCHMARK TAT CA 9 MODE
 * ============================================================================= */
static int run_all_benchmarks_mode(void)
{
    g_verbose = 0;
    printf("==================================================================================\n");
    printf("  SOFTMAX BENCHMARK - CHAY TAT CA %d MODE TU DONG\n", NUM_MODES);
    printf("  Board: DE10-Standard | F2H SDRAM | mSGDMA | Q4.12 -> Q1.15 | 50 MHz\n");
    printf("==================================================================================\n");
    for (int m = 0; m < NUM_MODES; m++)
        printf("  [%d] %s\n", m, mode_names[m]);
    printf("==================================================================================\n\n");

    size_t batch_elems = (size_t)BATCH_ROWS * (size_t)MODE8_ROW_LEN;
    int16_t *mat_in    = (int16_t *)malloc(batch_elems * sizeof(int16_t));
    int16_t *mat_out   = (int16_t *)malloc(batch_elems * sizeof(int16_t));
    double  *ideal_mat = (double *)malloc(batch_elems * sizeof(double));
    if (!mat_in || !mat_out || !ideal_mat) {
        printf("[ERROR] Khong du RAM de cap phat bo dem benchmark!\n");
        free(mat_in); free(mat_out); free(ideal_mat);
        return 1;
    }

    hw_ctx_t ctx;
    if (hw_open(&ctx) != 0) {
        free(mat_in); free(mat_out); free(ideal_mat);
        return 1;
    }

    ModeResult results[NUM_MODES];
    for (int m = 0; m < NUM_MODES; m++) {
        printf("\n[MODE %d/%d] %s\n", m, NUM_MODES - 1, mode_names[m]);
        printf("--------------------------------------------------------------------------\n");
        results[m] = run_mode(m, mat_in, mat_out, ideal_mat, &ctx);
        printf("--------------------------------------------------------------------------\n");
    }

    print_final_summary(stdout, results);

    FILE *fsummary = fopen("result_summary_all_modes.txt", "w");
    if (fsummary) {
        print_final_summary(fsummary, results);
        fclose(fsummary);
        printf("\n  Da luu tong ket: result_summary_all_modes.txt\n");
        printf("  Chi tiet tung mode: result_mode0.txt ... result_mode8.txt\n\n");
    }

    hw_close(&ctx);
    free(mat_in);
    free(mat_out);
    free(ideal_mat);
    return 0;
}

/* =============================================================================
 * MAIN
 * ============================================================================= */
int main(int argc, char **argv)
{
    setvbuf(stdout, NULL, _IONBF, 0);

    if (argc >= 2 && strcmp(argv[1], "bench") != 0 && strcmp(argv[1], "all") != 0) {
        return run_single_vector_mode(argv[1]);
    }
    return run_all_benchmarks_mode();
}