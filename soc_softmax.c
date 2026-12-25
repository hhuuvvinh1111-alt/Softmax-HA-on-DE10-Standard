/* =============================================================================
 * soc_softmax.c
 * -----------------------------------------------------------------------------
 * Chuong trinh dieu khien va kiem thu IP Softmax tren DE10-Standard (Cyclone V SoC)
 * (Cap nhat theo mau soc_attention_top_1/attention.c: bo sung mo khoa F2H SDRAM
 *  va ho tro doc du lieu dau vao tu file .hex hoac sinh ngau nhien)
 *
 * Luong du lieu phan cung:
 *   DDR (Input Q4.12) --[rx_dma (MM->ST)]--> ip_softmax_0
 *                     --[tx_dma (ST->MM)]--> DDR (Output Q1.15)
 *
 * Dia chi LW HPS-to-FPGA Bridge (0xFF200000) theo Qsys:
 *   - ip_softmax_0.avalon_slave : 0x0000_0000 .. 0x0000_003F
 *   - rx_dma.csr                : 0x0000_0040 .. 0x0000_005F
 *   - tx_dma.csr                : 0x0000_0060 .. 0x0000_007F
 *   - tx_dma.descriptor_slave   : 0x0000_0080 .. 0x0000_008F
 *   - rx_dma.descriptor_slave   : 0x0000_0090 .. 0x0000_009F
 *
 * Bien dich tren DE10-Standard Linux:
 *   gcc -O2 -Wall soc_softmax.c -o soc_softmax -lm
 * Chay (can quyen root de truy cap /dev/mem):
 *   sudo ./soc_softmax              (mac dinh: sinh ngau nhien N = 4096)
 *   sudo ./soc_softmax 8192         (sinh ngau nhien N = 8192, trong [1..32768])
 *   sudo ./soc_softmax input.hex    (doc vector dau vao tu file hex)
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
 * 1. DIA CHI PHAN CUNG (tu Qsys Address Map)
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
 * 4. THAM SO BAI TOAN & Q-FORMAT
 * ------------------------------------------------------------------------- */
#define K_DIM            32
#define BEAT_BYTES       64              /* 512-bit = 32 x 16-bit = 64 Bytes  */
#define N_MAX            32768
#define DEFAULT_N        4096

#define IN_SCALE         4096.0          /* Q4.12 (FRAC_W = 12)               */
#define OUT_SCALE        32768.0         /* Q1.15 (FRAC_O_W = 15)             */
#define FPGA_CLK_HZ      50000000.0      /* 50 MHz                            */

/* ---------------------------------------------------------------------------
 * 5. VUNG DDR DUNG CHUNG VOI PHAN CUNG
 * ------------------------------------------------------------------------- */
#define RESERVED_DDR_PHYS_BASE  0x3E000000UL
#define RESERVED_DDR_SIZE       0x00100000UL   /* 1 MB                      */

#define OFF_IN                  0x00000UL      /* Toi da 32768 * 2 = 64 KB  */
#define OFF_OUT                 0x20000UL      /* Toi da 32768 * 2 = 64 KB  */

/* ---------------------------------------------------------------------------
 * 6. FILE DAU RA & DEBUG
 * ------------------------------------------------------------------------- */
#define RNG_SEED         42U
#define RNG_RANGE_MIN    (-5.0)
#define RNG_RANGE_MAX    (5.0)
#define DEBUG_ENABLE     1
#define PREVIEW_LEN      8

#define OUTPUT_DIR           "."
#define GOLDEN_OUT_FILE      "golden_output.txt"
#define HW_OUT_FILE          "hw_output.txt"
#define GOLDEN_OUT_HEX_FILE  "golden_output_hex.txt"
#define HW_OUT_HEX_FILE      "hw_output_hex.txt"

#if DEBUG_ENABLE
#define DBG(fmt, ...) printf(fmt, ##__VA_ARGS__)
#else
#define DBG(fmt, ...) do {} while (0)
#endif

/* =============================================================================
 * DO THOI GIAN
 * ============================================================================= */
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
#if DEBUG_ENABLE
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
#else
    (void)ctx; (void)tag;
#endif
}

static void dbg_dump_dma_status(hw_ctx_t *ctx, uint32_t csr_off, const char *tag)
{
#if DEBUG_ENABLE
    void *csr = (uint8_t *)ctx->lw_virt + csr_off;
    uint32_t st = rd32(csr, MSGDMA_CSR_STATUS);
    printf("    [DBG][msgDMA][%-14s] csr=0x%03X STATUS=0x%08X\n", tag, csr_off, st);
    printf("        busy=%u desc_empty=%u stopped=%u resetting=%u err=%u\n",
           (st & MSGDMA_STATUS_BUSY) ? 1u : 0u,
           (st & MSGDMA_STATUS_DESC_BUF_EMPTY) ? 1u : 0u,
           (st & MSGDMA_STATUS_STOPPED) ? 1u : 0u,
           (st & MSGDMA_STATUS_RESETTING) ? 1u : 0u,
           (st & MSGDMA_STATUS_STOPPED_ON_ERROR) ? 1u : 0u);
#else
    (void)ctx; (void)csr_off; (void)tag;
#endif
}

static void dbg_vector_stats(const char *name, const int16_t *vec, uint32_t n, double scale)
{
#if DEBUG_ENABLE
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
#else
    (void)name; (void)vec; (void)n; (void)scale;
#endif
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

    /* HACK: MO KHOA CONG F2H SDRAM (fpgaportrst chi co 14 bit [13:0] = 0x3FFF) */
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
            printf("[HACK] Da mo khoa cong F2H SDRAM (truoc=0x%08X, sau=0x%08X)!\n",
                   cur_rst, *fpgaportrst);
        } else {
            printf("[HACK] Cong F2H SDRAM da mo san (0x%08X).\n", cur_rst);
        }
        munmap(sdr, 0x10000);
    }

    return 0;
}

static void hw_close(hw_ctx_t *ctx)
{
    if (ctx->lw_virt)  munmap(ctx->lw_virt, LW_BRIDGE_SPAN);
    if (ctx->ddr_virt) munmap(ctx->ddr_virt, RESERVED_DDR_SIZE);
    if (ctx->mem_fd)   close(ctx->mem_fd);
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
 * IP SOFTMAX HARDWARE RUN
 * ============================================================================= */
static int softmax_hw_run(hw_ctx_t *ctx, const int16_t *in_vec, int16_t *out_vec,
                          uint32_t n, uint32_t *out_cycles, double *out_hw_ms)
{
    void *sm_base = (uint8_t *)ctx->lw_virt + IP_SOFTMAX_BASE;
    uint32_t total_beats = (n + K_DIM - 1) / K_DIM;
    uint32_t byte_len    = total_beats * BEAT_BYTES;

    if (hw_reset_all_dma(ctx) != 0) {
        fprintf(stderr, "[softmax_hw_run] soft-reset DMA that bai.\n");
        return -1;
    }

    DBG("\n[DBG] ===== NAP VECTOR VAO DDR (N=%u, %u bytes) =====\n", n, byte_len);
    memset(ddr_v(ctx, OFF_IN), 0, byte_len);
    memcpy(ddr_v(ctx, OFF_IN), in_vec, n * sizeof(int16_t));
    memset(ddr_v(ctx, OFF_OUT), 0, byte_len);

    double t0 = dbg_now_sec();

    /* Soft-reset IP Softmax & ghi N vao thanh ghi IP Softmax */
    wr32(sm_base, SM_REG_CTRL, SM_CTRL_SOFT_RST);
    (void)rd32(sm_base, SM_REG_STATUS);
    wr32(sm_base, SM_REG_STATUS, SM_STAT_DONE);
    wr32(sm_base, SM_REG_N, n);

    /* Khoi dong TX_DMA (ST -> MM) truoc de san sang hung du lieu */
    if (msgdma_start(ctx, DMA_SOFTMAX_TX_CSR, DMA_SOFTMAX_TX_DESC,
                     0, ddr_p(ctx, OFF_OUT), byte_len,
                     MSGDMA_DESC_GO | MSGDMA_DESC_END_ON_EOP, "TX_DMA") != 0)
        return -1;

    /* Bat START cho IP Softmax truoc khi RX_DMA bom du lieu (asi_ready = ip_busy) */
    wr32(sm_base, SM_REG_CTRL, SM_CTRL_START);
    dbg_dump_softmax_status(ctx, "sau START");

    /* Khoi dong RX_DMA (MM -> ST) */
    if (msgdma_start(ctx, DMA_SOFTMAX_RX_CSR, DMA_SOFTMAX_RX_DESC,
                     ddr_p(ctx, OFF_IN), 0, byte_len,
                     MSGDMA_DESC_GO | MSGDMA_DESC_GEN_SOP | MSGDMA_DESC_GEN_EOP, "RX_DMA") != 0)
        return -1;

    if (msgdma_wait(ctx, DMA_SOFTMAX_RX_CSR, "RX_DMA") != 0) return -1;
    if (msgdma_wait(ctx, DMA_SOFTMAX_TX_CSR, "TX_DMA") != 0) return -1;

    /* Cho co DONE cua IP Softmax */
    uint32_t timeout = 1000000;
    while (!(rd32(sm_base, SM_REG_STATUS) & SM_STAT_DONE) && --timeout) ;

    if (out_hw_ms) *out_hw_ms = (dbg_now_sec() - t0) * 1000.0;
    dbg_dump_softmax_status(ctx, "sau DONE");

    uint32_t st = rd32(sm_base, SM_REG_STATUS);
    if (st & SM_STAT_ERR) {
        fprintf(stderr, "[Softmax] PHAT HIEN LOI PHAN CUNG (STATUS=0x%08X)\n", st);
        return -1;
    }

    if (out_cycles) *out_cycles = rd32(sm_base, SM_REG_CYCLES);

    /* Xoa co DONE */
    wr32(sm_base, SM_REG_STATUS, SM_STAT_DONE);

    memcpy(out_vec, ddr_v(ctx, OFF_OUT), n * sizeof(int16_t));
    dbg_vector_stats("Out (HW)", out_vec, n, OUT_SCALE);
    return 0;
}

/* =============================================================================
 * DOC VECTOR TU FILE HEX (Ho tro ca dinh dang 0xHHHH va HHHH cua gen_test_vectors.py)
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

/* =============================================================================
 * SINH VECTOR NGAU NHIEN (Q4.12) & GOLDEN MODEL (Q4.12 -> Q1.15)
 * ============================================================================= */
static void fill_random_q412(int16_t *vec, uint32_t n, double lo, double hi)
{
    for (uint32_t i = 0; i < n; i++) {
        double r = lo + (hi - lo) * ((double)rand() / ((double)RAND_MAX + 1.0));
        double q = r * IN_SCALE;
        if (q >  32767.0) q =  32767.0;
        if (q < -32768.0) q = -32768.0;
        vec[i] = (int16_t)lround(q);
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

/* =============================================================================
 * LUU FILE & SO SANH KET QUA
 * ============================================================================= */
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

static int is_number(const char *s)
{
    if (!s || !*s) return 0;
    for (const char *p = s; *p; p++) {
        if (!isdigit((unsigned char)*p)) return 0;
    }
    return 1;
}

/* =============================================================================
 * MAIN
 * ============================================================================= */
int main(int argc, char **argv)
{
    int16_t *in_vec     = (int16_t *)malloc(N_MAX * sizeof(int16_t));
    int16_t *out_hw     = (int16_t *)malloc(N_MAX * sizeof(int16_t));
    int16_t *out_golden = (int16_t *)malloc(N_MAX * sizeof(int16_t));
    if (!in_vec || !out_hw || !out_golden) {
        fprintf(stderr, "Khong du bo nho!\n");
        return 1;
    }

    uint32_t n = DEFAULT_N;

    printf("========================================================================\n");
    printf(" IP SOFTMAX (DE10-STANDARD)\n");
    printf("========================================================================\n");

    /* ---- Doc file hex hoac sinh ngau nhien ---- */
    if (argc >= 2 && !is_number(argv[1])) {
        if (load_vector_hex(argv[1], in_vec, N_MAX, &n) != 0) {
            free(in_vec); free(out_hw); free(out_golden);
            return 1;
        }
    } else {
        if (argc >= 2) {
            long val = strtol(argv[1], NULL, 10);
            if (val <= 0 || val > N_MAX) {
                fprintf(stderr, "Loi: N phai nam trong [1..%d]\n", N_MAX);
                free(in_vec); free(out_hw); free(out_golden);
                return 1;
            }
            n = (uint32_t)val;
        }
        srand(RNG_SEED);
        fill_random_q412(in_vec, n, RNG_RANGE_MIN, RNG_RANGE_MAX);
        printf("Da sinh ngau nhien %u phan tu (Q4.12, seed=%u)\n", n, RNG_SEED);
    }
    dbg_vector_stats("In (Q4.12)", in_vec, n, IN_SCALE);

    /* ---- Chay golden model tren CPU ---- */
    double t0 = dbg_now_sec();
    golden_softmax_q412_to_q115(in_vec, out_golden, n);
    double cpu_ms = (dbg_now_sec() - t0) * 1000.0;
    dbg_vector_stats("Out (Golden)", out_golden, n, OUT_SCALE);

    /* ---- Chay tren phan cung FPGA ---- */
    hw_ctx_t ctx;
    if (hw_open(&ctx) != 0) {
        free(in_vec); free(out_hw); free(out_golden);
        return 1;
    }

    uint32_t hw_cycles = 0;
    double hw_ms = 0.0;
    if (softmax_hw_run(&ctx, in_vec, out_hw, n, &hw_cycles, &hw_ms) != 0) {
        fprintf(stderr, "Loi khi chay phan cung.\n");
        hw_close(&ctx);
        free(in_vec); free(out_hw); free(out_golden);
        return 1;
    }
    hw_close(&ctx);

    /* ---- Tong ket thoi gian ---- */
    double ip_ms = (hw_cycles / FPGA_CLK_HZ) * 1000.0;
    printf("\n========================================================================\n");
    printf(" TONG KET THOI GIAN THUC THI (N = %u)\n", n);
    printf("========================================================================\n");
    printf(" CPU (Golden)           : %10.4f ms\n", cpu_ms);
    printf(" FPGA (Wall time + DMA) : %10.4f ms\n", hw_ms);
    printf(" FPGA IP Core (Cycles)  : %10.4f ms (%u cycles @ 50 MHz)\n", ip_ms, hw_cycles);
    printf("========================================================================\n");

    /* ---- So sanh do chinh xac ---- */
    compare_q_vectors("Softmax (Q1.15)", out_hw, out_golden, n, OUT_SCALE);

    /* ---- Luu file ---- */
    save_vector_q_txt(GOLDEN_OUT_FILE,     out_golden, n, OUT_SCALE, "CPU - Out (Q1.15)");
    save_vector_q_txt(HW_OUT_FILE,         out_hw,     n, OUT_SCALE, "HW - Out (Q1.15)");
    save_vector_hex_txt(GOLDEN_OUT_HEX_FILE, out_golden, n, "CPU - Out (HEX)");
    save_vector_hex_txt(HW_OUT_HEX_FILE,     out_hw,     n, "HW - Out (HEX)");

    free(in_vec);
    free(out_hw);
    free(out_golden);
    return 0;
}
