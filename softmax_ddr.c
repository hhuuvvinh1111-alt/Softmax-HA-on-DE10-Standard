/*
 * softmax_dma_all_modes.c
 *
 * MIXED-BASE SOFTMAX BENCHMARK - CHAY TAT CA 9 MODE (0..8) LIEN TIEP
 * Board: KV260, HP0 DDR4, AXI DMA Direct Register Mode, udmabuf
 *
 * THAY DOI SO VOI BAN GOC:
 *   - Khong can nhap mode thu cong, chay tat ca 9 mode tu dong
 *   - In bang tong ket so sanh tat ca mode sau khi xong
 *   - Luu ket qua tung mode ra file rieng: result_mode0.txt ... result_mode8.txt
 *   - Luu bang tong ket: result_summary_all_modes.txt
 *   - Mode 8 moi: 10000 vector, moi vector 4096 phan tu, random trong range C
 *   - Mode 8 duoc xu ly theo batch 4096 rows de dung lai udmabuf hien co
 *   - Bao cao MAE/MSE/RMSE, throughput, latency va relative error loc theo 1 LSB
 *
 * FIX (v2):
 *   - Mode 6 (Ascending)  : sinh tuyen tinh tang dan  -2 -> +6, O(N) thay vi O(N^2)
 *   - Mode 7 (Descending) : sinh tuyen tinh giam dan  +6 -> -2, O(N) thay vi O(N^2)
 *   => Khong con bi do khi chay 4096 rows x 4096 phan tu
 *
 * FIX (v3):
 *   - Can chinh bang ket qua tung mode cho deu va dep
 *
 * BUILD:
 *   gcc -O2 -o softmax_dma_all_modes softmax_dma_all_modes.c -lm
 * RUN:
 *   sudo ./softmax_dma_all_modes
 */

#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <unistd.h>
#include <fcntl.h>
#include <sys/mman.h>
#include <time.h>
#include <math.h>

/* =========================================================
 * AXI DMA Register Map
 * ========================================================= */
#define DMA_MAP_SIZE  0x10000
#define DMA_BASE_PHYS 0xA0020000ULL

#define MM2S_DMACR    0x00
#define MM2S_DMASR    0x04
#define MM2S_SA       0x18
#define MM2S_LENGTH   0x28

#define S2MM_DMACR    0x30
#define S2MM_DMASR    0x34
#define S2MM_DA       0x48
#define S2MM_LENGTH   0x58

#define DMA_CR_RS       (1U << 0)
#define DMA_CR_RESET    (1U << 2)
#define DMA_CR_IOC_EN   (1U << 12)
#define DMA_SR_IDLE     (1U << 1)
#define DMA_SR_IOC_IRQ  (1U << 12)
#define DMA_SR_ERR_IRQ  (1U << 14)

/* =========================================================
 * Ma tran & Q6.26 / Q1.31
 * ========================================================= */
#define NUM_ROWS      4096
#define MODE8_SAMPLES  10000
#define ROW_LEN       4096
#define ROW_BYTES     (ROW_LEN * 4)
#define ONE_LSB_Q131  (1.0 / (double)(1ULL << 31))
#define Q626_SCALE    (1 << 26)
#define RANGE_C_MIN   (-16.0)
#define RANGE_C_MAX   (15.9999)
#define TOP_K         5
#define KL_EPS        1e-12

/* =========================================================
 * Chuyen doi kieu du lieu
 * ========================================================= */
static inline double q626_to_double(uint32_t raw) {
    return (double)(int32_t)raw / (double)Q626_SCALE;
}
static inline uint32_t double_to_q626(double v) {
    if (v >=  32.0) v =  32.0 - 1.0/(double)Q626_SCALE;
    if (v < -32.0)  v = -32.0;
    return (uint32_t)(int32_t)(v * (double)Q626_SCALE);
}
static inline double q131_to_double(uint32_t raw) {
    return (double)raw / (double)(1ULL << 31);
}

/* =========================================================
 * PRNG xorshift32
 * ========================================================= */
static uint32_t xorshift32(uint32_t *state) {
    uint32_t x = *state;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    *state = x;
    return x;
}
static double xorshift_uniform(uint32_t *rng, double lo, double hi) {
    uint32_t r = xorshift32(rng) >> 8;
    double f = (double)r / (double)(1U << 24);
    return lo + f * (hi - lo);
}
static double xorshift_gaussian(uint32_t *rng, double sigma) {
    double u1 = xorshift_uniform(rng, 1e-9, 1.0);
    double u2 = xorshift_uniform(rng, 0.0,  1.0);
    double z  = sqrt(-2.0 * log(u1)) * cos(2.0 * 3.14159265358979323846 * u2);
    return z * sigma;
}

/* =========================================================
 * Register Access & Timing
 * ========================================================= */
static inline void reg_wr(volatile void *base, uint32_t off, uint32_t v) {
    *(volatile uint32_t *)((volatile uint8_t *)base + off) = v;
}
static inline uint32_t reg_rd(volatile void *base, uint32_t off) {
    return *(volatile uint32_t *)((volatile uint8_t *)base + off);
}
static long long get_ns(struct timespec t1, struct timespec t2) {
    return (long long)(t2.tv_sec - t1.tv_sec) * 1000000000LL
         + (t2.tv_nsec - t1.tv_nsec);
}
static void delay_ns(long long ns) {
    struct timespec t0, t1;
    clock_gettime(CLOCK_MONOTONIC, &t0);
    do { clock_gettime(CLOCK_MONOTONIC, &t1); }
    while (get_ns(t0, t1) < ns);
}

/* =========================================================
 * Doc sysfs hex
 * ========================================================= */
static uint64_t read_sysfs_hex(const char *path) {
    FILE *f = fopen(path, "r");
    if (!f) {
        printf("[ERROR] Khong mo duoc %s.\n"
               "        Hay chay: sudo insmod ~/udmabuf/u-dma-buf.ko udmabuf0=134217728\n", path);
        exit(1);
    }
    unsigned long long val = 0;
    if (fscanf(f, "%llx", &val) != 1) {
        printf("[ERROR] Loi doc gia tri tu %s\n", path);
        fclose(f); exit(1);
    }
    fclose(f);
    return (uint64_t)val;
}

/* =========================================================
 * DMA reset va wait
 * ========================================================= */
static int dma_reset(volatile void *dma) {
    reg_wr(dma, MM2S_DMACR, DMA_CR_RESET);
    reg_wr(dma, S2MM_DMACR, DMA_CR_RESET);
    for (int i = 0; i < 500000; i++) {
        if (!(reg_rd(dma, MM2S_DMACR) & DMA_CR_RESET) &&
            !(reg_rd(dma, S2MM_DMACR) & DMA_CR_RESET)) return 1;
    }
    printf("[FAIL] DMA reset timeout!\n");
    return 0;
}
static int wait_dma_done(volatile void *dma, uint32_t sr_off,
                         const char *name, int row_id) {
    for (int i = 0; i < 10000000; i++) {
        uint32_t sr = reg_rd(dma, sr_off);
        if (sr & DMA_SR_ERR_IRQ) {
            printf("[FAIL] Row %d %s DMA error! DMASR=0x%08x\n", row_id, name, sr);
            return 0;
        }
        if ((sr & DMA_SR_IOC_IRQ) && (sr & DMA_SR_IDLE)) {
            reg_wr(dma, sr_off, DMA_SR_IOC_IRQ);
            return 1;
        }
    }
    printf("[FAIL] Row %d %s DMA timeout!\n", row_id, name);
    return 0;
}

/* =========================================================
 * Softmax chuan tren CPU
 * ========================================================= */
static void compute_ideal_softmax(const uint32_t *in_q626,
                                   double *ideal_out, int n) {
    double max_x = q626_to_double(in_q626[0]);
    for (int i = 1; i < n; i++) {
        double v = q626_to_double(in_q626[i]);
        if (v > max_x) max_x = v;
    }
    double sum_exp = 0.0;
    for (int i = 0; i < n; i++) {
        double e = exp(q626_to_double(in_q626[i]) - max_x);
        ideal_out[i] = e;
        sum_exp += e;
    }
    for (int i = 0; i < n; i++) ideal_out[i] /= sum_exp;
}

/* Keep the first (lowest-index) element when scores are equal. */
static void topk_insert(double values[TOP_K], int indices[TOP_K],
                        double value, int index) {
    for (int pos = 0; pos < TOP_K; pos++) {
        if (value > values[pos]) {
            for (int j = TOP_K - 1; j > pos; j--) {
                values[j] = values[j - 1];
                indices[j] = indices[j - 1];
            }
            values[pos] = value;
            indices[pos] = index;
            return;
        }
    }
}

static int topk_overlap(const int a[TOP_K], const int b[TOP_K]) {
    int common = 0;
    for (int i = 0; i < TOP_K; i++)
        for (int j = 0; j < TOP_K; j++)
            if (a[i] == b[j]) {
                common++;
                break;
            }
    return common;
}

/* KL(golden || HW); normalize HW and floor tiny probabilities before log(). */
static double kl_golden_hw(const double *golden, const uint32_t *hw_raw,
                           int n, double hw_sum) {
    double q_sum = 0.0;
    for (int i = 0; i < n; i++) {
        double q = hw_sum > 0.0
            ? q131_to_double(hw_raw[i]) / hw_sum
            : 1.0 / (double)n;
        if (q < KL_EPS) q = KL_EPS;
        q_sum += q;
    }

    double kl = 0.0;
    for (int i = 0; i < n; i++) {
        double p = golden[i];
        double q = hw_sum > 0.0
            ? q131_to_double(hw_raw[i]) / hw_sum
            : 1.0 / (double)n;
        if (q < KL_EPS) q = KL_EPS;
        q /= q_sum;
        if (p > 0.0) kl += p * log(p / q);
    }
    return kl;
}

/* =========================================================
 * TEN CAC CHE DO
 * ========================================================= */
#define NUM_MODES 9
static const char *mode_names[NUM_MODES] = {
    "Original  (Q6.26 ~ [-4, +4)  - Code goc, 2x xorshift)",
    "Uniform_S (Deu    [-2, +2)   - Nho, RTL hoat dong tot)",
    "Uniform_F (Deu    [-8, +8)   - Gan day Q6.26)",
    "Gaussian (Sigma=2, clipped to range C [-16,+15.9999])",
    "Dominant  (Spike +7.5        - 1 phan tu vuot troi)",
    "Near_Zero ([-0.02,+0.02)     - Gia tri gan bang nhau)",
    "Near_Zero ([-0.03,+0.03)     - Gia tri gan bang nhau)",
    "Ascending (Tang dan -2..+6   - Max cuoi row)",
    "Descending(Giam dan +6..-2   - Max dau row)",
    "Range_C_10000 ([-16,+15.9999], 10k vectors)",
};

/* =========================================================
 * SINH DU LIEU THEO CHE DO
 * ========================================================= */
static void generate_row(int mode, uint32_t *row_ptr, int row_idx,
                          uint32_t *rng_state) {
    uint32_t *rng = rng_state;
    switch (mode) {
    case 0:
        for (int c = 0; c < ROW_LEN; c++) {
            int32_t a = (int32_t)(xorshift32(rng) & 0x0FFFFFFFU) - (1 << 27);
            int32_t b = (int32_t)(xorshift32(rng) & 0x0FFFFFFFU) - (1 << 27);
            row_ptr[c] = (uint32_t)(a + b);
        }
        break;

    case 1:
        for (int c = 0; c < ROW_LEN; c++)
            row_ptr[c] = double_to_q626(xorshift_uniform(rng, -2.0, 2.0));
        break;

    case 2:
        for (int c = 0; c < ROW_LEN; c++)
            row_ptr[c] = double_to_q626(xorshift_uniform(rng, -8.0, 8.0));
        break;

    case 3:
        for (int c = 0; c < ROW_LEN; c++) {
            double v = xorshift_gaussian(rng, 2.0);
            if (v > RANGE_C_MAX) v = RANGE_C_MAX;
            if (v < RANGE_C_MIN) v = RANGE_C_MIN;
            row_ptr[c] = double_to_q626(v);
        }
        break;

    case 4: {
        int spike_pos = (row_idx * 1234567 + 89) % ROW_LEN;
        for (int c = 0; c < ROW_LEN; c++) {
            if (c == spike_pos)
                row_ptr[c] = double_to_q626(7.5);
            else
                row_ptr[c] = double_to_q626(xorshift_uniform(rng, -1.0, 1.0));
        }
        break;
    }

    case 5:
        for (int c = 0; c < ROW_LEN; c++)
            row_ptr[c] = double_to_q626(xorshift_uniform(rng, -0.02, 0.02));
            row_ptr[c] = double_to_q626(xorshift_uniform(rng, -0.03, 0.03));
        break;

    /* ---- [6] ASCENDING: Tang dan tu -2 den +6, max o vi tri cuoi ---- */
    case 6:
        for (int c = 0; c < ROW_LEN; c++) {
            double v = -2.0 + 8.0 * (double)c / (double)(ROW_LEN - 1);
            row_ptr[c] = double_to_q626(v);
        }
        break;

    /* ---- [7] DESCENDING: Giam dan tu +6 den -2, max o vi tri dau ---- */
    case 7:
        for (int c = 0; c < ROW_LEN; c++) {
            double v = 6.0 - 8.0 * (double)c / (double)(ROW_LEN - 1);
            row_ptr[c] = double_to_q626(v);
        }
        break;

    case 8:
        for (int c = 0; c < ROW_LEN; c++)
            row_ptr[c] = double_to_q626(
                xorshift_uniform(rng, RANGE_C_MIN, RANGE_C_MAX));
        break;

    default:
        for (int c = 0; c < ROW_LEN; c++)
            row_ptr[c] = 0;
        break;
    }

    (void)row_idx;
}

/* =========================================================
 * Struct luu ket qua tung mode
 * ========================================================= */
typedef struct {
    int    mode;
    int    ok;
    double cpu_ms;
    double fpga_ms;
    double speedup;
    double latency_ms_per_row;
    double throughput_rows_per_sec;
    double throughput_elems_per_sec;
    double payload_bandwidth_gbs;
    double dma_bandwidth_gbs;
    double sum_prob_mean;
    double sum_prob_err_mean;
    double l1_mean_pct;
    double l1_min_pct;
    double l1_max_pct;
    double mae;
    double mse;
    double rmse;
    double max_abs_err;
    double mean_rel_err;
    double max_rel_err;
    double kl_mean;
    uint64_t relative_points_used;
    uint64_t relative_points_filtered;
    int    argmax_match;
    int    argmax_total;
    int    top5_set_match;
    uint64_t top5_overlap_sum;
    double top5_overlap_pct;
} ModeResult;

/* =========================================================
 * In bang ket qua mot mode (can chinh deu)
 * ========================================================= */
/*
 * Layout bang:
 *   +----------------------------------+--------------------------+
 *   | Label (32 ky tu, can trai)       | Value (24 ky tu, can phai)|
 *   +----------------------------------+--------------------------+
 * Tong chieu rong: 1+32+1+1+24+1 = 60 ky tu + newline
 */
#define COL_L     34               /* chieu rong cot nhan  */
#define COL_R     24               /* chieu rong cot gia tri */
#define COL_TOTAL (COL_L + 3 + COL_R) /* toan bo noi dung: label + " | " + value */

static void print_sep(void) {
    printf("    +");
    for (int i = 0; i < COL_L; i++) putchar('-');
    printf("+");
    for (int i = 0; i < COL_R; i++) putchar('-');
    printf("+\n");
}

/* Title dong: span toan bo bang */
static void print_title(const char *title) {
    printf("    | %-*s |\n", COL_TOTAL, title);
}

/* Data dong: label trai, value phai */
#define ROW_STR(label, fmt, ...) \
    printf("    | %-*s | %*s |\n", COL_L, (label), COL_R, \
           (snprintf(_vbuf, sizeof(_vbuf), fmt, ##__VA_ARGS__), _vbuf))

static void print_mode_table(const ModeResult *r) {
    char _vbuf[64];
    char title[64];

    print_sep();
    snprintf(title, sizeof(title), "Mode %d results", r->mode);
    print_title(title);
    print_sep();

    ROW_STR("Samples (rows x 4096 elem)",  "%d rows",        r->argmax_total);
    ROW_STR("CPU Softmax",                 "%.3f ms",        r->cpu_ms);
    ROW_STR("FPGA E2E",                    "%.3f ms",        r->fpga_ms);
    ROW_STR("Speedup  CPU / FPGA E2E",     "%.3fx",          r->speedup);
    print_sep();
    ROW_STR("Latency per row",             "%.4f ms",        r->latency_ms_per_row);
    ROW_STR("Throughput",                  "%.2f rows/s",    r->throughput_rows_per_sec);
    ROW_STR("Throughput",                  "%.3e elem/s",    r->throughput_elems_per_sec);
    ROW_STR("Payload BW  (in + out)",      "%.4f GB/s",      r->payload_bandwidth_gbs);
    ROW_STR("DMA BW  (2x in + 1x out)",    "%.4f GB/s",      r->dma_bandwidth_gbs);
    print_sep();
    ROW_STR("SumProb mean",                "%.9f",           r->sum_prob_mean);
    ROW_STR("SumProb abs error mean",      "%.3e",           r->sum_prob_err_mean);
    print_sep();
    ROW_STR("L1 mean  / max per row",      "%.4f%% / %.4f%%",r->l1_mean_pct, r->l1_max_pct);
    ROW_STR("MAE",                         "%.4e",           r->mae);
    ROW_STR("MSE",                         "%.4e",           r->mse);
    ROW_STR("RMSE",                        "%.4e",           r->rmse);
    ROW_STR("Max absolute error",          "%.4e",           r->max_abs_err);
    print_sep();
    ROW_STR("Rel error mean  (>= 1 LSB)",  "%.4f%%",         r->mean_rel_err);
    ROW_STR("Rel error max   (>= 1 LSB)",  "%.4f%%",         r->max_rel_err);
    ROW_STR("Rel points kept",             "%llu",           (unsigned long long)r->relative_points_used);
    ROW_STR("Rel points dropped",          "%llu",           (unsigned long long)r->relative_points_filtered);
    print_sep();
    ROW_STR("Argmax match",                "%d / %d",        r->argmax_match, r->argmax_total);
    ROW_STR("Top-5 exact set match",        "%d / %d (%.2f%%)", r->top5_set_match, r->argmax_total,
            100.0 * (double)r->top5_set_match / (double)r->argmax_total);
    ROW_STR("Top-5 overlap (mean)",        "%.2f%%",         r->top5_overlap_pct);
    ROW_STR("KL divergence (gold || HW)",  "%.6e / row",     r->kl_mean);
    print_sep();
    printf("\n");
}

/* =========================================================
 * Chay mot mode, tra ve ket qua
 * ========================================================= */
static ModeResult run_mode(int mode,
                            uint32_t *mat_in,
                            uint32_t *mat_out,
                            double   *ideal_mat,
                            uint64_t  phys_in,
                            uint64_t  phys_out,
                            volatile void *dma) {
    ModeResult res;
    memset(&res, 0, sizeof(res));
    res.mode = mode;
    int run_rows = (mode == 8) ? MODE8_SAMPLES : NUM_ROWS;
    size_t total_elems = (size_t)run_rows * (size_t)ROW_LEN;
    uint32_t rng = 0x20261203U;

    long long gen_ns = 0;
    long long cpu_ns = 0;
    long long fpga_ns = 0;
    double global_abs_sum = 0.0, global_sq_sum = 0.0;
    double global_rel_sum = 0.0;
    double global_kl_sum = 0.0;
    double global_max_abs = 0.0, global_max_rel = 0.0;
    double sum_abs_sum_err = 0.0;
    double sum_sum_p = 0.0, min_sum_p = 1e9, max_sum_p = 0.0;
    double sum_l1 = 0.0, min_l1 = 1e9, max_l1 = 0.0;
    int argmax_match = 0;
    int top5_set_match = 0;
    uint64_t top5_overlap_sum = 0;

    char fname[64];
    snprintf(fname, sizeof(fname), "result_mode%d.txt", mode);
    FILE *fout = fopen(fname, "w");
    if (fout) {
        fprintf(fout, "Mode [%d]: %s\n", mode, mode_names[mode]);
        fprintf(fout, "Relative-error statistics include only golden >= 1 LSB (2^-31).\n\n");
        fprintf(fout, "Row | SumProbHW | L1(%%) | MAE | MSE | RMSE | MaxAbs | MeanRel(%%) | MaxRel(%%) | RelUsed | RelDropped | Argmax | Top5Set | Top5Common | KL(golden||HW)\n");
    }

    if (!dma_reset(dma)) {
        printf("    [Mode %d] DMA reset FAIL!\n", mode);
        res.ok = 0;
        if (fout) fclose(fout);
        return res;
    }

    for (int batch_start = 0; batch_start < run_rows; batch_start += NUM_ROWS) {
        int batch_rows = run_rows - batch_start;
        if (batch_rows > NUM_ROWS) batch_rows = NUM_ROWS;

        struct timespec t0, t1;
        clock_gettime(CLOCK_MONOTONIC, &t0);
        for (int r = 0; r < batch_rows; r++)
            generate_row(mode, mat_in + (size_t)r * ROW_LEN,
                         batch_start + r, &rng);
        clock_gettime(CLOCK_MONOTONIC, &t1);
        gen_ns += get_ns(t0, t1);
        __sync_synchronize();

        clock_gettime(CLOCK_MONOTONIC, &t0);
        for (int r = 0; r < batch_rows; r++)
            compute_ideal_softmax(mat_in + (size_t)r * ROW_LEN,
                                  ideal_mat + (size_t)r * ROW_LEN,
                                  ROW_LEN);
        clock_gettime(CLOCK_MONOTONIC, &t1);
        cpu_ns += get_ns(t0, t1);

        struct timespec e2e_t0, e2e_t1;
        clock_gettime(CLOCK_MONOTONIC, &e2e_t0);
        for (int r = 0; r < batch_rows; r++) {
            int global_row = batch_start + r;
            uint32_t row_src_phys = (uint32_t)(phys_in + (uint64_t)r * ROW_BYTES);
            uint32_t row_dst_phys = (uint32_t)(phys_out + (uint64_t)r * ROW_BYTES);

            reg_wr(dma, MM2S_DMACR, DMA_CR_RS | DMA_CR_IOC_EN);
            reg_wr(dma, MM2S_DMASR, DMA_SR_IOC_IRQ);
            reg_wr(dma, MM2S_SA, row_src_phys);
            reg_wr(dma, MM2S_LENGTH, ROW_BYTES);
            if (!wait_dma_done(dma, MM2S_DMASR, "MM2S-Pass1", global_row)) {
                res.ok = 0; if (fout) fclose(fout); return res;
            }

            delay_ns(500);

            reg_wr(dma, S2MM_DMACR, DMA_CR_RS | DMA_CR_IOC_EN);
            reg_wr(dma, S2MM_DMASR, DMA_SR_IOC_IRQ);
            reg_wr(dma, S2MM_DA, row_dst_phys);
            reg_wr(dma, S2MM_LENGTH, ROW_BYTES);

            reg_wr(dma, MM2S_DMACR, DMA_CR_RS | DMA_CR_IOC_EN);
            reg_wr(dma, MM2S_DMASR, DMA_SR_IOC_IRQ);
            reg_wr(dma, MM2S_SA, row_src_phys);
            reg_wr(dma, MM2S_LENGTH, ROW_BYTES);

            if (!wait_dma_done(dma, MM2S_DMASR, "MM2S-Pass2", global_row) ||
                !wait_dma_done(dma, S2MM_DMASR, "S2MM",       global_row)) {
                res.ok = 0; if (fout) fclose(fout); return res;
            }
        }
        clock_gettime(CLOCK_MONOTONIC, &e2e_t1);
        fpga_ns += get_ns(e2e_t0, e2e_t1);
        printf("    [Mode %d] ... %d / %d rows complete\n",
               mode, batch_start + batch_rows, run_rows);

        for (int r = 0; r < batch_rows; r++) {
            int global_row = batch_start + r;
            const uint32_t *out_ptr = mat_out + (size_t)r * ROW_LEN;
            const double   *idl_ptr = ideal_mat + (size_t)r * ROW_LEN;
            double row_sum_hw = 0.0, row_l1 = 0.0, row_sq = 0.0;
            double row_max_abs = 0.0, row_rel_sum = 0.0, row_max_rel = 0.0;
            uint64_t row_rel_used = 0, row_rel_filtered = 0;
            int hw_argmax = 0, idl_argmax = 0;
            double hw_top_values[TOP_K] = {-1.0, -1.0, -1.0, -1.0, -1.0};
            double idl_top_values[TOP_K] = {-1.0, -1.0, -1.0, -1.0, -1.0};
            int hw_top_indices[TOP_K] = {-1, -1, -1, -1, -1};
            int idl_top_indices[TOP_K] = {-1, -1, -1, -1, -1};

            for (int c = 0; c < ROW_LEN; c++) {
                double hw_p  = q131_to_double(out_ptr[c]);
                double idl_p = idl_ptr[c];
                double err   = fabs(hw_p - idl_p);

                row_sum_hw     += hw_p;
                row_l1         += err;
                row_sq         += err * err;
                global_abs_sum += err;
                global_sq_sum  += err * err;
                if (err > row_max_abs)    row_max_abs    = err;
                if (err > global_max_abs) global_max_abs = err;

                if (idl_p >= ONE_LSB_Q131) {
                    double rel_pct = 100.0 * err / idl_p;
                    row_rel_sum  += rel_pct;
                    row_rel_used++;
                    global_rel_sum += rel_pct;
                    res.relative_points_used++;
                    if (rel_pct > row_max_rel)  row_max_rel  = rel_pct;
                    if (rel_pct > global_max_rel) global_max_rel = rel_pct;
                } else {
                    row_rel_filtered++;
                    res.relative_points_filtered++;
                }

                if (hw_p  > q131_to_double(out_ptr[hw_argmax])) hw_argmax  = c;
                if (idl_p > idl_ptr[idl_argmax])                idl_argmax = c;
                topk_insert(hw_top_values, hw_top_indices, hw_p, c);
                topk_insert(idl_top_values, idl_top_indices, idl_p, c);
            }

            double row_l1_pct  = row_l1 * 100.0;
            double row_mae     = row_l1 / (double)ROW_LEN;
            double row_mse     = row_sq / (double)ROW_LEN;
            double row_rmse    = sqrt(row_mse);
            double row_mean_rel= row_rel_used
                                 ? row_rel_sum / (double)row_rel_used : 0.0;
            int am_ok = (hw_argmax == idl_argmax);
            if (am_ok) argmax_match++;
            int top5_common = topk_overlap(hw_top_indices, idl_top_indices);
            int top5_ok = (top5_common == TOP_K);
            if (top5_ok) top5_set_match++;
            top5_overlap_sum += (uint64_t)top5_common;
            double row_kl = kl_golden_hw(idl_ptr, out_ptr, ROW_LEN, row_sum_hw);
            global_kl_sum += row_kl;

            sum_abs_sum_err += fabs(1.0 - row_sum_hw);
            sum_sum_p += row_sum_hw;
            if (row_sum_hw < min_sum_p) min_sum_p = row_sum_hw;
            if (row_sum_hw > max_sum_p) max_sum_p = row_sum_hw;
            sum_l1 += row_l1_pct;
            if (row_l1_pct < min_l1) min_l1 = row_l1_pct;
            if (row_l1_pct > max_l1) max_l1 = row_l1_pct;

            if (fout)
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

    if (fout) fclose(fout);

    res.ok      = 1;
    res.cpu_ms  = (double)cpu_ns  / 1e6;
    res.fpga_ms = (double)fpga_ns / 1e6;
    res.speedup = (fpga_ns > 0) ? (double)cpu_ns / (double)fpga_ns : 0.0;

    double fpga_s = (double)fpga_ns / 1e9;
    res.latency_ms_per_row       = res.fpga_ms / (double)run_rows;
    res.throughput_rows_per_sec  = fpga_s > 0.0 ? (double)run_rows / fpga_s : 0.0;
    res.throughput_elems_per_sec = fpga_s > 0.0 ? (double)total_elems / fpga_s : 0.0;
    res.payload_bandwidth_gbs    = fpga_s > 0.0
        ? ((double)run_rows * (double)ROW_BYTES * 2.0) / fpga_s / 1e9 : 0.0;
    res.dma_bandwidth_gbs        = fpga_s > 0.0
        ? ((double)run_rows * (double)ROW_BYTES * 3.0) / fpga_s / 1e9 : 0.0;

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

    /* 1-line summary */
    printf("    [Mode %d] Gen: %.1f ms | CPU: %.2f ms | FPGA E2E: %.2f ms"
           " | Speedup: %.2fx | SumProb: %.6f | L1: %.4f%%"
            " | MAE: %.3e | ArgMatch: %d/%d | Top5: %d/%d | KL: %.3e\n",
           mode, (double)gen_ns/1e6, res.cpu_ms, res.fpga_ms, res.speedup,
           res.sum_prob_mean, res.l1_mean_pct, res.mae,
            res.argmax_match, res.argmax_total,
            res.top5_set_match, res.argmax_total, res.kl_mean);

    /* Bang chi tiet can chinh */
    print_mode_table(&res);

    return res;
}

static void print_table_border(FILE *out, const int *widths, size_t count) {
    fputs("  +", out);
    for (size_t c = 0; c < count; c++) {
        for (int i = 0; i < widths[c] + 2; i++) fputc('-', out);
        fputc('+', out);
    }
    fputc('\n', out);
}

static void print_final_summary(FILE *out, const ModeResult results[NUM_MODES]) {
    static const int perf_widths[] = {5, 8, 10, 12, 8, 12, 12, 12, 10, 10};
    static const int quality_widths[] = {5, 10, 10, 10, 10, 11, 11, 11, 13, 13, 13, 11};

    fprintf(out, "\nBANG TONG KET TAT CA %d MODE - PERFORMANCE\n", NUM_MODES);
    print_table_border(out, perf_widths, sizeof(perf_widths) / sizeof(perf_widths[0]));
    fprintf(out,
        "  | %-5s | %8s | %10s | %12s | %8s | %12s | %12s | %12s | %10s | %10s |\n",
        "Mode", "Rows", "CPU ms", "FPGA E2E ms", "Speedup",
        "Latency ms", "Rows/s", "Elems/s", "Pay GB/s", "DMA GB/s");
    print_table_border(out, perf_widths, sizeof(perf_widths) / sizeof(perf_widths[0]));
    for (int m = 0; m < NUM_MODES; m++) {
        const ModeResult *r = &results[m];
        char mode_label[8];
        snprintf(mode_label, sizeof(mode_label), "[%d]", m);
        if (!r->ok) {
            fprintf(out,
            "  | %-5s | %8s | %10s | %12s | %8s | %12s | %12s | %12s | %10s | %10s |\n",
                mode_label, "FAILED", "-", "-", "-", "-", "-", "-", "-", "-");
            continue;
        }
        fprintf(out,
            "  | %-5s | %8d | %10.3f | %12.3f | %8.2fx | %12.4f | %12.2f | %12.3e | %10.4f | %10.4f |\n",
            mode_label, r->argmax_total, r->cpu_ms, r->fpga_ms, r->speedup,
            r->latency_ms_per_row, r->throughput_rows_per_sec,
            r->throughput_elems_per_sec, r->payload_bandwidth_gbs,
            r->dma_bandwidth_gbs);
    }
    print_table_border(out, perf_widths, sizeof(perf_widths) / sizeof(perf_widths[0]));

    fprintf(out, "\nBANG TONG KET TAT CA %d MODE - ACCURACY / AGREEMENT\n", NUM_MODES);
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
        "Thresholds: |SumProb-1| < 0.001 | L1 max/row <= 0.1%% | MAE < 1e-5 | Strict Argmax = 100%%\n");
}

/* =========================================================
 * MAIN
 * ========================================================= */
int main(void) {
    setvbuf(stdout, NULL, _IONBF, 0);

    printf("==================================================================================\n");
    printf("  SOFTMAX BENCHMARK - CHAY TAT CA %d MODE TU DONG\n", NUM_MODES);
    printf("  Board: KV260 | DDR4 HP0 | AXI DMA Direct | udmabuf | Q6.26 -> Q1.31\n");
    printf("==================================================================================\n");
    for (int m = 0; m < NUM_MODES; m++)
        printf("  [%d] %s\n", m, mode_names[m]);
    printf("==================================================================================\n\n");

    size_t total_elems = (size_t)NUM_ROWS * (size_t)ROW_LEN;
    size_t total_bytes = total_elems * sizeof(uint32_t);
    size_t ubuf_bytes  = total_bytes * 2;

    uint64_t ubuf_phys = read_sysfs_hex("/sys/class/u-dma-buf/udmabuf0/phys_addr");
    printf("[INFO] udmabuf0 phys_addr = 0x%08llx\n", (unsigned long long)ubuf_phys);
    if (ubuf_phys + ubuf_bytes > 0x80000000ULL) {
        printf("[ERROR] udmabuf0 nam ngoai DDR Low 2GB!\n");
        return 1;
    }

    int fd_ubuf = open("/dev/udmabuf0", O_RDWR | O_SYNC);
    if (fd_ubuf < 0) { printf("[ERROR] Khong mo /dev/udmabuf0. Chay bang sudo!\n"); return 1; }

    void *ubuf_virt = mmap(NULL, ubuf_bytes, PROT_READ | PROT_WRITE,
                           MAP_SHARED, fd_ubuf, 0);
    if (ubuf_virt == MAP_FAILED) { printf("[ERROR] mmap udmabuf0 that bai!\n"); return 1; }

    uint32_t *mat_in  = (uint32_t *)ubuf_virt;
    uint32_t *mat_out = (uint32_t *)((uint8_t *)ubuf_virt + total_bytes);
    uint64_t  phys_in  = ubuf_phys;
    uint64_t  phys_out = ubuf_phys + total_bytes;

    double *ideal_mat = (double *)malloc(total_elems * sizeof(double));
    if (!ideal_mat) { printf("[ERROR] Khong du RAM cho ideal_mat!\n"); return 1; }

    int fd_mem = open("/dev/mem", O_RDWR | O_SYNC);
    if (fd_mem < 0) { printf("[ERROR] Khong mo /dev/mem!\n"); return 1; }

    volatile void *dma = mmap(NULL, DMA_MAP_SIZE, PROT_READ | PROT_WRITE,
                              MAP_SHARED, fd_mem, (off_t)DMA_BASE_PHYS);
    if (dma == MAP_FAILED) { printf("[ERROR] mmap DMA that bai!\n"); return 1; }

    ModeResult results[NUM_MODES];
    for (int m = 0; m < NUM_MODES; m++) {
        printf("\n[MODE %d/%d] %s\n", m, NUM_MODES - 1, mode_names[m]);
        printf("--------------------------------------------------------------------------\n");
        results[m] = run_mode(m, mat_in, mat_out, ideal_mat,
                              phys_in, phys_out, dma);
        printf("--------------------------------------------------------------------------\n");
    }

    print_final_summary(stdout, results);

    /* ---- Luu cung bang tong ket da can cot ra file ---- */
    FILE *fsummary = fopen("result_summary_all_modes.txt", "w");
    if (fsummary) {
        print_final_summary(fsummary, results);
        fclose(fsummary);
        printf("\n  Da luu tong ket: result_summary_all_modes.txt\n");
        printf("  Chi tiet tung mode: result_mode0.txt ... result_mode8.txt\n\n");
    }
    free(ideal_mat);
    munmap(ubuf_virt, ubuf_bytes);
    munmap((void *)dma, DMA_MAP_SIZE);
    close(fd_ubuf);
    close(fd_mem);
    return 0;
}