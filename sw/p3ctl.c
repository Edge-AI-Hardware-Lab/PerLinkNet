/* p3ctl.c -- Board control program on the Arm cores: weight and template loading, replay, live receive, record logging and checks.
 * PerLinkNet: Real-Time Classification of Concurrent Drone Links With a Replicated Classifier Array.
 */

#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <getopt.h>
#include <signal.h>
#include <math.h>
#include "p3hw.h"

static volatile uint32_t *Wr, *Rdma, *Cdma, *Ad;
static int is_tpl;
static const char *corrupt_spec;
static volatile sig_atomic_t stop_req;
static void on_sig(int s) { (void)s; stop_req = 1; }

static struct { double fnode, secs; int once, chunk, hold; const char *buf, *out, *csv;
                double lo, fs; int gain, shift, noinit; } o =
    { 245.76e6, 10, 0, 1024, 0, "heap,huge", NULL, NULL, 1.30e9, 61.44e6, 30, 4, 0 };

static int open_pl(void)
{
    uint32_t pl0;
    volatile uint32_t *crl;
    if (!pl_loaded()) { fprintf(stderr, "PL not loaded (fpga0 state != operating)\n"); return -1; }
    crl = p3_map(PS_CRL_APB, 0x1000);
    pl0 = rd32(crl, CRL_PL0_REF);
    if (!(pl0 & (1u << 24))) {
        fprintf(stderr, "pl_clk0 is gated (PL0_REF 0x%08X): run 'p3ctl fixup' (before loading)\n", pl0);
        return -1;
    }
    Wr   = p3_map(P3_WRAP_BASE, 0x1000);
    Rdma = p3_map(P3_REPDMA_BASE, 0x1000);
    Cdma = p3_map(P3_RECDMA_BASE, 0x1000);
    Ad   = p3_map(P3_AD9361_BASE, 0x10000);
    if (rd32(Wr, W_ID) != P3HW_ID) {
        fprintf(stderr, "wrong bitstream: wrapper ID 0x%08X (want 0x%08X)\n", rd32(Wr, W_ID), P3HW_ID);
        return -1;
    }
    if (dmac_check(Rdma, "replay") || dmac_check(Cdma, "record")) return -1;
    is_tpl = (rd32(Wr, T_INFO) >> 24) == 0x54;
    return 0;
}

static uint64_t rd64(uint32_t lo_off)
{
    uint32_t lo = rd32(Wr, lo_off);
    return ((uint64_t)rd32(Wr, lo_off + 4) << 32) | lo;
}

static void counters(FILE *f, double t)
{
    fprintf(f, "%9.3f cyc %llu samp %llu tcyc %llu | rec %u drop %u desc %u route %u swp %u res %u win %u"
            " | starve %u liveovf %u status 0x%08X rep_level %u\n", t,
            (unsigned long long)rd64(W_CYC_LO), (unsigned long long)rd64(W_SAMP_LO),
            (unsigned long long)rd64(W_TCYC_LO), rd32(Wr, W_REC_CNT), rd32(Wr, W_REC_DROP),
            rd32(Wr, W_N_DESC), rd32(Wr, W_N_ROUTE), rd32(Wr, W_N_SWP), rd32(Wr, W_N_RES),
            rd32(Wr, W_N_WIN), rd32(Wr, W_STARVE), rd32(Wr, W_LIVE_OVF), rd32(Wr, W_STATUS),
            rd32(Wr, W_REP_LEVEL));
    if (is_tpl) fprintf(f, "          tpl %u (template results sent)\n", rd32(Wr, T_NTPL));
    fflush(f);
}

static int cmd_status(void)
{
    uint32_t cfg, n, i;
    if (open_pl()) return 1;
    cfg = rd32(Wr, W_CFG); n = cfg & 0xFF;
    printf("p3_hw_wrap ID 0x%08X  version %u  N %u  REP_AW %u REC_AW %u\n", rd32(Wr, W_ID),
           cfg >> 24, n, (cfg >> 8) & 0xFF, (cfg >> 16) & 0xFF);
    printf("axi_ad9361 VERSION 0x%08X (vendor core 0x000A0162)\n", rd32(Ad, 0x0000));
    wr32(Wr, W_SCRATCH, 0xC0DEF00Du);
    printf("SCRATCH write/read 0x%08X\n", rd32(Wr, W_SCRATCH));
    printf("CTRL 0x%08X PACE %u weights loaded %u\n", rd32(Wr, W_CTRL), rd32(Wr, W_PACE), rd32(Wr, W_WCMD));
    printf("windows %u gapped %u bind %u hop %u overflow %u ring %u dbuf_ovf 0x%X ctrl_out 0x%02X\n",
           rd32(Wr, W_WIN_TOTAL), rd32(Wr, W_WIN_GAP), rd32(Wr, W_N_BIND), rd32(Wr, W_N_HOP),
           rd32(Wr, W_N_OVFL), rd32(Wr, W_RING_N), rd32(Wr, W_DBUF_OVF), rd32(Wr, W_CTRL_OUT));
    for (i = 0; i <= n && i < 64; i++)
        printf("  row %2u 0x%08X nwin %u\n", i, rd32(Wr, W_ROW(i)), rd32(Wr, W_NWIN(i)));
    if (is_tpl) {
        uint32_t ti = rd32(Wr, T_INFO), tc = rd32(Wr, T_CMD);
        printf("TEMPLATE build: T_INFO 0x%08X (tap %u b, %u templates per bank), words stored %u, "
               "len01 0x%08X len23 0x%08X bnd 0x%06X, pushes %u, array %s, word error %u, TPL records %u\n",
               ti, (ti >> 16) & 0xFF, ti & 0xFFFF, rd32(Wr, T_WCNT), rd32(Wr, T_LEN01), rd32(Wr, T_LEN23),
               rd32(Wr, T_BND), tc & 0xFFFF, (tc >> 20) & 1 ? "held in reset" : "running", (tc >> 24) & 1,
               rd32(Wr, T_NTPL));
    } else printf("not a template build (T_INFO 0x%08X)\n", rd32(Wr, T_INFO));
    counters(stdout, 0);
    return 0;
}

static long load_bank(const char *dir, int b, uint64_t **lo, uint8_t **hi)
{
    char fn[512], line[64];
    long n = 0, cap = 1 << 17;
    FILE *f;
    snprintf(fn, sizeof fn, "%s/tpl_bank%d.hex", dir, b);
    if (!(f = fopen(fn, "r"))) { perror(fn); return -1; }
    *lo = malloc(cap * 8); *hi = malloc(cap);
    while (fgets(line, sizeof line, f)) {
        char h[3] = {0};
        if (strspn(line, "0123456789abcdefABCDEF") != 18) continue;
        if (n == cap) { cap *= 2; *lo = realloc(*lo, cap * 8); *hi = realloc(*hi, cap); }
        memcpy(h, line, 2);
        (*hi)[n] = (uint8_t)strtoul(h, NULL, 16);
        (*lo)[n] = strtoull(line + 2, NULL, 16);
        n++;
    }
    fclose(f);
    return n;
}

static int load_cfg(const char *dir, unsigned cfg[7])
{
    char fn[512], line[64];
    int n = 0;
    FILE *f;
    snprintf(fn, sizeof fn, "%s/tpl_cfg.hex", dir);
    if (!(f = fopen(fn, "r"))) { perror(fn); return -1; }
    while (n < 7 && fgets(line, sizeof line, f))
        if (strspn(line, "0123456789abcdefABCDEF") >= 1) cfg[n++] = (unsigned)strtoul(line, NULL, 16);
    fclose(f);
    return n == 7 ? 0 : -1;
}

static int cmd_tplload(const char *dir)
{
    uint64_t *lo[4]; uint8_t *hi[4];
    long nw[4], total = 0, w;
    unsigned cfg[7], tc0, tc;
    int b, cb = -1; long ca = -1; unsigned long long cx = 0;
    double t0, t1;
    if (open_pl()) return 1;
    if (!is_tpl) { fprintf(stderr, "not a template build (T_INFO 0x%08X)\n", rd32(Wr, T_INFO)); return 1; }
    if (load_cfg(dir, cfg)) { fprintf(stderr, "bad %s/tpl_cfg.hex\n", dir); return 1; }
    for (b = 0; b < 4; b++) {
        nw[b] = load_bank(dir, b, &lo[b], &hi[b]);
        if (nw[b] != (long)cfg[b] * 32 || cfg[b] > (rd32(Wr, T_INFO) & 0xFFFF)) {
            fprintf(stderr, "bank %d: %ld words, tpl_cfg says %u templates\n", b, nw[b], cfg[b]); return 1;
        }
    }
    if (corrupt_spec) {
        if (sscanf(corrupt_spec, "%d:%ld:%llx", &cb, &ca, &cx) != 3 || cb < 0 || cb > 3 || ca < 0 || ca >= nw[cb]) {
            fprintf(stderr, "bad --corrupt %s\n", corrupt_spec); return 1;
        }
        printf("NEGATIVE CONTROL: bank %d word %ld low 64 bits XOR 0x%016llx (file 0x%02X%016llx)\n",
               cb, ca, cx, hi[cb][ca], (unsigned long long)lo[cb][ca]);
    }
    wr32(Wr, W_CTRL, 0);
    wr32(Wr, W_CTRL, CTRL_CLEAR);
    tc0 = rd32(Wr, T_CMD);
    t0 = now_s();
    for (b = 0; b < 4; b++) {
        wr32(Wr, T_ADDR, (uint32_t)b << 20);
        for (w = 0; w < nw[b]; w++) {
            uint64_t v = lo[b][w];
            if (b == cb && w == ca) v ^= cx;
            wr32(Wr, T_D0, (uint32_t)v);
            wr32(Wr, T_D1, (uint32_t)(v >> 32));
            wr32(Wr, T_D2GO, hi[b][w]);
        }
        total += nw[b];
        if ((rd32(Wr, T_ADDR) & 0x1FFFF) != (uint32_t)nw[b]) {
            fprintf(stderr, "bank %d: T_ADDR 0x%08X after %ld words\n", b, rd32(Wr, T_ADDR), nw[b]); return 1;
        }
    }
    t1 = now_s();
    wr32(Wr, T_LEN01, (cfg[1] << 16) | cfg[0]);
    wr32(Wr, T_LEN23, (cfg[3] << 16) | cfg[2]);
    wr32(Wr, T_BND, (cfg[6] << 14) | (cfg[5] << 7) | cfg[4]);
    wr32(Wr, T_CMD, 2);  sleep_us(1000);
    wr32(Wr, T_CMD, 1);  sleep_us(1000);
    tc = rd32(Wr, T_CMD);
    printf("tplload: %ld words in %.3f s (%.0f words/s), T_WCNT %u, len %u %u %u %u, bounds %u %u %u\n",
           total, t1 - t0, total / (t1 - t0), rd32(Wr, T_WCNT), cfg[0], cfg[1], cfg[2], cfg[3], cfg[4], cfg[5], cfg[6]);
    printf("tplload: T_LEN01 0x%08X T_LEN23 0x%08X T_BND 0x%06X, T_CMD 0x%08X -> 0x%08X (pushes %u, array %s, word error %u)\n",
           rd32(Wr, T_LEN01), rd32(Wr, T_LEN23), rd32(Wr, T_BND), tc0, tc, tc & 0xFFFF,
           (tc >> 20) & 1 ? "HELD IN RESET" : "running", (tc >> 24) & 1);
    {
        int okl = rd32(Wr, T_WCNT) == (uint32_t)total && !((tc >> 20) & 1) && !((tc >> 24) & 1) &&
                  !((tc >> 16) & 1) && (tc & 0xFFFF) > (tc0 & 0xFFFF);
        printf("TPLLOAD %s\n", okl ? "OK" : "BAD");
        return okl ? 0 : 1;
    }
}

static int cmd_tplcheck(const char *dir)
{
    uint64_t *lo; uint8_t *hi;
    unsigned cfg[7];
    long nw, w, nbad = 0, nchk = 0, nnotdone = 0;
    int b;
    double t0;
    if (open_pl()) return 1;
    if (!is_tpl) { fprintf(stderr, "not a template build\n"); return 1; }
    if (load_cfg(dir, cfg)) return 1;
    t0 = now_s();
    for (b = 0; b < 4; b++) {
        nw = load_bank(dir, b, &lo, &hi);
        if (nw != (long)cfg[b] * 32) { fprintf(stderr, "bank %d file length\n", b); return 1; }
        for (w = 0; w < nw; w++) {
            uint32_t r2, r0, r1; int k;
            wr32(Wr, T_RBCMD, ((uint32_t)b << 20) | (uint32_t)w);
            for (k = 0; k < 100 && !((r2 = rd32(Wr, T_RB2)) >> 31); k++) ;
            r0 = rd32(Wr, T_RB0); r1 = rd32(Wr, T_RB1);
            nchk++;
            if (!(r2 >> 31) || ((r2 >> 30) & 1)) { nnotdone++; nbad++; continue; }
            if ((((uint64_t)r1 << 32) | r0) != lo[w] || (r2 & 3) != (hi[w] & 3u)) {
                if (nbad < 10)
                    printf("  readback bank %d word %ld: got 0x%X%08X%08X want 0x%X%016llx\n", b, w, r2 & 3, r1, r0,
                           hi[w] & 3u, (unsigned long long)lo[w]);
                nbad++;
            }
        }
        free(lo); free(hi);
    }
    printf("tplcheck: %ld words read back in %.3f s, %ld differ from the files (%ld not done / schedule ran)\n",
           nchk, now_s() - t0, nbad, nnotdone);
    printf("TPLCHECK %s %ld/%ld\n", nbad == 0 && nchk > 0 ? "PASS" : "FAIL", nchk - nbad, nchk);
    return (nbad == 0 && nchk > 0) ? 0 : 1;
}

static int cmd_weights(const char *fn)
{
    FILE *f = fopen(fn, "r");
    char line[64];
    uint32_t n = 0;
    if (!f) { perror(fn); return 1; }
    if (open_pl()) return 1;
    wr32(Wr, W_CTRL, 0);
    wr32(Wr, W_CTRL, CTRL_CLEAR);
    wr32(Wr, W_WADDR, 0);
    while (fgets(line, sizeof line, f)) {
        char hi[4] = {0}; unsigned long long lo;
        size_t l = strspn(line, "0123456789abcdefABCDEF");
        if (l != 18) continue;
        memcpy(hi, line, 2);
        lo = strtoull(line + 2, NULL, 16);
        wr32(Wr, W_WD0, (uint32_t)lo);
        wr32(Wr, W_WD1, (uint32_t)(lo >> 32));
        wr32(Wr, W_WD2, (uint32_t)strtoul(hi, NULL, 16));
        wr32(Wr, W_WCMD, 1);
        n++;
    }
    fclose(f);
    printf("weights: %u words written, CSR counts %u, W_ADDR %u -> %s\n", n, rd32(Wr, W_WCMD),
           rd32(Wr, W_WADDR), (rd32(Wr, W_WCMD) == n && n > 0) ? "WEIGHTS OK" : "WEIGHTS BAD");
    return (rd32(Wr, W_WCMD) == n && n > 0) ? 0 : 1;
}

#define NSLOT 2
static struct p3_buf rbuf;
static int slot_id[NSLOT];
static unsigned slot_head;
static unsigned long long nrec_logged;
static FILE *rout;

static int rec_init(void)
{
    size_t bytes = (size_t)NSLOT * o.chunk * 32;
    int s;
    if (p3_buf_alloc(&rbuf, bytes, o.buf)) return -1;
    memset(rbuf.va, 0, rbuf.len);
    p3_buf_clean(&rbuf, 0, rbuf.len);
    dmac_reset(Cdma);
    for (s = 0; s < NSLOT; s++)
        slot_id[s] = dmac_submit(Cdma, 0, rbuf.pa + (uint64_t)s * o.chunk * 32, o.chunk * 32, 0);
    slot_head = 0;
    if (o.out && !(rout = fopen(o.out, "wb"))) { perror(o.out); return -1; }
    return 0;
}

static int rec_poll(void)
{
    int got = 0;
    while (dmac_done(Cdma, slot_id[slot_head])) {
        size_t off = (size_t)slot_head * o.chunk * 32;
        p3_buf_invalidate(&rbuf, off, o.chunk * 32);
        if (rout) fwrite((char *)rbuf.va + off, 32, o.chunk, rout);
        nrec_logged += o.chunk; got += o.chunk;
        slot_id[slot_head] = dmac_submit(Cdma, 0, rbuf.pa + off, o.chunk * 32, 0);
        slot_head = (slot_head + 1) % NSLOT;
    }
    return got;
}

static size_t load_scene(const char *fn, uint32_t **words)
{
    FILE *f = fopen(fn, "r");
    size_t n = 0, cap = 1 << 20;
    uint32_t *w;
    char line[64];
    if (!f) { perror(fn); return 0; }
    w = malloc(cap * 4);
    while (fgets(line, sizeof line, f)) {
        if (strspn(line, "0123456789abcdefABCDEF") != 8) continue;
        if (n == cap) w = realloc(w, (cap *= 2) * 4);
        w[n++] = (uint32_t)strtoul(line, NULL, 16);
    }
    fclose(f);
    *words = w;
    return n;
}

static int cmd_replay(const char *scene)
{
    struct p3_buf sb;
    uint32_t *w, st;
    size_t n = load_scene(scene, &w), bytes;
    double t0, tlast = 0, tquiet, t1;
    uint64_t c0, s0, c1, s1;
    int id;
    if (!n || (n & 1)) { fprintf(stderr, "scene needs an even, non-zero sample count (%zu)\n", n); return 1; }
    bytes = n * 4;
    if (open_pl()) return 1;
    printf("scene %s: %zu samples, %s, PACE %u\n", scene, n, o.once ? "single pass" : "cyclic", 4);
    if (p3_buf_alloc(&sb, bytes, o.buf)) return 1;
    memcpy(sb.va, w, bytes);
    p3_buf_clean(&sb, 0, bytes);
    free(w);

    wr32(Wr, W_CTRL, 0);
    dmac_reset(Rdma);
    wr32(Wr, W_CTRL, CTRL_FLUSH);  sleep_us(100);
    wr32(Wr, W_CTRL, CTRL_CLEAR);  sleep_us(10);
    wr32(Wr, W_NSAMP_LO, o.once ? (uint32_t)n : 0);
    wr32(Wr, W_NSAMP_HI, 0);
    wr32(Wr, W_PACE, 4);
    if (rec_init()) return 1;
    wr32(Wr, W_CTRL, CTRL_REC);
    id = dmac_submit(Rdma, sb.pa, 0, (uint32_t)bytes, !o.once);
    wr32(Wr, W_CTRL, CTRL_REC | CTRL_RUN);
    t0 = now_s(); tquiet = t0;
    c0 = rd64(W_CYC_LO); s0 = rd64(W_SAMP_LO);
    while (!stop_req) {
        double t = now_s();
        if (rec_poll()) tquiet = t;
        if (t - tlast >= 1.0) { counters(stdout, t - t0); tlast = t; }
        st = rd32(Wr, W_STATUS);
        if (o.once) {
            if ((st & 2) && t - tquiet > 0.5) break;
        } else if (t - t0 >= o.secs) break;
    }
    t1 = now_s(); c1 = rd64(W_CYC_LO); s1 = rd64(W_SAMP_LO);

    {
        uint32_t left = o.chunk - (uint32_t)((rd32(Wr, W_REC_CNT)) % (uint32_t)o.chunk);
        double tp = now_s();
        if (left != (uint32_t)o.chunk) {
            wr32(Wr, W_PAD, left);
            while (now_s() - tp < 0.5) rec_poll();
        }
    }
    counters(stdout, t1 - t0);
    printf("RATE node clock %.6f MHz (clocks/wall), samples %.6f MS/s, %llu samples in %.3f s\n",
           (double)(c1 - c0) / (t1 - t0) / 1e6, (double)(s1 - s0) / (t1 - t0) / 1e6,
           (unsigned long long)(s1 - s0), t1 - t0);
    printf("STARVE %u REC_DROP %u STATUS 0x%08X records logged %llu\n", rd32(Wr, W_STARVE),
           rd32(Wr, W_REC_DROP), rd32(Wr, W_STATUS), nrec_logged);
    printf("REPLAY %s\n", (rd32(Wr, W_STARVE) == 0 && rd32(Wr, W_REC_DROP) == 0 &&
                           (rd32(Wr, W_STATUS) & 0xF8u) == 0) ? "CLEAN" : "NOT CLEAN");
    wr32(Wr, W_CTRL, CTRL_REC);
    dmac_reset(Rdma);
    (void)id;
    if (rout) { fclose(rout); rout = NULL; }
    return 0;
}

#ifdef P3_LIVE

struct ad9361_rf_phy;
struct ad9361_rf_phy *p3_radio_init(uint64_t lo_hz, uint32_t fs, uint32_t bw,
                                    int gain_db, uint32_t txatt_mdb);
int p3_radio_reg(struct ad9361_rf_phy *phy, uint32_t reg);
#define P3_TXATT_MDB 89750u

static int cmd_live(void)
{
    double t0, tlast = 0, t1;
    uint64_t c0, s0, c1, s1;
    uint32_t ctrl;
    if (open_pl()) return 1;
    if (!o.noinit) {
        struct ad9361_rf_phy *phy;
        uint32_t bw = o.fs > 56e6 ? 56000000u : (uint32_t)o.fs;
        printf("radio: LO %.6f GHz, %.2f MS/s, RF BW %.2f MHz, RX gain %d dB (manual), TX att %.2f dB (fixed, TX unused)\n",
               o.lo / 1e9, o.fs / 1e6, bw / 1e6, o.gain, P3_TXATT_MDB / 1000.0);
        phy = p3_radio_init((uint64_t)o.lo, (uint32_t)o.fs, bw, o.gain, P3_TXATT_MDB);
        if (!phy) return 1;
        printf("radio: PRODUCT_ID 0x%02X, BBPLL/Rx/Tx lock (0x05E 0x247 0x287) 0x%02X 0x%02X 0x%02X, TX1 att reg 0x073/0x074 0x%02X 0x%02X\n",
               p3_radio_reg(phy, 0x037), p3_radio_reg(phy, 0x05E), p3_radio_reg(phy, 0x247),
               p3_radio_reg(phy, 0x287), p3_radio_reg(phy, 0x073), p3_radio_reg(phy, 0x074));
    }
    wr32(Wr, W_CTRL, 0);
    wr32(Wr, W_CTRL, CTRL_FLUSH);  sleep_us(100);
    wr32(Wr, W_CTRL, CTRL_CLEAR);  sleep_us(10);
    wr32(Wr, W_NSAMP_LO, 0); wr32(Wr, W_NSAMP_HI, 0);
    wr32(Wr, W_PACE, 4);
    if (rec_init()) return 1;
    ctrl = CTRL_REC | CTRL_SRC | ((uint32_t)(o.shift & 7) << 8);
    wr32(Wr, W_CTRL, ctrl);
    wr32(Wr, W_CTRL, ctrl | CTRL_RUN);
    printf("live: %.0f s, shift %d, ctrl_out 0x%02X\n", o.secs, o.shift, rd32(Wr, W_CTRL_OUT));
    t0 = now_s(); c0 = rd64(W_CYC_LO); s0 = rd64(W_SAMP_LO);
    while (!stop_req && now_s() - t0 < o.secs) {
        double t = now_s();
        rec_poll();
        if (t - tlast >= 1.0) { counters(stdout, t - t0); tlast = t; }
    }
    t1 = now_s(); c1 = rd64(W_CYC_LO); s1 = rd64(W_SAMP_LO);
    {
        uint32_t left = o.chunk - (uint32_t)((rd32(Wr, W_REC_CNT)) % (uint32_t)o.chunk);
        double tp = now_s();
        if (left != (uint32_t)o.chunk) { wr32(Wr, W_PAD, left); while (now_s() - tp < 0.5) rec_poll(); }
    }
    counters(stdout, t1 - t0);
    printf("RATE node clock %.6f MHz, samples %.6f MS/s, %llu samples in %.3f s\n",
           (double)(c1 - c0) / (t1 - t0) / 1e6, (double)(s1 - s0) / (t1 - t0) / 1e6,
           (unsigned long long)(s1 - s0), t1 - t0);
    printf("LIVE_OVF %u REC_DROP %u STATUS 0x%08X windows %u records logged %llu\n", rd32(Wr, W_LIVE_OVF),
           rd32(Wr, W_REC_DROP), rd32(Wr, W_STATUS), rd32(Wr, W_N_WIN), nrec_logged);
    printf("LIVE %s\n", (rd32(Wr, W_LIVE_OVF) == 0 && rd32(Wr, W_REC_DROP) == 0) ? "CLEAN" : "NOT CLEAN");
    wr32(Wr, W_CTRL, CTRL_REC);
    if (rout) { fclose(rout); rout = NULL; }
    return 0;
}

static int cmd_rxcap(void)
{
    volatile uint32_t *adma = p3_map(P3_ADCDMA_BASE, 0x1000);
    struct p3_buf b;
    size_t n = o.chunk > 0 ? (size_t)o.chunk : 1048576, bytes = n * 8, i;
    struct ad9361_rf_phy *phy;
    uint32_t bw = o.fs > 56e6 ? 56000000u : (uint32_t)o.fs;
    double t0, ss[4] = {0};
    int id, c, pk[4] = {0};
    FILE *f;
    if (open_pl()) return 1;
    if (dmac_check(adma, "adc-dma")) return 1;
    printf("radio: LO %.6f GHz, %.2f MS/s, RX gain %d dB, TX att 89.75 dB (fixed)\n", o.lo / 1e9, o.fs / 1e6, o.gain);
    if (o.noinit) {

        printf("radio: --noinit, using the running configuration\n");
    } else {
        phy = p3_radio_init((uint64_t)o.lo, (uint32_t)o.fs, bw, o.gain, P3_TXATT_MDB);
        if (!phy) return 1;
        printf("radio: PRODUCT_ID 0x%02X\n", p3_radio_reg(phy, 0x037));
    }
    for (c = 0; c < 4; c++) wr32(Ad, 0x400 + 0x40 * c, rd32(Ad, 0x400 + 0x40 * c) | 1u);
    if (p3_buf_alloc(&b, bytes, o.buf)) return 1;
    if (b.pa + b.len > 0x80000000ull) { fprintf(stderr, "buffer above the 31-bit DMA reach\n"); return 1; }
    memset(b.va, 0xA5, bytes); p3_buf_clean(&b, 0, bytes);
    sleep_us(200000);
    dmac_reset(adma);
    id = dmac_submit(adma, 0, b.pa, (uint32_t)bytes, 0);
    t0 = now_s();
    while (id >= 0 && !dmac_done(adma, id)) {
        if (now_s() - t0 > 3.0) { fprintf(stderr, "RXCAP timeout\n"); wr32(adma, DMAC_CONTROL, 0); return 1; }
        sleep_us(1000);
    }
    p3_buf_invalidate(&b, 0, bytes);
    for (i = 0; i < n; i++)
        for (c = 0; c < 4; c++) {
            int v = ((const int16_t *)b.va)[4 * i + c], av = v < 0 ? -v : v;
            ss[c] += (double)v * v; if (av > pk[c]) pk[c] = av;
        }
    for (c = 0; c < 4; c++)
        printf("RXCAP ch%d rms %.1f peak %d (12-bit full scale 2047)\n", c, sqrt(ss[c] / n), pk[c]);
    if (o.out && (f = fopen(o.out, "wb"))) { fwrite(b.va, 8, n, f); fclose(f); printf("RXCAP wrote %zu samples to %s\n", n, o.out); }
    return 0;
}
#endif

int main(int argc, char **argv)
{
    static struct option lo[] = {
        {"once", no_argument, 0, 'o'}, {"secs", required_argument, 0, 's'},
        {"out", required_argument, 0, 'O'}, {"fnode", required_argument, 0, 'f'},
        {"buf", required_argument, 0, 'b'}, {"chunk", required_argument, 0, 'c'},
        {"hold", no_argument, 0, 'h'}, {"csv", required_argument, 0, 'C'},
        {"lo", required_argument, 0, 'L'}, {"fs", required_argument, 0, 'F'},
        {"gain", required_argument, 0, 'G'}, {"shift", required_argument, 0, 'K'},
        {"noinit", no_argument, 0, 'n'}, {"corrupt", required_argument, 0, 'X'}, {0, 0, 0, 0} };
    const char *cmd;
    int c;
    if (argc < 2) {
        fprintf(stderr, "usage: p3ctl fixup|status|radio|weights|replay|cmp|td ...\n");
        return 2;
    }
    cmd = argv[1];
    optind = 2;
    while ((c = getopt_long(argc, argv, "", lo, NULL)) != -1) {
        switch (c) {
        case 'o': o.once = 1; break;
        case 's': o.secs = atof(optarg); break;
        case 'O': o.out = optarg; break;
        case 'f': o.fnode = atof(optarg); break;
        case 'b': o.buf = optarg; break;
        case 'c': o.chunk = atoi(optarg); break;
        case 'h': o.hold = 1; break;
        case 'C': o.csv = optarg; break;
        case 'L': o.lo = atof(optarg); break;
        case 'F': o.fs = atof(optarg); break;
        case 'G': o.gain = atoi(optarg); break;
        case 'K': o.shift = atoi(optarg); break;
        case 'n': o.noinit = 1; break;
        case 'X': corrupt_spec = optarg; break;
        default: return 2;
        }
    }
    signal(SIGINT, on_sig); signal(SIGTERM, on_sig);
    if (!strcmp(cmd, "fixup")) return p3_ps_fixup(1);
    if (!strcmp(cmd, "status")) return cmd_status();
    if (!strcmp(cmd, "radio")) {
        volatile uint32_t *crl = p3_map(PS_CRL_APB, 0x1000);
        if (!(rd32(crl, CRL_PL0_REF) & (1u << 24))) { fprintf(stderr, "run 'p3ctl fixup' first\n"); return 1; }
        return p3_radio_probe(o.hold) == 0x0A ? 0 : 1;
    }
    if (!strcmp(cmd, "weights") && optind < argc) return cmd_weights(argv[optind]);
    if (!strcmp(cmd, "tplload") && optind < argc) return cmd_tplload(argv[optind]);
    if (!strcmp(cmd, "tplcheck") && optind < argc) return cmd_tplcheck(argv[optind]);
    if (!strcmp(cmd, "replay") && optind < argc) return cmd_replay(argv[optind]);
#ifdef P3_LIVE
    if (!strcmp(cmd, "live")) return cmd_live();
    if (!strcmp(cmd, "rxcap")) return cmd_rxcap();
#endif
    if (!strcmp(cmd, "cmp") && optind + 1 < argc) {
        struct p3_rec *g, *d;
        long ng = p3_load_records(argv[optind], &g), nd = p3_load_records(argv[optind + 1], &d);
        if (ng < 0 || nd < 0) return 1;
        return p3_cmp(g, ng, d, nd, 10);
    }
    if (!strcmp(cmd, "td") && optind < argc) {
        struct p3_rec *r;
        FILE *cf = o.csv ? fopen(o.csv, "w") : NULL;
        long n = p3_load_records(argv[optind], &r);
        int rc;
        if (n < 0) return 1;
        rc = p3_td(r, n, o.fnode, cf);
        if (cf) fclose(cf);
        return rc;
    }
    fprintf(stderr, "unknown command or missing argument: %s\n", cmd);
    return 2;
}
