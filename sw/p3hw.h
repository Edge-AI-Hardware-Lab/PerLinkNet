/* p3hw.h -- Register map and record format shared by the board programs.
 * PerLinkNet: Real-Time Classification of Concurrent Drone Links With a Replicated Classifier Array.
 */

#ifndef P3HW_H
#define P3HW_H
#include <stdint.h>
#include <stddef.h>
#include <stdio.h>

#define P3_AD9361_BASE  0x99020000u
#define P3_ADCDMA_BASE  0x9C400000u
#define P3_DACDMA_BASE  0x9C420000u
#define P3_WRAP_BASE    0x9C440000u
#define P3_REPDMA_BASE  0x9C460000u
#define P3_RECDMA_BASE  0x9C470000u

#define PS_CRL_APB       0xFF5E0000u
#define CRL_SPI0_REF     0x07C
#define CRL_PL0_REF      0x0C0
#define CRL_PL1_REF      0x0C4
#define CRL_PL2_REF      0x0C8
#define CRL_RST_LPD_IOU2 0x238
#define CRL_RST_LPD_TOP  0x23C
#define PS_CRF_APB       0xFD1A0000u
#define CRF_RST_FPD_TOP  0x100
#define PS_GPIO_BASE     0xFF0A0000u
#define PS_SPI0_BASE     0xFF040000u

#define W_ID        0x000
#define W_CTRL      0x004
#define W_STATUS    0x008
#define W_CFG       0x00C
#define W_CYC_LO    0x010
#define W_CYC_HI    0x014
#define W_SAMP_LO   0x018
#define W_SAMP_HI   0x01C
#define W_TCYC_LO   0x020
#define W_TCYC_HI   0x024
#define W_NSAMP_LO  0x028
#define W_NSAMP_HI  0x02C
#define W_PACE      0x030
#define W_STARVE    0x034
#define W_LIVE_OVF  0x038
#define W_REC_CNT   0x03C
#define W_REC_DROP  0x040
#define W_N_DESC    0x044
#define W_N_ROUTE   0x048
#define W_N_SWP     0x04C
#define W_N_RES     0x050
#define W_N_WIN     0x054
#define W_PAD       0x058
#define W_REP_LEVEL 0x05C
#define W_WADDR     0x060
#define W_WD0       0x064
#define W_WD1       0x068
#define W_WD2       0x06C
#define W_WCMD      0x070
#define W_EXP_SEL   0x074
#define W_EXP_VAL   0x078
#define W_CTRL_OUT  0x07C
#define W_WIN_TOTAL 0x080
#define W_WIN_GAP   0x084
#define W_N_BIND    0x088
#define W_N_HOP     0x08C
#define W_N_OVFL    0x090
#define W_RING_N    0x094
#define W_DBUF_OVF  0x098
#define W_SCRATCH   0x09C
#define W_DBUF_OVF_HI 0x0A0

#define T_ADDR      0x0C0
#define T_D0        0x0C4
#define T_D1        0x0C8
#define T_D2GO      0x0CC
#define T_WCNT      0x0D0
#define T_LEN01     0x0D4
#define T_LEN23     0x0D8
#define T_BND       0x0DC
#define T_CMD       0x0E0
#define T_RBCMD     0x0E4
#define T_RB0       0x0E8
#define T_RB1       0x0EC
#define T_RB2       0x0F0
#define T_INFO      0x0F4
#define T_NTPL      0x0F8
#define W_ROW(i)    (0x100 + 4 * (i))
#define W_NWIN(i)   (0x200 + 4 * (i))
#define P3HW_ID     0x50334857u

#define CTRL_SRC   1u
#define CTRL_RUN   2u
#define CTRL_CLEAR 4u
#define CTRL_FLUSH 8u
#define CTRL_REC   16u

struct p3_rec { uint64_t cyc, w1, plo, phi; };
#define REC_TYPE(r) ((unsigned)((r)->w1 >> 56))
#define REC_SUB(r)  ((unsigned)(((r)->w1 >> 48) & 0xFF))
#define REC_SAMP(r) ((r)->w1 & 0xFFFFFFFFFFFFull)
enum { T_DESC = 1, T_ROUTE = 2, T_SWP = 3, T_RES = 4, T_WIN = 5, T_TPL = 6, T_PAD = 0xFF };

#define DMAC_VERSION      0x000
#define DMAC_ID           0x00C
#define DMAC_IRQ_PENDING  0x084
#define DMAC_CONTROL      0x400
#define DMAC_TRANSFER_ID  0x404
#define DMAC_SUBMIT       0x408
#define DMAC_FLAGS        0x40C
#define DMAC_DEST_ADDR    0x410
#define DMAC_SRC_ADDR     0x414
#define DMAC_X_LEN        0x418
#define DMAC_Y_LEN        0x41C
#define DMAC_DONE         0x428

volatile uint32_t *p3_map(uint32_t phys, size_t len);
static inline uint32_t rd32(volatile uint32_t *b, uint32_t off) { return b[off >> 2]; }
static inline void wr32(volatile uint32_t *b, uint32_t off, uint32_t v) { b[off >> 2] = v; }
int  pl_loaded(void);
int  p3_ps_fixup(int verbose);
int  p3_radio_probe(int hold_reset);

struct p3_buf { void *va; uint64_t pa; size_t len; int uncached; int fd; };
int  p3_buf_alloc(struct p3_buf *b, size_t len, const char *how);
void p3_buf_clean(struct p3_buf *b, size_t off, size_t len);
void p3_buf_invalidate(struct p3_buf *b, size_t off, size_t len);

int  dmac_check(volatile uint32_t *d, const char *name);
void dmac_reset(volatile uint32_t *d);
int  dmac_submit(volatile uint32_t *d, uint64_t src, uint64_t dst, uint32_t len, int cyclic);
int  dmac_done(volatile uint32_t *d, int id);

double now_s(void);
void sleep_us(unsigned us);

long p3_load_records(const char *fn, struct p3_rec **out);
int  p3_cmp(const struct p3_rec *g, long ng, const struct p3_rec *d, long nd, int verbose);
int  p3_td(const struct p3_rec *r, long n, double fnode, FILE *csv);
#endif
