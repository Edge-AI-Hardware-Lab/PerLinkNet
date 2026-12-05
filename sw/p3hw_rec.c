/* p3hw_rec.c -- Record parsing and comparison against reference records.
 * PerLinkNet: Real-Time Classification of Concurrent Drone Links With a Replicated Classifier Array.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "p3hw.h"

long p3_load_records(const char *fn, struct p3_rec **out)
{
    FILE *f = fopen(fn, "rb");
    long n = 0, cap = 4096;
    struct p3_rec *r;
    char line[256];
    unsigned char head[4];
    int text;
    if (!f) { perror(fn); return -1; }
    if (fread(head, 1, 4, f) != 4) { fclose(f); *out = NULL; return 0; }
    text = 1;

    { int i; for (i = 0; i < 4; i++) if (!head[i] || !strchr("0123456789abcdefABCDEF", head[i])) text = 0; }
    rewind(f);
    r = malloc(cap * sizeof *r);
    if (text) {
        while (fgets(line, sizeof line, f)) {
            unsigned long long a, b, c, d;
            if (sscanf(line, "%llx %llx %llx %llx", &a, &b, &c, &d) != 4) continue;
            if (n == cap) r = realloc(r, (cap *= 2) * sizeof *r);
            r[n].cyc = a; r[n].w1 = b; r[n].plo = c; r[n].phi = d; n++;
        }
    } else {
        for (;;) {
            if (n == cap) r = realloc(r, (cap *= 2) * sizeof *r);
            if (fread(&r[n], sizeof *r, 1, f) != 1) break;
            n++;
        }
    }
    fclose(f);
    *out = r;
    return n;
}

static int slot_of(const struct p3_rec *x)
{
    unsigned t = REC_TYPE(x);
    if (t == T_RES) return 8 + (int)(REC_SUB(x) & 63);
    if (t == T_TPL) return 72 + (int)(REC_SUB(x) & 63);

    if (t >= 1 && t <= 5) return (int)t;
    return -1;
}

int p3_cmp(const struct p3_rec *g, long ng, const struct p3_rec *d, long nd, int verbose)
{
    enum { NS = 136 };
    long gi[NS], gcnt[NS], dcnt[NS], ok = 0, bad = 0, npad = 0, i, j, okt[8] = {0}, gt[8] = {0};
    int s;
    memset(gcnt, 0, sizeof gcnt); memset(dcnt, 0, sizeof dcnt);
    for (i = 0; i < ng; i++) if ((s = slot_of(&g[i])) >= 0) gcnt[s]++;
    for (i = 0; i < nd; i++) {
        if (REC_TYPE(&d[i]) == T_PAD) { npad++; continue; }
        if ((s = slot_of(&d[i])) >= 0) dcnt[s]++;
        else { if (bad++ < verbose) printf("  record %ld has unknown type 0x%02X\n", i, REC_TYPE(&d[i])); }
    }

    for (s = 0; s < NS; s++) gi[s] = 0;
    for (i = 0; i < nd; i++) {
        const struct p3_rec *x = &d[i];
        if (REC_TYPE(x) == T_PAD || (s = slot_of(x)) < 0) continue;
        for (j = gi[s]; j < ng && slot_of(&g[j]) != s; j++) ;
        gi[s] = j;
        if (j >= ng) {
            if (bad++ < verbose) printf("  extra record type %u sub %u cyc %llu (golden has no more)\n",
                                        REC_TYPE(x), REC_SUB(x), (unsigned long long)x->cyc);
            continue;
        }
        if (memcmp(x, &g[j], sizeof *x)) {
            if (bad++ < verbose)
                printf("  differs: type %u sub %u\n    got  %016llx %016llx %016llx %016llx\n"
                       "    want %016llx %016llx %016llx %016llx\n", REC_TYPE(x), REC_SUB(x),
                       (unsigned long long)x->cyc, (unsigned long long)x->w1,
                       (unsigned long long)x->plo, (unsigned long long)x->phi,
                       (unsigned long long)g[j].cyc, (unsigned long long)g[j].w1,
                       (unsigned long long)g[j].plo, (unsigned long long)g[j].phi);
        } else { ok++; if (REC_TYPE(x) < 8) okt[REC_TYPE(x)]++; }
        gi[s] = j + 1;
    }
    for (s = 0; s < NS; s++)
        if (gcnt[s] != dcnt[s]) {
            if (bad++ < verbose) printf("  count differs in slot %d: golden %ld, board %ld\n", s, gcnt[s], dcnt[s]);
        }
    printf("cmp: golden %ld records, board %ld records (%ld PAD), %ld identical, %ld problems\n",
           ng, nd, npad, ok, bad);
    for (i = 0; i < ng; i++) if (REC_TYPE(&g[i]) < 8) gt[REC_TYPE(&g[i])]++;
    printf("cmp per type (identical/golden): DESC %ld/%ld ROUTE %ld/%ld SWP %ld/%ld WIN %ld/%ld RES %ld/%ld TPL %ld/%ld\n",
           okt[1], gt[1], okt[2], gt[2], okt[3], gt[3], okt[5], gt[5], okt[4], gt[4], okt[6], gt[6]);
    printf("BITEXACT %s\n", (bad == 0 && ok > 0) ? "PASS" : "FAIL");
    return (bad == 0 && ok > 0) ? 0 : 1;
}

int p3_td(const struct p3_rec *r, long n, double fnode, FILE *csv)
{
    long i, j, ndesc = 0, nmatch = 0, nnone = 0, hist[16];
    long tmin = -1, tmax = -1;
    double sum = 0;
    memset(hist, 0, sizeof hist);
    if (csv) fprintf(csv, "desc_cyc,desc_samp,trk,lo,hi,new,close,hop,outcome,t_entry_clk\n");
    for (i = 0; i < n; i++) {
        const struct p3_rec *d = &r[i];
        uint64_t ds = d->plo;
        unsigned trk, lo, hi, isnew, iscl, ishop;
        long t = -1; const char *what = "none";
        if (REC_TYPE(d) != T_DESC) continue;
        trk = (ds >> 56) & 31; lo = (ds >> 49) & 127; hi = (ds >> 42) & 127;
        isnew = (ds >> 63) & 1; iscl = (ds >> 62) & 1; ishop = (ds >> 61) & 1;
        if (iscl) continue;
        ndesc++;
        for (j = i + 1; j < n && j < i + 4096; j++) {
            const struct p3_rec *e = &r[j];
            if (e->cyc > d->cyc + 64) break;
            if (REC_TYPE(e) == T_ROUTE) {
                uint64_t p = e->plo;
                if ((p & 1) && ((p >> 1) & 31) == trk && ((p >> 6) & 127) == lo && ((p >> 13) & 127) == hi) {
                    t = (long)(e->cyc - d->cyc); what = "route"; break;
                }
            } else if (REC_TYPE(e) == T_SWP) {
                uint64_t p = e->plo;
                if ((p & 1) && ((p >> 1) & 31) == trk) { t = (long)(e->cyc - d->cyc); what = "sweeper"; break; }
            }
        }
        if (t >= 0) {
            nmatch++; sum += t;
            if (tmin < 0 || t < tmin) tmin = t;
            if (t > tmax) tmax = t;
            hist[t < 15 ? t : 15]++;
        } else nnone++;
        if (csv) fprintf(csv, "%llu,%llu,%u,%u,%u,%u,%u,%u,%s,%ld\n", (unsigned long long)d->cyc,
                         (unsigned long long)REC_SAMP(d), trk, lo, hi, isnew, iscl, ishop, what, t);
    }
    printf("T_d probe: %ld descriptors (not close), %ld changed a routing entry, %ld changed none\n",
           ndesc, nmatch, nnone);
    if (nmatch) {
        printf("  descriptor out -> routing entry holds it: min %ld max %ld mean %.3f node clocks\n",
               tmin, tmax, sum / nmatch);
        printf("  entry live for routing (accept vector registered) = that + 1 clock\n");
        if (fnode > 0)
            printf("  at %.6f MHz: entry %.2f..%.2f ns, live %.2f..%.2f ns\n", fnode / 1e6,
                   tmin * 1e9 / fnode, tmax * 1e9 / fnode, (tmin + 1) * 1e9 / fnode, (tmax + 1) * 1e9 / fnode);
        printf("  histogram (clocks: count):");
        for (i = 0; i < 16; i++) if (hist[i]) printf(" %ld%s:%ld", i, i == 15 ? "+" : "", hist[i]);
        printf("\n");
    }
    return nmatch ? 0 : 1;
}
