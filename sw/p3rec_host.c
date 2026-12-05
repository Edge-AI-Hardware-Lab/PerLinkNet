/* p3rec_host.c -- Host build of the record comparison.
 * PerLinkNet: Real-Time Classification of Concurrent Drone Links With a Replicated Classifier Array.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "p3hw.h"

int main(int argc, char **argv)
{
    struct p3_rec *a, *b;
    long na, nb;
    if (argc >= 4 && !strcmp(argv[1], "cmp")) {
        na = p3_load_records(argv[2], &a); nb = p3_load_records(argv[3], &b);
        if (na < 0 || nb < 0) return 1;
        return p3_cmp(a, na, b, nb, 10);
    }
    if (argc >= 3 && !strcmp(argv[1], "td")) {
        na = p3_load_records(argv[2], &a);
        if (na < 0) return 1;
        return p3_td(a, na, argc > 3 ? atof(argv[3]) : 0.0, NULL);
    }
    fprintf(stderr, "usage: p3rec_host cmp GOLDEN RECS | td RECS [FNODE_HZ]\n");
    return 2;
}
