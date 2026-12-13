// Raw USB transfer -> complex float samples. Pure: no I/O, no globals.
#ifndef PF_CONVERT_H
#define PF_CONVERT_H

#include <stddef.h>
#include <stdint.h>

typedef struct {
    int pack_samples;  // complex samples per pack
    int dc_filter;     // track and remove the ADC offset
    int iq_balance;    // equalise the Q amplitude to I
    float balance_alpha;  // per-transfer smoothing of the amplitude estimate, 0..1

    float dc_i, dc_q;    // current offset estimate, ADC codes
    float dev_i, dev_q;  // smoothed mean |sample| of each rail
    int primed;          // dev_* hold a measurement
} PfConverter;

void pf_converter_init(PfConverter *c, int pack_samples, int dc_filter, int iq_balance,
                       float balance_alpha);

// Convert one transfer of `samples` complex samples (a whole number of pack
// pairs; `raw` holds 2 * samples words) into `out` (2 * samples floats, I/Q
// interleaved, full scale = +-1). `order[i]` is the arrival position of the
// pack that belongs at position i; NULL takes the order from the transfer's
// PF_WORD_FLAG_ORDER. Returns the transfer's flag bits (PF_WORD_FLAG_*).
unsigned pf_convert(PfConverter *c, const uint16_t *raw, size_t samples, const int *order,
                    float *out);

#endif
