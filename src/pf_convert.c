#include "pf_convert.h"

#include <math.h>

#include "pf_protocol.h"

// The offset is re-estimated once per chunk instead of once per sample: the
// loops stay branch-free and vectorisable, and with this chunk the estimate
// moves by a negligible step. The pair gives the same ~2500-sample time
// constant as a per-sample filter with k = 0.0004.
#define DC_CHUNK 256
#define DC_ALPHA 0.0974f  // 1 - (1 - 0.0004)^256

#define SCALE (1.0f / PF_ADC_MIDSCALE)
#define BALANCE_PROBE 1024  // samples per transfer used for the amplitude estimate
#define BALANCE_MIN 0.625f
#define BALANCE_MAX 1.6f

void pf_converter_init(PfConverter *c, int pack_samples, int dc_filter, int iq_balance,
                       float balance_alpha) {
    c->pack_samples = pack_samples;
    c->dc_filter = dc_filter;
    c->iq_balance = iq_balance;
    c->balance_alpha = balance_alpha;
    c->dc_i = PF_ADC_MIDSCALE;
    c->dc_q = PF_ADC_MIDSCALE;
    c->dev_i = 0.0f;
    c->dev_q = 0.0f;
    c->primed = 0;
}

// One pack. `i_word` is the position (0 or 1) of the I word within a sample.
static void convert_pack(PfConverter *c, const uint16_t *src, float *dst, int i_word,
                         float scale_q) {
    const int q_word = i_word ^ 1;
    for (int base = 0; base < c->pack_samples; base += DC_CHUNK) {
        const uint16_t *s = src + 2 * base;
        float *d = dst + 2 * base;

        if (c->dc_filter) {
            uint32_t sum_i = 0, sum_q = 0;
            for (int n = 0; n < DC_CHUNK; n++) {
                sum_i += s[2 * n + i_word] & PF_WORD_DATA_MASK;
                sum_q += s[2 * n + q_word] & PF_WORD_DATA_MASK;
            }
            c->dc_i += DC_ALPHA * ((float)sum_i / DC_CHUNK - c->dc_i);
            c->dc_q += DC_ALPHA * ((float)sum_q / DC_CHUNK - c->dc_q);
        }

        const float dc_i = c->dc_i, dc_q = c->dc_q;
        for (int n = 0; n < DC_CHUNK; n++) {
            d[2 * n] = ((float)(s[2 * n + i_word] & PF_WORD_DATA_MASK) - dc_i) * SCALE;
            d[2 * n + 1] = ((float)(s[2 * n + q_word] & PF_WORD_DATA_MASK) - dc_q) * scale_q;
        }
    }
}

unsigned pf_convert(PfConverter *c, const uint16_t *raw, size_t samples, const int *order,
                    float *out) {
    const unsigned flags = raw[0] & raw[1] & (PF_WORD_FLAG_IQ | PF_WORD_FLAG_ORDER);
    const int i_word = (flags & PF_WORD_FLAG_IQ) ? 0 : 1;
    const int second_first = (flags & PF_WORD_FLAG_ORDER) != 0;

    float scale_q = SCALE;
    if (c->iq_balance && c->primed && c->dev_q > 0.0f) {
        const float ratio = c->dev_i / c->dev_q;
        if (ratio > BALANCE_MIN && ratio < BALANCE_MAX) scale_q = SCALE * ratio;
    }

    const size_t pack_words = (size_t)2 * c->pack_samples;
    const size_t packs = samples / c->pack_samples;
    for (size_t p = 0; p < packs; p++) {
        // Packs travel in pairs; the flag says the pair arrived second-first.
        const size_t from = order ? (size_t)order[p] : second_first ? (p ^ 1) : p;
        convert_pack(c, raw + from * pack_words, out + p * pack_words, i_word, scale_q);
    }

    if (c->iq_balance) {
        // Amplitude of each rail, measured before the Q correction.
        float sum_i = 0.0f, sum_q = 0.0f;
        for (int n = 0; n < BALANCE_PROBE; n++) {
            sum_i += fabsf(out[2 * n]);
            sum_q += fabsf(out[2 * n + 1]);
        }
        sum_q *= SCALE / scale_q;
        if (!c->primed) {
            c->dev_i = sum_i;
            c->dev_q = sum_q;
            c->primed = 1;
        } else {
            c->dev_i += c->balance_alpha * (sum_i - c->dev_i);
            c->dev_q += c->balance_alpha * (sum_q - c->dev_q);
        }
    }
    return flags;
}
