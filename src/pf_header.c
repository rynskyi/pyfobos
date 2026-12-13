#include "pf_header.h"

#include <stddef.h>

#define HEADER_MAGIC 0xC1
#define HEADER_BYTES 9
#define HEADER_FIRST_WORD 2

static unsigned crc8(const uint8_t *bytes, int count) {
    unsigned crc = 0;
    for (int i = 0; i < count; i++) {
        crc ^= bytes[i];
        for (int bit = 0; bit < 8; bit++) crc = (crc & 0x80) ? ((crc << 1) ^ 0x07) & 0xFF : crc << 1;
    }
    return crc;
}

int pf_header_decode(const uint16_t *pack, PfPackHeader *out) {
    uint8_t h[HEADER_BYTES] = {0};
    for (int i = 0; i < HEADER_BYTES * 4; i++)
        h[i >> 2] |= (uint8_t)((pack[HEADER_FIRST_WORD + i] >> 14) << ((i & 3) * 2));
    if (h[0] != HEADER_MAGIC || crc8(h, HEADER_BYTES - 1) != h[HEADER_BYTES - 1]) return 0;

    out->slot = 0;
    for (int i = 0; i < 5; i++) out->slot |= (int64_t)h[1 + i] << (8 * i);
    out->tune = h[6];
    out->retuning = h[7] & 1;
    out->faults = h[7] >> 1;
    return 1;
}

int pf_header_transfer(const uint16_t *raw, int packs, int pack_samples, int *order,
                       PfTransferHeader *out) {
    PfPackHeader first, last;
    out->retuning = 0;
    out->faults = 0;
    for (int p = 0; p < packs; p++) {
        PfPackHeader h;
        if (!pf_header_decode(raw + (size_t)p * 2 * pack_samples, &h)) return 0;
        if (p == 0 || h.slot < first.slot) first = h;
        if (p == 0 || h.slot > last.slot) last = h;
        out->retuning |= h.retuning;
        if (h.faults > out->faults) out->faults = h.faults;
    }
    out->first_slot = first.slot;
    out->end_slot = last.slot + 1;
    out->first_tune = first.tune;
    out->last_tune = last.tune;
    out->retuning |= first.tune != last.tune;
    out->contiguous = out->end_slot - out->first_slot == packs;
    if (!out->contiguous) return 1;

    // The span has the right length; it is a permutation unless a slot repeats.
    for (int i = 0; i < packs; i++) order[i] = -1;
    for (int p = 0; p < packs; p++) {
        PfPackHeader h;
        pf_header_decode(raw + (size_t)p * 2 * pack_samples, &h);
        const int position = (int)(h.slot - first.slot);
        if (order[position] >= 0) {
            out->contiguous = 0;
            return 1;
        }
        order[position] = p;
    }
    return 1;
}
