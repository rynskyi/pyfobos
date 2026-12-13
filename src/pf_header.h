// Counter header of the extended firmware (PfFirmware.sample_counter). Pure:
// no I/O, no globals.
//
// The firmware starts packs only on a grid of pack-sized slots that runs with
// the ADC clock. A slot whose pack could not be sent is skipped, so the slot
// number of a pack is the exact position of its first sample:
// slot * pack_samples. The firmware stops the ADC clock between streams: the
// slot number never goes back, but it measures time only inside one stream.
//
// The header is 72 bits in the two top bits of words 2..37 of every pack, low
// bits first (words 0 and 1 keep the vendor's flags):
//   byte 0     0xC1
//   bytes 1-5  slot, little endian
//   byte 6     retunes completed before the pack started, modulo 256
//   byte 7     bit 0: a retune was under way while the pack was filled;
//              bits 1-7: firmware counter faults since stream start
//   byte 8     CRC-8 (polynomial 0x07) of bytes 0-7
#ifndef PF_HEADER_H
#define PF_HEADER_H

#include <stdint.h>

typedef struct {
    int64_t slot;
    int tune;      // 0..255
    int retuning;  // 0 or 1
    int faults;    // 0 in a healthy stream
} PfPackHeader;

// 1 if `pack` carries a valid header.
int pf_header_decode(const uint16_t *pack, PfPackHeader *out);

typedef struct {
    int64_t first_slot;  // lowest slot in the transfer
    int64_t end_slot;    // one past the highest
    int contiguous;      // the packs cover first_slot..end_slot-1, each once
    int first_tune;      // retune count of the first and of the last pack,
    int last_tune;       //   in slot order
    int retuning;        // some pack is marked, or the retune count changes inside
    int faults;          // highest fault count seen
} PfTransferHeader;

// Read the headers of a transfer of `packs` packs. Returns 0 if any of them
// is invalid. When the packs are contiguous, `order[i]` is the arrival
// position of the pack that belongs at position i (the two packs of a pair
// may arrive swapped).
int pf_header_transfer(const uint16_t *raw, int packs, int pack_samples, int *order,
                       PfTransferHeader *out);

#endif
