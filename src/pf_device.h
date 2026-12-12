// One Fobos SDR on libusb: controls that report the real outcome, and an RX
// stream that accounts for every USB transfer.
#ifndef PF_DEVICE_H
#define PF_DEVICE_H

#include <stdint.h>

#define PF_STRING_LEN 64
#define PF_MAX_DEVICES 16

enum {
    PF_OK = 0,
    PF_ERR_NOT_FOUND = -1,  // no such device
    PF_ERR_ACCESS = -2,     // present but cannot be opened (permissions, busy)
    PF_ERR_FIRMWARE = -3,   // present but runs the stock firmware
    PF_ERR_IO = -4,         // a USB request failed
    PF_ERR_TIMEOUT = -5,    // the device did not answer in time
    PF_ERR_GONE = -6,       // the device disappeared
    PF_ERR_STATE = -7,      // call not valid in the current state
    PF_ERR_PARAM = -8,      // argument out of range
    PF_ERR_NO_MEM = -9,
};

const char *pf_error_text(int err);

typedef struct PfDevice PfDevice;

typedef struct {
    char hw_revision[PF_STRING_LEN];  // "4.0.0"
    char fw_version[PF_STRING_LEN];
    char fw_build[PF_STRING_LEN];
    char manufacturer[PF_STRING_LEN];
    char product[PF_STRING_LEN];
    char serial[PF_STRING_LEN];
} PfInfo;

typedef struct {
    int block_samples;   // complex samples per block, a multiple of PF_BLOCK_UNIT
    int num_transfers;   // USB transfers kept in flight
    int queue_blocks;    // blocks buffered between the USB thread and the reader
    int dc_filter;
    int iq_balance;
} PfStreamConfig;

typedef struct {
    int64_t index;    // position of the block's first sample since stream start
    int64_t time_ns;  // CLOCK_MONOTONIC when its USB transfer completed
    unsigned flags;   // raw flag bits of the transfer (PF_WORD_FLAG_*)
} PfBlockInfo;

typedef struct {
    int64_t blocks;          // blocks the device sent (received or not)
    int64_t dropped_blocks;  // received but discarded: the reader was behind
    int64_t bad_transfers;   // short or failed transfers; their samples are lost
} PfStreamStats;

// Serials of connected devices running the agile firmware. Returns the count
// (at most `max`) or a negative error. `stock`, if not NULL, receives the
// number of devices seen with the stock firmware.
int pf_list(char serials[][PF_STRING_LEN], int max, int *stock);

// Open by serial; NULL or "" opens the first device.
int pf_open(PfDevice **out, const char *serial);
void pf_close(PfDevice *dev);
// Reboot the device and release the handle; `dev` is invalid afterwards.
void pf_reset(PfDevice *dev);

const PfInfo *pf_info(const PfDevice *dev);

int pf_set_frequency(PfDevice *dev, double freq);
int pf_set_sample_rate(PfDevice *dev, double rate);  // not while streaming
int pf_set_bandwidth(PfDevice *dev, double bandwidth);
int pf_set_auto_bandwidth(PfDevice *dev, double ratio);  // 0..1 of the sample rate
int pf_set_lna(PfDevice *dev, int code);                 // 0..3
int pf_set_vga(PfDevice *dev, int code);                 // 0..31

int pf_stream_start(PfDevice *dev, const PfStreamConfig *config);
int pf_stream_stop(PfDevice *dev);
int pf_stream_active(const PfDevice *dev);

// Copy the next block into `out` (2 * block_samples floats). Waits up to
// `timeout_ms`; PF_ERR_TIMEOUT if nothing arrived, PF_ERR_GONE if the stream died.
int pf_stream_read(PfDevice *dev, float *out, PfBlockInfo *info, int timeout_ms);

// Index of the first sample of the next block the device will send.
int64_t pf_stream_next_index(const PfDevice *dev);
void pf_stream_stats(PfDevice *dev, PfStreamStats *stats);

#endif
