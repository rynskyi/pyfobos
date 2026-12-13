#include "pf_device.h"

#include <libusb.h>
#include <pthread.h>
#include <stdatomic.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "pf_convert.h"
#include "pf_header.h"
#include "pf_protocol.h"

#define CONTROL_TIMEOUT_MS 300
#define EVENT_POLL_MS 100
#define BALANCE_SECONDS 0.5  // time constant of the I/Q amplitude estimate

#define REQ_OUT (LIBUSB_REQUEST_TYPE_VENDOR | LIBUSB_ENDPOINT_OUT)
#define REQ_IN (LIBUSB_REQUEST_TYPE_VENDOR | LIBUSB_ENDPOINT_IN)

struct PfDevice {
    libusb_context *usb;
    libusb_device_handle *handle;
    PfInfo info;
    const PfFirmware *firmware;
    double sample_rate;

    // Serialises control requests and stream start/stop.
    pthread_mutex_t control_mutex;
    int64_t tuned_ns;  // when the last frequency command returned; 0 = never

    // ----- stream -----
    int streaming;
    int block_samples;
    size_t transfer_bytes;
    int num_transfers;
    struct libusb_transfer **transfers;
    pthread_t thread;
    atomic_int stopping;  // stop requested: transfers are no longer resubmitted
    atomic_int active;    // transfers currently submitted
    atomic_int gone;      // the stream died on its own
    int error_streak;     // consecutive failed transfers (callback only)
    PfConverter converter;
    atomic_llong produced;    // transfers completed, good or not
    atomic_llong next_index;  // sample index right after the last transfer

    // Sample counter of the device (callback only).
    int *pack_order;     // scratch: arrival position of each pack of a block
    int counter_synced;  // the two values below are set
    int64_t slot_origin; // device slot that holds sample index 0
    int64_t tune;        // retunes completed, since stream start
    int last_tune;       // device retune count (modulo 256) at the last pack seen

    // Ring of converted blocks. One writer (USB callback), one reader.
    pthread_mutex_t ring_mutex;
    pthread_cond_t ring_ready;
    float *ring;
    PfBlockInfo *ring_info;
    int ring_capacity;
    int ring_head;
    int ring_count;
    int64_t dropped_blocks;
    int64_t bad_transfers;
    int64_t broken_blocks;
    int64_t counter_faults;
};

const char *pf_error_text(int err) {
    switch (err) {
        case PF_OK:
            return "ok";
        case PF_ERR_NOT_FOUND:
            return "device not found";
        case PF_ERR_ACCESS:
            return "device cannot be opened (permissions or busy)";
        case PF_ERR_FIRMWARE:
            return "device runs the stock firmware; the agile firmware is required";
        case PF_ERR_IO:
            return "USB request failed";
        case PF_ERR_TIMEOUT:
            return "timed out";
        case PF_ERR_GONE:
            return "device is gone";
        case PF_ERR_STATE:
            return "not valid in the current state";
        case PF_ERR_PARAM:
            return "argument out of range";
        case PF_ERR_NO_MEM:
            return "out of memory";
        case PF_ERR_UNSUPPORTED:
            return "hardware or firmware not known to this library";
        default:
            return "unknown error";
    }
}

static int from_libusb(int rc) {
    switch (rc) {
        case LIBUSB_ERROR_TIMEOUT:
            return PF_ERR_TIMEOUT;
        case LIBUSB_ERROR_NO_DEVICE:
            return PF_ERR_GONE;
        case LIBUSB_ERROR_ACCESS:
        case LIBUSB_ERROR_BUSY:
            return PF_ERR_ACCESS;
        case LIBUSB_ERROR_NO_MEM:
            return PF_ERR_NO_MEM;
        default:
            return PF_ERR_IO;
    }
}

static int64_t monotonic_ns(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (int64_t)ts.tv_sec * 1000000000 + ts.tv_nsec;
}

// ----------------------------------------------------------------------------
// Enumeration
// ----------------------------------------------------------------------------

static int is_fobos(const struct libusb_device_descriptor *dd) {
    return dd->idVendor == PF_USB_VENDOR && dd->idProduct == PF_USB_PRODUCT;
}

static void read_string(libusb_device_handle *h, uint8_t index, char *out) {
    out[0] = '\0';
    if (index != 0)
        libusb_get_string_descriptor_ascii(h, index, (unsigned char *)out, PF_STRING_LEN);
}

int pf_list(char serials[][PF_STRING_LEN], int max, int *stock) {
    libusb_context *usb;
    if (libusb_init(&usb) != 0) return PF_ERR_IO;

    libusb_device **list;
    ssize_t n = libusb_get_device_list(usb, &list);
    int count = 0, stock_count = 0;
    for (ssize_t i = 0; i < n; i++) {
        struct libusb_device_descriptor dd;
        if (libusb_get_device_descriptor(list[i], &dd) != 0 || !is_fobos(&dd)) continue;
        if (dd.bcdDevice != PF_USB_BCD_AGILE) {
            stock_count++;
            continue;
        }
        if (count >= max) continue;
        serials[count][0] = '\0';
        libusb_device_handle *h;
        if (libusb_open(list[i], &h) == 0) {
            read_string(h, dd.iSerialNumber, serials[count]);
            libusb_close(h);
        }
        count++;
    }
    if (n >= 0) libusb_free_device_list(list, 1);
    libusb_exit(usb);
    if (stock) *stock = stock_count;
    return count;
}

// ----------------------------------------------------------------------------
// Control requests
// ----------------------------------------------------------------------------

// Every control request starts here. It holds the request back while the
// firmware needs to be left alone after a frequency change
// (PfFirmware.tune_settle).
static void begin_control(PfDevice *dev) {
    pthread_mutex_lock(&dev->control_mutex);
    if (dev->tuned_ns == 0) return;
    const int64_t settle_ns = (int64_t)(dev->firmware->tune_settle * 1e9);
    const int64_t wait_ns = dev->tuned_ns + settle_ns - monotonic_ns();
    if (wait_ns > 0) {
        const struct timespec pause = {0, (long)wait_ns};
        nanosleep(&pause, NULL);
    }
}

// Command with a 16-bit argument in wIndex.
static int command(PfDevice *dev, uint16_t cmd, uint16_t arg) {
    begin_control(dev);
    int rc = libusb_control_transfer(dev->handle, REQ_OUT, PF_REQ_COMMAND, cmd, arg, NULL, 0,
                                     CONTROL_TIMEOUT_MS);
    pthread_mutex_unlock(&dev->control_mutex);
    return rc < 0 ? from_libusb(rc) : PF_OK;
}

// Command with a 64-bit little-endian payload.
static int command_u64(PfDevice *dev, uint16_t cmd, uint64_t value) {
    unsigned char payload[8];
    for (int i = 0; i < 8; i++) payload[i] = (unsigned char)(value >> (8 * i));
    begin_control(dev);
    int rc = libusb_control_transfer(dev->handle, REQ_OUT, PF_REQ_COMMAND, cmd, 0, payload,
                                     sizeof(payload), CONTROL_TIMEOUT_MS);
    if (cmd == PF_CMD_SET_FREQUENCY) dev->tuned_ns = monotonic_ns();
    pthread_mutex_unlock(&dev->control_mutex);
    if (rc < 0) return from_libusb(rc);
    return rc == (int)sizeof(payload) ? PF_OK : PF_ERR_IO;
}

static void read_info(PfDevice *dev, uint16_t which, char *out) {
    memset(out, 0, PF_STRING_LEN);
    libusb_control_transfer(dev->handle, REQ_IN, PF_REQ_INFO, which, 0, (unsigned char *)out,
                            PF_STRING_LEN - 1, CONTROL_TIMEOUT_MS);
}

int pf_set_frequency(PfDevice *dev, double freq) {
    if (freq < 0) return PF_ERR_PARAM;
    return command_u64(dev, PF_CMD_SET_FREQUENCY, (uint64_t)freq);
}

int pf_set_sample_rate(PfDevice *dev, double rate) {
    if (rate <= 0) return PF_ERR_PARAM;
    if (dev->streaming) return PF_ERR_STATE;
    int rc = command_u64(dev, PF_CMD_SET_SAMPLE_RATE, (uint64_t)rate);
    if (rc == PF_OK) dev->sample_rate = rate;
    return rc;
}

int pf_set_bandwidth(PfDevice *dev, double bandwidth) {
    if (bandwidth <= 0) return PF_ERR_PARAM;
    return command_u64(dev, PF_CMD_SET_BANDWIDTH, (uint64_t)bandwidth);
}

int pf_set_auto_bandwidth(PfDevice *dev, double ratio) {
    if (ratio < 0 || ratio > 1) return PF_ERR_PARAM;
    return command_u64(dev, PF_CMD_SET_AUTO_BANDWIDTH, (uint64_t)(ratio * 1024.0));
}

int pf_set_lna(PfDevice *dev, int code) {
    if (code < 0 || code > 3) return PF_ERR_PARAM;
    return command(dev, PF_CMD_SET_LNA, (uint16_t)code);
}

int pf_set_vga(PfDevice *dev, int code) {
    if (code < 0 || code > 31) return PF_ERR_PARAM;
    return command(dev, PF_CMD_SET_VGA, (uint16_t)code);
}

// ----------------------------------------------------------------------------
// Open / close
// ----------------------------------------------------------------------------

int pf_open(PfDevice **out, const char *serial) {
    *out = NULL;
    PfDevice *dev = calloc(1, sizeof(*dev));
    if (!dev) return PF_ERR_NO_MEM;
    if (libusb_init(&dev->usb) != 0) {
        free(dev);
        return PF_ERR_IO;
    }

    const int any = serial == NULL || serial[0] == '\0';
    int result = PF_ERR_NOT_FOUND;
    libusb_device **list;
    ssize_t n = libusb_get_device_list(dev->usb, &list);
    for (ssize_t i = 0; i < n && !dev->handle; i++) {
        struct libusb_device_descriptor dd;
        if (libusb_get_device_descriptor(list[i], &dd) != 0 || !is_fobos(&dd)) continue;
        if (dd.bcdDevice != PF_USB_BCD_AGILE) {
            if (result == PF_ERR_NOT_FOUND) result = PF_ERR_FIRMWARE;
            continue;
        }
        libusb_device_handle *h;
        int rc = libusb_open(list[i], &h);
        if (rc != 0) {
            result = from_libusb(rc);
            continue;
        }
        read_string(h, dd.iSerialNumber, dev->info.serial);
        if (!any && strcmp(serial, dev->info.serial) != 0) {
            libusb_close(h);
            continue;
        }
        rc = libusb_claim_interface(h, 0);
        if (rc != 0) {
            result = from_libusb(rc);
            libusb_close(h);
            continue;
        }
        read_string(h, dd.iManufacturer, dev->info.manufacturer);
        read_string(h, dd.iProduct, dev->info.product);
        dev->handle = h;
    }
    if (n >= 0) libusb_free_device_list(list, 1);

    if (!dev->handle) {
        libusb_exit(dev->usb);
        free(dev);
        return result;
    }

    pthread_mutex_init(&dev->control_mutex, NULL);
    pthread_mutex_init(&dev->ring_mutex, NULL);
    pthread_condattr_t attr;
    pthread_condattr_init(&attr);
    pthread_condattr_setclock(&attr, CLOCK_MONOTONIC);
    pthread_cond_init(&dev->ring_ready, &attr);
    pthread_condattr_destroy(&attr);

    read_info(dev, PF_INFO_HW_REVISION, dev->info.hw_revision);
    read_info(dev, PF_INFO_FW_VERSION, dev->info.fw_version);
    read_info(dev, PF_INFO_FW_BUILD, dev->info.fw_build);

    dev->firmware = pf_firmware_for(atoi(dev->info.hw_revision), dev->info.fw_version);

    int rc = dev->firmware ? command(dev, PF_CMD_OPEN, 0) : PF_ERR_UNSUPPORTED;
    if (rc == PF_OK) rc = pf_set_auto_bandwidth(dev, 0.9);
    if (rc != PF_OK) {
        pf_close(dev);
        return rc;
    }
    *out = dev;
    return PF_OK;
}

static void release(PfDevice *dev, int reboot) {
    pf_stream_stop(dev);
    command(dev, PF_CMD_CLOSE, 0);
    if (reboot)
        libusb_control_transfer(dev->handle, REQ_OUT, PF_REQ_RESET, 0, 0, NULL, 0,
                                CONTROL_TIMEOUT_MS);
    libusb_release_interface(dev->handle, 0);
    libusb_close(dev->handle);
    libusb_exit(dev->usb);
    pthread_cond_destroy(&dev->ring_ready);
    pthread_mutex_destroy(&dev->ring_mutex);
    pthread_mutex_destroy(&dev->control_mutex);
    free(dev);
}

void pf_close(PfDevice *dev) {
    if (dev) release(dev, 0);
}

void pf_reset(PfDevice *dev) {
    if (dev) release(dev, 1);
}

const PfInfo *pf_info(const PfDevice *dev) { return &dev->info; }

const PfFirmware *pf_firmware(const PfDevice *dev) { return dev->firmware; }

int pf_block_unit(const PfDevice *dev) { return PF_PACKS_PER_UNIT * dev->firmware->pack_samples; }

// ----------------------------------------------------------------------------
// Stream
// ----------------------------------------------------------------------------

// Place a transfer by the device's own sample counter. Fills `block` and
// `order` and returns 1 if the transfer is one contiguous run of packs;
// otherwise 0, and the transfer is to be discarded. `*end` is the sample
// index right after the transfer whenever its headers could be read.
static int place_by_counter(PfDevice *dev, const uint16_t *raw, PfBlockInfo *block, int64_t *end,
                            int *faults) {
    const int pack_samples = dev->firmware->pack_samples;
    PfTransferHeader h;
    if (!pf_header_transfer(raw, dev->block_samples / pack_samples, pack_samples, dev->pack_order,
                            &h))
        return 0;

    if (!dev->counter_synced) {
        // The first transfer starts where the host count says: at index 0,
        // or later if transfers before it were lost.
        dev->slot_origin = h.first_slot - block->index / pack_samples;
        dev->last_tune = h.first_tune;
        dev->counter_synced = 1;
    }
    block->index = (h.first_slot - dev->slot_origin) * pack_samples;
    *end = (h.end_slot - dev->slot_origin) * pack_samples;

    dev->tune += (h.first_tune - dev->last_tune) & 0xFF;
    block->tune = dev->tune;
    block->retuning = h.retuning;
    dev->tune += (h.last_tune - h.first_tune) & 0xFF;
    dev->last_tune = h.last_tune;
    *faults = h.faults;
    return h.contiguous;
}

// Runs inside libusb event handling: on the stream thread, or on a thread that
// is waiting for its own control request. Never on two threads at once.
static void LIBUSB_CALL on_transfer(struct libusb_transfer *t) {
    PfDevice *dev = t->user_data;

    if (atomic_load(&dev->stopping) || t->status == LIBUSB_TRANSFER_CANCELLED) {
        atomic_fetch_sub(&dev->active, 1);
        return;
    }

    atomic_fetch_add(&dev->produced, 1);
    // Every transfer stands for one block of the device's sample stream,
    // whether or not its samples reach the reader: by default it starts where
    // the previous one ended.
    PfBlockInfo block = {
        .index = atomic_load(&dev->next_index),
        .time_ns = monotonic_ns(),
        .tune = -1,
        .retuning = -1,
    };
    int64_t end = block.index + dev->block_samples;
    int fatal = 0;

    if (t->status == LIBUSB_TRANSFER_COMPLETED && (size_t)t->actual_length == dev->transfer_bytes) {
        dev->error_streak = 0;
        const uint16_t *raw = (const uint16_t *)t->buffer;
        const int *order = NULL;  // NULL: the transfer's flag tells the pack order
        int whole = 1, faults = 0;
        if (dev->firmware->sample_counter) {
            whole = place_by_counter(dev, raw, &block, &end, &faults);
            order = dev->pack_order;
        }

        pthread_mutex_lock(&dev->ring_mutex);
        const int full = dev->ring_count == dev->ring_capacity;
        const int slot = (dev->ring_head + dev->ring_count) % dev->ring_capacity;
        if (!whole) dev->broken_blocks++;
        else if (full) dev->dropped_blocks++;
        if (faults > dev->counter_faults) dev->counter_faults = faults;
        pthread_mutex_unlock(&dev->ring_mutex);

        if (whole && !full) {
            // The slot past the last queued block is invisible to the reader
            // until ring_count grows, so it is filled without the lock.
            float *out = dev->ring + (size_t)slot * 2 * dev->block_samples;
            block.flags = pf_convert(&dev->converter, raw, dev->block_samples, order, out);
            dev->ring_info[slot] = block;

            pthread_mutex_lock(&dev->ring_mutex);
            dev->ring_count++;
            pthread_cond_signal(&dev->ring_ready);
            pthread_mutex_unlock(&dev->ring_mutex);
        }
    } else {
        pthread_mutex_lock(&dev->ring_mutex);
        dev->bad_transfers++;
        pthread_mutex_unlock(&dev->ring_mutex);
        if (t->status == LIBUSB_TRANSFER_NO_DEVICE) fatal = 1;
        if (t->status != LIBUSB_TRANSFER_COMPLETED && ++dev->error_streak >= dev->num_transfers)
            fatal = 1;
    }
    atomic_store(&dev->next_index, end);

    if (fatal || libusb_submit_transfer(t) != 0) {
        atomic_fetch_sub(&dev->active, 1);
        atomic_store(&dev->gone, 1);
        pthread_mutex_lock(&dev->ring_mutex);
        pthread_cond_broadcast(&dev->ring_ready);
        pthread_mutex_unlock(&dev->ring_mutex);
    }
}

static void *stream_thread(void *arg) {
    PfDevice *dev = arg;
    while (atomic_load(&dev->active) > 0) {
        if (atomic_load(&dev->stopping)) {
            // Repeated on every pass: a callback that was already running on
            // another thread may resubmit its transfer after the first cancel.
            // Cancelling a transfer that is not in flight is a harmless no-op.
            for (int i = 0; i < dev->num_transfers; i++) libusb_cancel_transfer(dev->transfers[i]);
        }
        struct timeval tv = {0, EVENT_POLL_MS * 1000};
        libusb_handle_events_timeout_completed(dev->usb, &tv, NULL);
    }
    return NULL;
}

static void free_stream(PfDevice *dev) {
    if (dev->transfers) {
        for (int i = 0; i < dev->num_transfers; i++) {
            if (!dev->transfers[i]) continue;
            free(dev->transfers[i]->buffer);
            libusb_free_transfer(dev->transfers[i]);
        }
        free(dev->transfers);
        dev->transfers = NULL;
    }
    free(dev->ring);
    free(dev->ring_info);
    free(dev->pack_order);
    dev->ring = NULL;
    dev->ring_info = NULL;
    dev->pack_order = NULL;
}

int pf_stream_start(PfDevice *dev, const PfStreamConfig *config) {
    if (dev->streaming) return PF_ERR_STATE;
    if (dev->sample_rate <= 0) return PF_ERR_STATE;
    const int pack_samples = dev->firmware->pack_samples;
    const int packs = config->block_samples / pack_samples;
    if (config->block_samples <= 0 || config->block_samples % pf_block_unit(dev) != 0 ||
        packs > 0xFFFF)
        return PF_ERR_PARAM;
    if (config->num_transfers < 1 || config->num_transfers > 64 || config->queue_blocks < 1)
        return PF_ERR_PARAM;

    dev->block_samples = config->block_samples;
    dev->transfer_bytes = (size_t)config->block_samples * 4;
    dev->num_transfers = config->num_transfers;
    dev->ring_capacity = config->queue_blocks;
    dev->ring_head = 0;
    dev->ring_count = 0;
    dev->dropped_blocks = 0;
    dev->bad_transfers = 0;
    dev->broken_blocks = 0;
    dev->counter_faults = 0;
    dev->error_streak = 0;
    dev->counter_synced = 0;
    dev->tune = 0;
    atomic_store(&dev->produced, 0);
    atomic_store(&dev->next_index, 0);
    atomic_store(&dev->stopping, 0);
    atomic_store(&dev->gone, 0);
    atomic_store(&dev->active, 0);

    const double blocks_per_second = dev->sample_rate / config->block_samples;
    double alpha = 1.0 / (BALANCE_SECONDS * blocks_per_second);
    if (alpha > 1.0) alpha = 1.0;
    pf_converter_init(&dev->converter, pack_samples, config->dc_filter, config->iq_balance,
                      (float)alpha);

    dev->ring = malloc((size_t)dev->ring_capacity * 2 * dev->block_samples * sizeof(float));
    dev->ring_info = calloc((size_t)dev->ring_capacity, sizeof(PfBlockInfo));
    dev->pack_order = calloc((size_t)packs, sizeof(*dev->pack_order));
    dev->transfers = calloc((size_t)dev->num_transfers, sizeof(*dev->transfers));
    int rc = (dev->ring && dev->ring_info && dev->pack_order && dev->transfers) ? PF_OK
                                                                              : PF_ERR_NO_MEM;
    for (int i = 0; rc == PF_OK && i < dev->num_transfers; i++) {
        unsigned char *buffer = malloc(dev->transfer_bytes);
        dev->transfers[i] = libusb_alloc_transfer(0);
        if (!buffer || !dev->transfers[i]) {
            free(buffer);
            rc = PF_ERR_NO_MEM;
            break;
        }
        libusb_fill_bulk_transfer(dev->transfers[i], dev->handle, PF_EP_BULK_IN, buffer,
                                  (int)dev->transfer_bytes, on_transfer, dev, 0);
    }
    // The start command comes first: the firmware resets the endpoint while it
    // handles it, and a transfer queued before that reset never completes.
    // (That is also what goes wrong when the command is acknowledged before
    // it has run; see PfFirmware.tune_settle.)
    if (rc == PF_OK)
        rc = command(dev, PF_CMD_START, (uint16_t)packs);
    if (rc != PF_OK) {
        free_stream(dev);
        return rc;
    }

    for (int i = 0; i < dev->num_transfers; i++) {
        if (libusb_submit_transfer(dev->transfers[i]) != 0) {
            rc = PF_ERR_IO;
            break;
        }
        atomic_fetch_add(&dev->active, 1);
    }
    if (rc != PF_OK) atomic_store(&dev->stopping, 1);

    // The thread also reaps whatever was submitted before a failure.
    if (pthread_create(&dev->thread, NULL, stream_thread, dev) != 0) {
        // Without a thread nothing can reap the transfers; drain them here.
        atomic_store(&dev->stopping, 1);
        stream_thread(dev);
        rc = PF_ERR_NO_MEM;
    } else if (rc != PF_OK) {
        pthread_join(dev->thread, NULL);
    }
    if (rc != PF_OK) {
        command(dev, PF_CMD_STOP, 0);
        free_stream(dev);
        return rc;
    }
    dev->streaming = 1;
    return PF_OK;
}

int pf_stream_stop(PfDevice *dev) {
    if (!dev->streaming) return PF_OK;
    atomic_store(&dev->stopping, 1);
    pthread_join(dev->thread, NULL);
    dev->streaming = 0;

    pthread_mutex_lock(&dev->ring_mutex);
    pthread_cond_broadcast(&dev->ring_ready);
    pthread_mutex_unlock(&dev->ring_mutex);

    int rc = atomic_load(&dev->gone) ? PF_ERR_GONE : command(dev, PF_CMD_STOP, 0);
    free_stream(dev);
    return rc;
}

int pf_stream_active(const PfDevice *dev) { return dev->streaming; }

int pf_stream_read(PfDevice *dev, float *out, PfBlockInfo *info, int timeout_ms) {
    if (!dev->streaming) return PF_ERR_STATE;

    struct timespec deadline;
    clock_gettime(CLOCK_MONOTONIC, &deadline);
    deadline.tv_sec += timeout_ms / 1000;
    deadline.tv_nsec += (long)(timeout_ms % 1000) * 1000000L;
    if (deadline.tv_nsec >= 1000000000L) {
        deadline.tv_sec++;
        deadline.tv_nsec -= 1000000000L;
    }

    pthread_mutex_lock(&dev->ring_mutex);
    while (dev->ring_count == 0) {
        if (atomic_load(&dev->gone)) {
            pthread_mutex_unlock(&dev->ring_mutex);
            return PF_ERR_GONE;
        }
        if (pthread_cond_timedwait(&dev->ring_ready, &dev->ring_mutex, &deadline) != 0 &&
            dev->ring_count == 0) {
            pthread_mutex_unlock(&dev->ring_mutex);
            return atomic_load(&dev->gone) ? PF_ERR_GONE : PF_ERR_TIMEOUT;
        }
    }
    const int slot = dev->ring_head;
    pthread_mutex_unlock(&dev->ring_mutex);

    // Only the reader moves ring_head, and the writer never touches a queued
    // slot, so the copy needs no lock.
    memcpy(out, dev->ring + (size_t)slot * 2 * dev->block_samples,
           (size_t)2 * dev->block_samples * sizeof(float));
    *info = dev->ring_info[slot];

    pthread_mutex_lock(&dev->ring_mutex);
    dev->ring_head = (dev->ring_head + 1) % dev->ring_capacity;
    dev->ring_count--;
    pthread_mutex_unlock(&dev->ring_mutex);
    return PF_OK;
}

int64_t pf_stream_next_index(const PfDevice *dev) { return atomic_load(&dev->next_index); }

void pf_stream_stats(PfDevice *dev, PfStreamStats *stats) {
    pthread_mutex_lock(&dev->ring_mutex);
    stats->blocks = atomic_load(&dev->produced);
    stats->dropped_blocks = dev->dropped_blocks;
    stats->bad_transfers = dev->bad_transfers;
    stats->broken_blocks = dev->broken_blocks;
    stats->counter_faults = dev->counter_faults;
    pthread_mutex_unlock(&dev->ring_mutex);
}
