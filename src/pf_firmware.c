#include "pf_firmware.h"

#include <stdlib.h>
#include <string.h>

// Measured on hw 4.0.0 / fw 4.2.0: a start command sent right after a frequency
// command was acknowledged before it ran in 2..10 % of cases, and its stream
// delivered nothing; never with 1 ms in between (1500 starts).
#define VENDOR_TUNE_SETTLE 0.002

// Vendor firmware, rev 2.x/3.x. Untested here; it shares the request handling
// of rev 4, so it gets the same pause.
static const PfFirmware vendor3 = {
    .extension = 0,
    .pack_samples = 4096,
    .sample_counter = 0,
    .max_live_control_rate = 0,
    .tune_settle = VENDOR_TUNE_SETTLE,
};

// Vendor firmware, rev 4.x. Measured on hw 4.0.0 / fw 4.2.0: every 4096-sample
// pack costs the FX3 one callback, and from about 61 Msps those leave no time
// for control requests. They take ~1 ms up to 61 Msps, tens of ms at
// 61.44..62 Msps and time out from 62.6 Msps, until the host stops reading.
static const PfFirmware vendor4 = {
    .extension = 0,
    .pack_samples = 4096,
    .sample_counter = 0,
    .max_live_control_rate = 61e6,
    .tune_settle = VENDOR_TUNE_SETTLE,
};

// Extension x1 for rev 4.x: packs twice as long (control requests stay at
// ~0.2 ms up to 64 Msps), started only on a grid of pack-sized slots, each
// with a counter header; every request is acknowledged once.
static const PfFirmware x1 = {
    .extension = 1,
    .pack_samples = 8192,
    .sample_counter = 1,
    .max_live_control_rate = 0,
    .tune_settle = 0,
};

const PfFirmware *pf_firmware_for(int hw_major, const char *fw_version) {
    const char *mark = strchr(fw_version, 'x');
    if (mark) {
        if (hw_major == 4 && atoi(mark + 1) == 1) return &x1;
        return NULL;
    }
    return hw_major == 4 ? &vendor4 : &vendor3;
}
