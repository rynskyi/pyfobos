// What differs between the firmware images a Fobos SDR can run.
#ifndef PF_FIRMWARE_H
#define PF_FIRMWARE_H

typedef struct {
    // 0 = the vendor's agile firmware; N = extension "xN" built on top of it
    // (the version string then ends in "xN", e.g. "4.2.0x1").
    int extension;
    // Complex samples per pack, the unit the firmware fills and sends.
    int pack_samples;
    // Every pack carries a counter header (pf_header.h): its position on the
    // device's sample grid and the retune count.
    int sample_counter;
    // Above this rate control requests time out while streaming; 0 = no such limit.
    double max_live_control_rate;
    // Seconds to leave after a frequency command before the next request; 0 =
    // none. The vendor's firmware acknowledges a request that carries data
    // twice, and after a frequency change the second acknowledgement can land
    // on the next request, which is then reported done before it has run.
    double tune_settle;
} PfFirmware;

// The firmware a device reports, or NULL if this library does not know it
// (an extension newer than the library).
const PfFirmware *pf_firmware_for(int hw_major, const char *fw_version);

#endif
