#ifndef PF_LIMITS_H
#define PF_LIMITS_H

#define PF_MAX_SAMPLE_RATES 16
#define PF_MAX_LNA_GAINS 4

// What one hardware generation can do. The firmware accepts out-of-range
// requests silently, so callers check against this table.
typedef struct {
    int hw_major;
    double min_freq;         // Hz
    double max_freq;         // Hz
    double min_sample_rate;  // Hz
    double max_sample_rate;  // Hz
    // Exact rates the hardware offers; count 0 = any rate within [min, max].
    int sample_rate_count;
    double sample_rates[PF_MAX_SAMPLE_RATES];
    // Above this rate control requests time out while streaming; 0 = no such limit known.
    double max_live_control_rate;
    // Gain controls, nominal dB (datasheet figures; the real gain varies with frequency).
    int lna_gain_count;
    int lna_gains[PF_MAX_LNA_GAINS];
    int vga_gain_min;
    int vga_gain_max;
    int vga_gain_step;
} PfLimits;

// Limits for a hardware major revision (2, 3 or 4), or NULL if unknown.
const PfLimits *pf_limits_for(int hw_major);

int pf_limits_sample_rate_ok(const PfLimits *limits, double rate);
int pf_limits_frequency_ok(const PfLimits *limits, double freq);

// Index of the LNA step nearest to `gain_db`.
int pf_limits_lna_index(const PfLimits *limits, double gain_db);
// VGA gain nearest to `gain_db` that the hardware can set, dB.
int pf_limits_vga_gain(const PfLimits *limits, double gain_db);

#endif
