#include "pf_limits.h"

#include <math.h>
#include <stddef.h>

// Rev 2.x/3.x with the agile firmware: a fixed rate list.
static const PfLimits rev3 = {
    .hw_major = 3,
    .min_freq = 50e6,
    .max_freq = 6e9,
    .min_sample_rate = 8e6,
    .max_sample_rate = 50e6,
    .sample_rate_count = 9,
    .sample_rates = {8e6, 10e6, 12.5e6, 16e6, 20e6, 25e6, 32e6, 40e6, 50e6},
    .max_live_control_rate = 0,
    .lna_gain_count = 3,
    .lna_gains = {0, 16, 33},
    .vga_gain_min = 0,
    .vga_gain_max = 62,
    .vga_gain_step = 2,
};

// Rev 4.x (Fobos PRO). Datasheet: LO 50..8800 MHz, 8..64 Msps, any rate.
// Measured on hw 4.0.0 / fw 4.2.0: control requests during streaming take
// ~1 ms up to 61 Msps, tens of ms at 61.44..62 Msps, and from 62.5 Msps they
// time out and the firmware resets.
static const PfLimits rev4 = {
    .hw_major = 4,
    .min_freq = 50e6,
    .max_freq = 8.8e9,
    .min_sample_rate = 8e6,
    .max_sample_rate = 64e6,
    .sample_rate_count = 0,
    .max_live_control_rate = 61e6,
    .lna_gain_count = 3,
    .lna_gains = {0, 16, 33},
    .vga_gain_min = 0,
    .vga_gain_max = 62,
    .vga_gain_step = 2,
};

const PfLimits *pf_limits_for(int hw_major) {
    switch (hw_major) {
        case 2:
        case 3:
            return &rev3;
        case 4:
            return &rev4;
        default:
            return NULL;
    }
}

int pf_limits_sample_rate_ok(const PfLimits *limits, double rate) {
    if (limits->sample_rate_count == 0)
        return rate >= limits->min_sample_rate && rate <= limits->max_sample_rate;
    for (int i = 0; i < limits->sample_rate_count; i++)
        if (limits->sample_rates[i] == rate) return 1;
    return 0;
}

int pf_limits_frequency_ok(const PfLimits *limits, double freq) {
    return freq >= limits->min_freq && freq <= limits->max_freq;
}

int pf_limits_lna_index(const PfLimits *limits, double gain_db) {
    int best = 0;
    for (int i = 1; i < limits->lna_gain_count; i++)
        if (fabs(limits->lna_gains[i] - gain_db) < fabs(limits->lna_gains[best] - gain_db)) best = i;
    return best;
}

int pf_limits_vga_gain(const PfLimits *limits, double gain_db) {
    if (gain_db < limits->vga_gain_min) gain_db = limits->vga_gain_min;
    if (gain_db > limits->vga_gain_max) gain_db = limits->vga_gain_max;
    const long steps = lround((gain_db - limits->vga_gain_min) / limits->vga_gain_step);
    return limits->vga_gain_min + (int)steps * limits->vga_gain_step;
}
