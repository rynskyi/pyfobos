"""Check that a device and host deliver the sample stream without losing samples.

The receiver picks up a harmonic of its own 10 MHz reference. That tone is
locked to the ADC clock, so its phase, predicted from the sample index alone,
never moves — unless samples go missing, which shifts it for good. No antenna
or signal source is needed.

Usage:
    python tools/continuity.py <sample_rate> <seconds> [gain]

    sample_rate   Hz, e.g. 20e6
    seconds       how long to watch, e.g. 30
    gain          optional: change the VGA gain 10 times a second during the
                  run, to check that control traffic does not disturb the stream

Environment:
    PYFOBOS_HARMONIC   reference harmonic to watch, Hz (default 500e6)
    PYFOBOS_OFFSET     where to place it in baseband, Hz (default 3.3371e6)

Reading a failure: lost samples shift the tone by a whole number of samples,
whatever its offset. If the step size printed in samples changes when the run
is repeated with another PYFOBOS_OFFSET, the receiver's own phase is wandering
at this sample rate and no samples were lost (seen at exactly 30 and 60 Msps).

Example:
    python tools/continuity.py 60e6 30
"""

import os
import sys
import time

import numpy as np

import pyfobos

# A harmonic of the 10 MHz reference, and where it lands in baseband: an offset
# that is not a simple fraction of any usual sample rate.
HARMONIC = float(os.environ.get("PYFOBOS_HARMONIC", 500e6))
OFFSET = float(os.environ.get("PYFOBOS_OFFSET", 3.3371e6))
BLOCK = 16384  # a whole number of block units with every firmware
GROUP = 32  # blocks summed coherently per phase measurement
STEP_LIMIT = 0.4  # rad; a lasting phase change above this counts as lost samples
WINDOW = 12  # groups on each side used to tell a lasting step from noise


def main() -> int:
    if len(sys.argv) not in (3, 4):
        print(__doc__, file=sys.stderr)
        return 1
    rate, seconds = float(sys.argv[1]), float(sys.argv[2])
    toggle_gain = len(sys.argv) == 4

    with pyfobos.Device() as dev:
        dev.set_sample_rate(rate)
        dev.set_frequency(HARMONIC - OFFSET)
        dev.set_lna_gain(33)
        dev.set_vga_gain(40)
        dev.start(BLOCK)

        # Let the stream settle, then locate the tone precisely.
        for _ in range(int(0.2 * rate / BLOCK)):
            dev.read()
        probe = np.concatenate([dev.read().samples for _ in range(64)])
        spectrum = np.abs(np.fft.fft(probe * np.hanning(len(probe))))
        freqs = np.fft.fftfreq(len(probe), 1 / rate)
        k = int(np.argmax(spectrum * (np.abs(freqs - OFFSET) < 20e3)))
        tone = freqs[k]
        snr = 20 * np.log10(spectrum[k] / np.median(spectrum))
        for _ in range(int(0.5 * rate / BLOCK)):  # drain what queued up meanwhile
            dev.read()

        reference = np.exp(-2j * np.pi * tone / rate * np.arange(BLOCK)).astype(np.complex64)
        count = int(seconds * rate / BLOCK)
        phasor = np.empty(count, dtype=complex)
        index = np.empty(count, dtype=np.int64)
        controls = 0
        next_control = time.monotonic() + 0.1
        for i in range(count):
            block = dev.read()
            index[i] = block.index
            phasor[i] = np.dot(reference, block.samples)
            if toggle_gain and time.monotonic() >= next_control:
                next_control += 0.1
                controls += 1
                dev.set_vga_gain(40 if controls % 2 else 38)
        stats = dev.stats
        dev.stop()

    # Remove the rotation the sample index predicts, then any residual
    # frequency error; what is left must be a constant phase.
    z = phasor * np.exp(-2j * np.pi * ((tone / rate * (index - index[0])) % 1.0))
    z = z * np.exp(-1j * np.angle(np.sum(z[1:] * np.conj(z[:-1]))) * np.arange(count))
    groups = count // GROUP
    phase = np.unwrap(np.angle(z[: groups * GROUP].reshape(groups, GROUP).sum(axis=1)))
    phase -= np.polyval(np.polyfit(np.arange(groups), phase, 1), np.arange(groups))

    # One lost sample turns the tone by this much.
    per_sample = 2 * np.pi * tone / rate
    steps = []
    g = WINDOW
    while g < groups - WINDOW:
        jump = np.median(phase[g + 1 : g + 1 + WINDOW]) - np.median(phase[g - WINDOW : g])
        if abs(jump) > STEP_LIMIT:
            steps.append(jump / per_sample)
            g += WINDOW
        g += 1

    gaps = int(np.count_nonzero(np.diff(index) != BLOCK))
    print(f"device        {dev.info.serial} hw {dev.info.hw_revision} fw {dev.info.fw_version}")
    print(f"stream        {rate / 1e6:g} Msps for {seconds:g} s, {controls} control requests")
    print(f"reference     {tone / 1e6:+.4f} MHz, {snr:.0f} dB over the noise floor")
    print(f"phase         {np.std(phase) * 1e3:.0f} mrad rms over the run")
    print(f"host          {gaps} index gaps, {stats.dropped_blocks} dropped blocks, "
          f"{stats.bad_transfers} bad transfers, {stats.broken_blocks} broken blocks")
    print(f"lost samples  {len(steps)} lasting phase steps")
    if steps:
        sizes = " ".join(f"{x:+.2f}" for x in steps[:12])
        print(f"              step sizes, in samples (modulo {rate / tone:.2f}): {sizes}")

    if snr < 25:
        print("RESULT: inconclusive, the reference tone is too weak here")
        return 2
    if stats.bad_transfers:
        print("RESULT: USB transfers failed; their samples are lost")
        return 1
    if steps:
        print("RESULT: phase steps found; repeat with another PYFOBOS_OFFSET to tell "
              "lost samples from receiver phase wander")
        return 1
    print("RESULT: no samples lost")
    return 0


if __name__ == "__main__":
    sys.exit(main())
