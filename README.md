# pyfobos

Fast Python driver for RigExpert **Fobos SDR** and **Fobos PRO** receivers
(hw rev 3.x and 4.x with the agile firmware). A small C core on libusb with a
nanobind binding; it talks to the device directly.

```python
import pyfobos

with pyfobos.Device() as dev:
    dev.set_sample_rate(20e6)
    dev.set_frequency(915e6)
    dev.set_lna_gain(16)
    dev.set_vga_gain(20)

    dev.start(block_samples=16384)
    block = dev.read()
    block.samples    # complex64
    block.index      # position of the first sample since stream start
    block.time_ns    # arrival time
    dev.stop()
```

## Features

- **Sample clock.** Every block is a contiguous run of samples and comes with
  the index of its first sample and its arrival time. Samples that never
  reached the reader show as a jump in `index` and in `Device.stats`.
- **Two firmwares, one interface.** The library works with the vendor's
  firmware and with the extension x1, which counts samples in the device.
  `Device.firmware` says which one is running; see [Firmware](#firmware).
- **Control errors.** A request the device did not take raises
  `ControlTimeoutError`.
- **Fast path in C.** Samples are converted straight from the USB buffer into
  the queue, one copy on the way to NumPy, and the USB thread never takes the
  GIL. Conversion runs at about 1 Gsps on one desktop core.
- **Plain blocking `read()`**, no callbacks.
- **DC removal and I/Q amplitude balance** on by default, switchable per stream.

## API

| | |
|---|---|
| `list_devices()` | serials of connected devices |
| `limits_for(hw_major)` | limits of a hardware generation, no device needed: frequency range, sample rates, `lna_gains`, `vga_gain_min` / `max` / `step` |
| `firmware_for(hw_major, fw_version)` | what a firmware does, no device needed: `extension`, `pack_samples`, `sample_counter`, `max_live_control_rate`, `tune_settle` |
| `Device(serial=None)` | open; also a context manager |
| `.info`, `.limits`, `.firmware` | board identity, limits of the hardware, properties of the firmware |
| `.block_unit` | block sizes are multiples of this: 8192 with the vendor's firmware, 16384 with x1 |
| `.set_sample_rate(hz)` | not while streaming |
| `.set_frequency(hz)` | |
| `.set_bandwidth(hz)` / `.set_auto_bandwidth(ratio)` | baseband filter; the hardware rounds to its steps |
| `.set_lna_gain(db)` / `.set_vga_gain(db)` | nominal dB, rounded to the nearest step in `limits`; return the value applied |
| `.start(block_samples, num_transfers, queue_blocks, dc_filter, iq_balance)` | `block_samples` is a multiple of `block_unit` |
| `.read(timeout)` | a `Block`: `samples`, `index`, `time_ns`, and with a sample counter `tune`, `retuning` (else `None`) |
| `.next_index`, `.stats` | stream position and loss counters |
| `.stop()`, `.close()`, `.reset()` | |

Errors: `Error` > `NotFoundError`, `UnsupportedError`, `DeviceError` >
`ControlTimeoutError`.

## Firmware

| | Vendor 4.2.0 | Extension x1 |
|---|---|---|
| Version string | `4.2.0` | `4.2.0x1` |
| Pack / `block_unit`, samples | 4096 / 8192 | 8192 / 16384 |
| `Block.index` | counted from USB transfers: sees what the host lost, not what the device failed to send | counted by the device: exact |
| Retunes | not marked | `Block.tune`, `Block.retuning` |
| Controls while streaming | about 1 ms up to 61 Msps, time out from 62.6 Msps | about 0.2 ms up to 64 Msps |
| First samples of a stream | can be taken 100 ms before the rest | taken after the ADC has settled |
| Request right after a frequency change | can be reported done before it has run | handled in order |

### Extension x1

`firmware/fobos4_4.2.0x1.img` is the vendor's firmware 4.2.0 for rev 4 with
patches. It is experimental and was tested on one unit (hw 4.0.0).

- **Packs of 8192 samples.** The FX3 handles half as many buffers, which
  leaves it time for control requests at every rate.
- **A sample counter in every pack.** Packs start only on a grid of
  8192-sample slots that runs with the ADC clock for the whole stream. A slot
  that could not be sent is skipped, and the pack carries its slot number, so
  `Block.index` is exact. A block with a gap inside is discarded whole
  (`stats.broken_blocks`): a gap always shows between blocks.
- **A retune marker.** `Block.tune` counts the retunes completed before the
  block's first sample, and `Block.retuning` is set while one is under way.
  The first block with a new `tune` and `retuning == False` is entirely on
  the new frequency (the synthesiser may still be settling).
- **A clean stream start.** The first sample is taken after the settling
  pause of the start command, and the first block is contiguous with the
  rest. Starting takes 4 to 33 ms longer, depending on the sample rate.
- **Requests are acknowledged once**, when they have run.

**Loading.** The image is loaded into RAM; the flash is not written, and a
reset returns the device to the firmware it holds. Hold *USB Boot*, tap
*Reset* (the board appears as `04b4:00f3`), then send the image with a loader
for the FX3 boot ROM, such as `download_fx3 -t RAM` from Cypress's
`cyusb_linux`. It was tested with a loader of our own that speaks the same
protocol. sha256:
`8196b1e2943bbb50a5b87c2c7d7bf46b0d13be2f5807ef816fc99abc08221eac`.

**Checked** (one unit, USB 3):

- The counter against a tone: after host stalls of 81 to 414 lost packs at 40
  and 64 Msps the phase of the tone matched the slot number every time.
- 60 s at 64 Msps with a retune every 5 ms: 11442 retunes, 11442 steps of the
  marker, no pack lost.
- 3000 stream starts at 8 to 64 Msps, 2000 of them with no pause after a
  frequency change: every stream delivered, and none of the 1000 started
  through this library began with a gap.

**Not checked:** USB 2.0, the scan mode of the firmware, runs longer than a
minute, other units.

## Known device behaviour

Measured on hw 4.0.0 with the vendor's firmware 4.2.0; rev 3 shares the
protocol but is untested here.

- **Controls at the top rates.** While streaming, a control request takes
  about 1 ms up to 61 Msps, tens of ms at 61.44 to 62 Msps, and from 62.6 Msps
  it times out until the host stops reading. The stream itself stays
  complete. `firmware.max_live_control_rate` gives the limit; stop the stream
  around controls above it.
- **A request right after a frequency change.** The firmware acknowledges a
  request that carries data before it has run it, and once more when it is
  done. After a frequency change the second acknowledgement can land on the
  next request: sent within a millisecond, that request is reported done
  before it has run. A stream started that way delivers nothing; it happened
  in 2 to 10 % of such starts. The library leaves `firmware.tune_settle`
  (2 ms) after a frequency change before its next request, which removed it
  in 1500 starts.
- **The start of a stream.** The start command hands out buffers 100 ms
  before the ADC has settled, so a stream can open with up to six packs taken
  100 ms before the rest. Host software cannot tell; it was seen with the
  counter of an x1 build that still used this start sequence.
- **Losses inside the device** are invisible to host software as well.
  `tools/continuity.py` checks a device and host for them; none were found
  from 20 to 64 Msps with a reader that keeps up.
- **Phase at 30 and 60 Msps.** At exactly these rates the received phase
  wanders by a fraction of a radian. No samples are lost, and nearby rates
  (59.37, 60.001 Msps) are steady.
- **Filter steps.** The baseband filter is about 13 / 17 / 20 / 23.5 / 27 /
  40 MHz wide; a request is rounded to the nearest step.

## Build

Needs libusb-1.0, CMake and a C11/C++17 compiler.

```sh
pip install .
pytest                 # tests that need a device are skipped without one
```

With Nix, `nix develop` gives a shell with everything needed and `nix build`
builds and tests the package.

Access to the device needs a udev rule for USB `16d0:132e`.

The version lives in `pyproject.toml` and `CMakeLists.txt`; a release is the
tag `vX.Y.Z`.

## Thanks

To the RigExpert team for the Fobos SDR and for publishing
[libfobos-sdr-agile](https://github.com/rigexpert/libfobos-sdr-agile), from
which the wire protocol was learned.

## License

LGPL-2.1-or-later. The image in `firmware/` is a patched copy of RigExpert's
firmware and is not covered by this licence.
