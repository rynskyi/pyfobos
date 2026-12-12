# pyfobos

Python driver for RigExpert **Fobos SDR** receivers (hw rev 3.x and rev 4.x
"Fobos PRO") running the agile firmware. A small C core on libusb with a
nanobind binding; it talks to the device directly and does not need
RigExpert's libraries.

```python
import pyfobos

with pyfobos.Device() as dev:
    dev.set_sample_rate(20e6)
    dev.set_frequency(915e6)
    dev.set_lna_gain(16)
    dev.set_vga_gain(20)

    dev.start(block_samples=8192)
    samples, index, time_ns = dev.read()   # complex64, first-sample index, arrival time
    dev.stop()
```

## Features

- **Sample clock.** The hardware stream carries no timestamps, so every block
  comes with the index of its first sample and its arrival time. Blocks the
  reader was too slow to take, and short or failed USB transfers, show as a
  jump in `index` and in `Device.stats`.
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
| `Device(serial=None)` | open; also a context manager |
| `.info`, `.limits` | board identity, limits of this device |
| `.set_sample_rate(hz)` | not while streaming |
| `.set_frequency(hz)` | |
| `.set_bandwidth(hz)` / `.set_auto_bandwidth(ratio)` | baseband filter; the hardware rounds to its steps |
| `.set_lna_gain(db)` / `.set_vga_gain(db)` | nominal dB, rounded to the nearest step in `limits`; return the value applied |
| `.start(block_samples, num_transfers, queue_blocks, dc_filter, iq_balance)` | `block_samples` is a multiple of 8192 |
| `.read(timeout)` | `(samples, index, time_ns)` |
| `.next_index`, `.stats` | stream position and loss counters |
| `.stop()`, `.close()`, `.reset()` | |

Errors: `Error` > `NotFoundError`, `UnsupportedError`, `DeviceError` >
`ControlTimeoutError`.

## Known device behaviour

Measured on hw 4.0.0 / fw 4.2.0; rev 3 shares the protocol but is untested here.

- **Controls at the top rates.** While streaming, a control request takes
  about 1 ms up to 61 Msps. From 62.5 Msps it times out and the device
  restarts, so stop the stream around controls there.
- **Phase at 30 and 60 Msps.** At exactly these rates the received phase
  wanders by a fraction of a radian. No samples are lost, and nearby rates
  (59.37, 60.001 Msps) are steady.
- **Filter steps.** The baseband filter is about 13 / 17 / 20 / 23.5 / 27 /
  40 MHz wide; a request is rounded to the nearest step.
- **Losses inside the device or USB** cannot be seen by host software.
  `tools/continuity.py` checks a device and host for them; none were found
  from 20 to 64 Msps.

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

LGPL-2.1-or-later.
