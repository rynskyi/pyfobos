"""Tests against a real device; skipped when none is connected."""

import numpy as np
import pytest

import pyfobos

pytestmark = pytest.mark.hardware

RATE = 20e6
BLOCK = 16384  # a whole number of block units with every firmware


def connected() -> bool:
    try:
        return bool(pyfobos.list_devices())
    except pyfobos.Error:  # no USB access at all, e.g. a build sandbox
        return False


@pytest.fixture
def dev():
    if not connected():
        pytest.skip("no Fobos SDR connected")
    with pyfobos.Device() as device:
        device.set_sample_rate(RATE)
        device.set_frequency(915e6)
        yield device


def test_identity(dev):
    assert dev.info.serial in pyfobos.list_devices()
    assert dev.info.hw_major == dev.limits.hw_major
    assert dev.block_unit == 2 * dev.firmware.pack_samples
    assert BLOCK % dev.block_unit == 0


def test_unknown_serial_is_not_found(dev):
    with pytest.raises(pyfobos.NotFoundError):
        pyfobos.Device("no-such-serial")


def test_gain_setters_return_the_applied_step(dev):
    assert dev.set_lna_gain(20) == 16
    assert dev.set_lna_gain(33) == 33
    assert dev.set_vga_gain(31) in (30, 32)
    assert dev.set_vga_gain(100) == dev.limits.vga_gain_max
    assert dev.set_vga_gain(-5) == dev.limits.vga_gain_min


def test_out_of_range_requests_are_refused(dev):
    with pytest.raises(pyfobos.UnsupportedError):
        dev.set_frequency(10e6)
    with pytest.raises(pyfobos.UnsupportedError):
        dev.set_sample_rate(200e6)


def test_stream_is_contiguous_and_paced(dev):
    dev.start(BLOCK)
    blocks = [dev.read() for _ in range(2000)]
    stats = dev.stats
    dev.stop()

    index = [b.index for b in blocks]
    time_ns = [b.time_ns for b in blocks]
    assert all(b.samples.dtype == np.complex64 and len(b.samples) == BLOCK for b in blocks)
    assert np.all(np.diff(index) == BLOCK)
    assert stats.dropped_blocks == 0 and stats.bad_transfers == 0
    assert stats.broken_blocks == 0 and stats.counter_faults == 0
    # Skip the first blocks: they queue up while the reader starts.
    elapsed = (time_ns[-1] - time_ns[200]) * 1e-9
    assert (index[-1] - index[200]) / elapsed == pytest.approx(RATE, rel=5e-3)


def test_slow_reader_shows_as_an_index_gap(dev):
    import time

    dev.start(BLOCK, queue_blocks=16)
    first = dev.read().index
    time.sleep(0.2)  # far longer than 16 blocks last
    indices = [dev.read().index for _ in range(40)]
    stats = dev.stats
    dev.stop()

    assert stats.dropped_blocks > 0
    gaps = np.diff([first, *indices]) - BLOCK
    assert gaps.sum() == stats.dropped_blocks * BLOCK


def test_controls_work_while_streaming(dev):
    dev.start(BLOCK)
    dev.read()
    dev.set_frequency(433e6)
    dev.set_vga_gain(10)
    dev.set_bandwidth(15e6)
    dev.read()
    dev.stop()


def test_stream_restarts_from_zero(dev):
    for _ in range(2):
        dev.start(BLOCK)
        assert dev.read().index == 0
        dev.stop()
    assert not dev.streaming


def test_stream_starts_right_after_a_frequency_change(dev):
    # The vendor firmware can acknowledge a request that directly follows a
    # frequency change before it has run; a stream started that way stayed
    # empty in 2..10 % of starts until the library began to wait in between.
    for _ in range(40):
        dev.set_frequency(915e6)
        dev.start(BLOCK)
        first = dev.read(timeout=0.5)
        dev.stop()
        assert first.index == 0


def test_block_size_must_fit_the_firmware(dev):
    with pytest.raises(ValueError, match=str(dev.block_unit)):
        dev.start(dev.block_unit // 2)


def test_retune_marker_follows_the_firmware(dev):
    dev.start(BLOCK)
    before = dev.read()
    if not dev.firmware.sample_counter:
        dev.stop()
        assert before.tune is None and before.retuning is None
        return

    assert before.tune == 0 and before.retuning is False
    dev.set_frequency(433e6)
    blocks = [dev.read() for _ in range(200)]
    dev.set_frequency(915e6)
    blocks += [dev.read() for _ in range(200)]
    dev.stop()

    tune = [b.tune for b in blocks]
    assert tune == sorted(tune) and tune[-1] == 2
    assert not blocks[-1].retuning
    # Every change of the count is announced by a marked block.
    for i in np.nonzero(np.diff(tune))[0]:
        assert blocks[i].retuning or blocks[i + 1].retuning


def test_controls_keep_up_at_the_top_rate(dev):
    if dev.firmware.max_live_control_rate is not None:
        pytest.skip("this firmware cannot take control requests at the top rate")
    dev.set_sample_rate(dev.limits.max_sample_rate)
    dev.start(BLOCK)
    blocks = []
    for i in range(50):
        dev.set_frequency(433e6 if i % 2 else 915e6)
        blocks += [dev.read() for _ in range(20)]
    stats = dev.stats
    dev.stop()

    assert np.all(np.diff([b.index for b in blocks]) == BLOCK)
    assert stats.dropped_blocks == 0 and stats.bad_transfers == 0 and stats.broken_blocks == 0


def test_read_without_stream_is_an_error(dev):
    with pytest.raises(RuntimeError):
        dev.read()


def test_sample_rate_is_locked_while_streaming(dev):
    dev.start(BLOCK)
    with pytest.raises(RuntimeError):
        dev.set_sample_rate(10e6)
    dev.stop()
