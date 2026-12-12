"""Tests against a real device; skipped when none is connected."""

import numpy as np
import pytest

import pyfobos

pytestmark = pytest.mark.hardware

RATE = 20e6
BLOCK = pyfobos.BLOCK_UNIT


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

    samples, index, time_ns = zip(*blocks)
    assert all(s.dtype == np.complex64 and len(s) == BLOCK for s in samples)
    assert np.all(np.diff(index) == BLOCK)
    assert stats.dropped_blocks == 0 and stats.bad_transfers == 0
    # Skip the first blocks: they queue up while the reader starts.
    elapsed = (time_ns[-1] - time_ns[200]) * 1e-9
    assert (index[-1] - index[200]) / elapsed == pytest.approx(RATE, rel=5e-3)


def test_slow_reader_shows_as_an_index_gap(dev):
    import time

    dev.start(BLOCK, queue_blocks=16)
    _, first, _ = dev.read()
    time.sleep(0.2)  # far longer than 16 blocks last
    indices = [dev.read()[1] for _ in range(40)]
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
        assert dev.read()[1] == 0
        dev.stop()
    assert not dev.streaming


def test_read_without_stream_is_an_error(dev):
    with pytest.raises(RuntimeError):
        dev.read()


def test_sample_rate_is_locked_while_streaming(dev):
    dev.start(BLOCK)
    with pytest.raises(RuntimeError):
        dev.set_sample_rate(10e6)
    dev.stop()
