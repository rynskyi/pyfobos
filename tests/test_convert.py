import numpy as np
import pytest

import pyfobos

PACK = 4096
BLOCK = 2 * PACK
MID = 8192
FLAG_IQ = 0x8000
FLAG_ORDER = 0x4000


def raw_block(word0, word1, flags=0, blocks=1):
    """Interleave two word streams into a transfer and stamp its flag bits."""
    n = BLOCK * blocks
    raw = np.empty(2 * n, dtype=np.uint16)
    raw[0::2] = np.broadcast_to(word0, n)
    raw[1::2] = np.broadcast_to(word1, n)
    raw[0] |= flags
    raw[1] |= flags
    return raw


def plain():
    return pyfobos._Converter(dc_filter=False, iq_balance=False)


def test_word_one_is_i_and_full_scale_is_one():
    samples, flags = plain().convert(raw_block(MID + 4096, MID - 2048))
    assert flags == 0
    assert samples.dtype == np.complex64 and len(samples) == BLOCK
    assert np.allclose(samples.real, -0.25)
    assert np.allclose(samples.imag, 0.5)


def test_iq_flag_makes_word_zero_i():
    samples, flags = plain().convert(raw_block(MID + 4096, MID - 2048, FLAG_IQ))
    assert flags == FLAG_IQ
    assert np.allclose(samples.real, 0.5)
    assert np.allclose(samples.imag, -0.25)


def test_flag_bits_never_leak_into_samples():
    raw = raw_block(MID, MID)
    raw |= 0xC000  # as if every word carried both flags
    samples, _ = plain().convert(raw)
    assert np.allclose(samples, 0)


def test_order_flag_swaps_the_packs_of_each_pair():
    ramp = np.repeat(np.arange(4, dtype=np.uint16) * 1000 + MID, PACK)  # one value per pack
    straight, _ = plain().convert(raw_block(MID, ramp, blocks=2))
    swapped, flags = plain().convert(raw_block(MID, ramp, FLAG_ORDER, blocks=2))
    assert flags == FLAG_ORDER
    packs = lambda x: np.round(x.real[::PACK] * MID).astype(int).tolist()
    assert packs(straight) == [0, 1000, 2000, 3000]
    assert packs(swapped) == [1000, 0, 3000, 2000]


def test_explicit_order_overrides_the_flag():
    ramp = np.repeat(np.arange(4, dtype=np.uint16) * 1000 + MID, PACK)
    samples, _ = plain().convert(raw_block(MID, ramp, FLAG_ORDER, blocks=2), order=[3, 0, 1, 2])
    assert np.round(samples.real[::PACK] * MID).astype(int).tolist() == [3000, 0, 1000, 2000]
    with pytest.raises(ValueError):
        plain().convert(raw_block(MID, ramp, blocks=2), order=[0, 1])


def test_pack_size_follows_the_firmware():
    long_pack = 2 * PACK
    converter = pyfobos._Converter(pack_samples=long_pack, dc_filter=False, iq_balance=False)
    ramp = np.repeat(np.arange(2, dtype=np.uint16) * 1000 + MID, long_pack)
    swapped, _ = converter.convert(raw_block(MID, ramp, FLAG_ORDER, blocks=2))
    assert np.round(swapped.real[::long_pack] * MID).astype(int).tolist() == [1000, 0]
    with pytest.raises(ValueError):  # one pack is not a whole pair
        converter.convert(raw_block(MID, MID))


def test_dc_filter_removes_a_constant_offset():
    converter = pyfobos._Converter(dc_filter=True, iq_balance=False)
    raw = raw_block(MID + 300, MID - 500, blocks=4)
    samples, _ = converter.convert(raw)
    assert abs(samples[0]) > 0.03  # not yet tracked
    assert abs(samples[-1]) < 1e-3


def test_iq_balance_equalises_q_to_i():
    rng = np.random.default_rng(0)
    converter = pyfobos._Converter(dc_filter=False, iq_balance=True, balance_alpha=0.5)
    for _ in range(20):
        i = rng.normal(0, 800, BLOCK)
        q = rng.normal(0, 1000, BLOCK)  # Q rail 25 % hot
        raw = raw_block((q + MID).astype(np.uint16), (i + MID).astype(np.uint16))
        samples, _ = converter.convert(raw)
    assert samples.real.std() / samples.imag.std() == pytest.approx(1.0, abs=0.05)


def test_rejects_partial_transfer():
    with pytest.raises(ValueError):
        plain().convert(np.zeros(1000, dtype=np.uint16))
