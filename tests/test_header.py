"""Counter header of the extended firmware, against an encoder written here."""

import numpy as np

import pyfobos

PACK = 8192
MID = 8192


def crc8(data: bytes) -> int:
    crc = 0
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = ((crc << 1) ^ 0x07) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc


def pack(slot, tune=0, retuning=False, faults=0, value=MID):
    """One raw pack of constant samples with a header."""
    body = bytes([0xC1]) + slot.to_bytes(5, "little") + bytes([tune, int(retuning) | faults << 1])
    header = body + bytes([crc8(body)])
    raw = np.full(2 * PACK, value, dtype=np.uint16)
    for i in range(36):
        raw[2 + i] |= ((header[i >> 2] >> ((i & 3) * 2)) & 3) << 14
    return raw


def transfer(*packs):
    return np.concatenate(packs)


def test_packs_in_order():
    first, end, contiguous, order, *_ = pyfobos._read_headers(
        transfer(pack(1000), pack(1001), pack(1002), pack(1003))
    )
    assert (first, end, contiguous, order) == (1000, 1004, True, (0, 1, 2, 3))


def test_swapped_pairs_are_put_back():
    first, end, contiguous, order, *_ = pyfobos._read_headers(
        transfer(pack(11), pack(10), pack(13), pack(12))
    )
    assert (first, end, contiguous, order) == (10, 14, True, (1, 0, 3, 2))


def test_slot_uses_all_forty_bits():
    slot = (1 << 40) - 2
    first, end, contiguous, *_ = pyfobos._read_headers(transfer(pack(slot), pack(slot + 1)))
    assert (first, end, contiguous) == (slot, slot + 2, True)


def test_a_gap_inside_the_transfer_is_reported():
    first, end, contiguous, order, *_ = pyfobos._read_headers(
        transfer(pack(10), pack(11), pack(40), pack(41))
    )
    assert (first, end, contiguous, order) == (10, 42, False, ())


def test_a_repeated_slot_is_not_contiguous():
    _, _, contiguous, *_ = pyfobos._read_headers(transfer(pack(10), pack(10), pack(13), pack(12)))
    assert not contiguous


def test_retune_count_and_marker():
    *_, first_tune, last_tune, retuning, faults = pyfobos._read_headers(
        transfer(pack(11, tune=7), pack(10, tune=7))
    )
    assert (first_tune, last_tune, retuning, faults) == (7, 7, False, 0)

    *_, retuning, _ = pyfobos._read_headers(transfer(pack(10, tune=7, retuning=True), pack(11, tune=7)))
    assert retuning

    # The count changing inside the transfer means a retune ended there.
    *_, first_tune, last_tune, retuning, _ = pyfobos._read_headers(
        transfer(pack(11, tune=0), pack(10, tune=255))
    )
    assert (first_tune, last_tune, retuning) == (255, 0, True)


def test_highest_fault_count_is_reported():
    *_, faults = pyfobos._read_headers(transfer(pack(10), pack(11, faults=3)))
    assert faults == 3


def test_damaged_or_missing_header_is_refused():
    good = transfer(pack(10), pack(11))
    assert pyfobos._read_headers(good) is not None

    flipped = good.copy()
    flipped[5] ^= 0x4000  # one header bit
    assert pyfobos._read_headers(flipped) is None

    plain = np.full(4 * PACK, MID, dtype=np.uint16)  # vendor firmware: no header
    assert pyfobos._read_headers(plain) is None


def test_header_bits_never_reach_the_samples():
    raw = transfer(pack(11, value=MID + 1000), pack(10, value=MID - 1000))
    *_, order, _, _, _, _ = pyfobos._read_headers(raw)
    converter = pyfobos._Converter(pack_samples=PACK, dc_filter=False, iq_balance=False)
    samples, _ = converter.convert(raw, order=list(order))
    assert np.allclose(samples[:PACK], complex(-1000, -1000) / MID)
    assert np.allclose(samples[PACK:], complex(1000, 1000) / MID)
