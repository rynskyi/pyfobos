import pytest

import pyfobos


def test_vendor_firmware_sends_short_packs_without_a_counter():
    for hw_major, version in ((3, "3.1.0"), (4, "4.2.0")):
        firmware = pyfobos.firmware_for(hw_major, version)
        assert firmware.extension == 0
        assert firmware.pack_samples == 4096
        assert not firmware.sample_counter


def test_live_control_limit_belongs_to_the_rev4_vendor_firmware():
    assert pyfobos.firmware_for(3, "3.1.0").max_live_control_rate is None
    assert pyfobos.firmware_for(4, "4.2.0").max_live_control_rate == 61e6
    assert pyfobos.firmware_for(4, "4.2.0x1").max_live_control_rate is None


def test_only_the_vendor_firmware_needs_a_pause_after_a_frequency_change():
    assert pyfobos.firmware_for(3, "3.1.0").tune_settle == 0.002
    assert pyfobos.firmware_for(4, "4.2.0").tune_settle == 0.002
    assert pyfobos.firmware_for(4, "4.2.0x1").tune_settle == 0


def test_extension_x1_counts_samples_in_long_packs():
    firmware = pyfobos.firmware_for(4, "4.2.0x1")
    assert firmware.extension == 1
    assert firmware.pack_samples == 8192
    assert firmware.sample_counter


@pytest.mark.parametrize("hw_major, version", [(4, "4.2.0x2"), (3, "3.1.0x1")])
def test_unknown_extension_is_refused(hw_major, version):
    with pytest.raises(pyfobos.UnsupportedError, match=version):
        pyfobos.firmware_for(hw_major, version)
