import pytest

import pyfobos


def test_rev4_takes_any_rate_in_range():
    limits = pyfobos.limits_for(4)
    assert limits.sample_rates == ()
    limits.check_sample_rate(30.72e6)
    with pytest.raises(pyfobos.UnsupportedError, match="8..64"):
        limits.check_sample_rate(80e6)


def test_rev3_takes_listed_rates_only():
    limits = pyfobos.limits_for(3)
    assert 25e6 in limits.sample_rates
    limits.check_sample_rate(25e6)
    with pytest.raises(pyfobos.UnsupportedError, match="30.72"):
        limits.check_sample_rate(30.72e6)


def test_frequency_range_follows_revision():
    assert pyfobos.limits_for(3).max_freq == 6e9
    assert pyfobos.limits_for(4).max_freq == 8.8e9
    pyfobos.limits_for(4).check_frequency(7e9)
    with pytest.raises(pyfobos.UnsupportedError):
        pyfobos.limits_for(3).check_frequency(7e9)


def test_live_control_limit():
    assert pyfobos.limits_for(3).max_live_control_rate is None
    assert pyfobos.limits_for(4).max_live_control_rate == 61e6


@pytest.mark.parametrize("hw_major", [3, 4])
def test_gain_steps(hw_major):
    limits = pyfobos.limits_for(hw_major)
    assert limits.lna_gains == (0, 16, 33)
    assert (limits.vga_gain_min, limits.vga_gain_max, limits.vga_gain_step) == (0, 62, 2)


def test_rev2_shares_rev3_limits_and_unknown_is_refused():
    assert pyfobos.limits_for(2).hw_major == 3
    with pytest.raises(pyfobos.UnsupportedError):
        pyfobos.limits_for(9)


def test_errors_form_one_family():
    assert issubclass(pyfobos.NotFoundError, pyfobos.Error)
    assert issubclass(pyfobos.UnsupportedError, pyfobos.Error)
    assert issubclass(pyfobos.ControlTimeoutError, pyfobos.DeviceError)
    assert issubclass(pyfobos.DeviceError, pyfobos.Error)
