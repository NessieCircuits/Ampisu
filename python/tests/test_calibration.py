"""Calibration procedure tests against the simulated device and fixture."""

from __future__ import annotations

import pytest

from ampisu.cal import CalibrationError, CalibrationInterface, FixtureConfig, Tolerances, calibrate_channel, plan_points
from ampisu.cal.device import Line
from ampisu.cal.sim import NOMINAL, SimulatedAmpisu, SimulatedMeter, TrueChannel, default_channels


def quiet(_message: str) -> None:
    pass


def rig(channel: int, channels=None, load_ohm: float = 15.0):
    psu = SimulatedAmpisu(channels)
    psu.connect_load(channel, load_ohm)
    meter = SimulatedMeter(psu, channel=channel)
    return psu, meter


def fixture(**overrides) -> FixtureConfig:
    return FixtureConfig(settle_s=0.0, reading_interval_s=0.0, **overrides)


@pytest.mark.parametrize("channel", [1, 2])
def test_calibration_recovers_true_coefficients(channel):
    psu, meter = rig(channel)
    result = calibrate_channel(psu, meter, channel, fixture(), Tolerances(), log=quiet)

    assert result.passed and result.saved
    true = default_channels()[channel]
    fitted = result.fit.calibration
    assert fitted.vset.gain == pytest.approx(true.vset.gain, rel=1e-3)
    assert fitted.vset.offset == pytest.approx(true.vset.offset, abs=0.5)
    assert fitted.iset.gain == pytest.approx(true.iset.gain, rel=1e-3)
    assert fitted.vsense.gain == pytest.approx(true.vsense.gain, rel=2e-3)
    assert fitted.isense.gain == pytest.approx(true.isense.gain, rel=5e-3)
    # The fitted prereg term cancels the true common-mode error
    assert fitted.isense_prereg == pytest.approx(-true.isense_prereg, abs=5e-5)
    assert CalibrationInterface(psu).timestamp() > 0


def test_meter_zero_offset_is_removed():
    # Like the real 8845A's 10 A input: a steady offset of about -1.4 mA
    psu, meter = rig(2)
    meter.offset_a = -0.0014
    meter.offset_v = 0.00025
    result = calibrate_channel(psu, meter, 2, fixture(), Tolerances(), save=False, log=quiet)

    assert result.passed
    assert result.meter_zero.current == pytest.approx(-0.0014, abs=5e-6)
    true = default_channels()[2]
    assert result.fit.calibration.iset.offset == pytest.approx(true.iset.offset, abs=0.5)


def test_other_channel_coefficients_are_kept():
    psu, meter = rig(1)
    cal = CalibrationInterface(psu)
    with cal:
        custom = cal.get_calibration(2)
        custom.vsense = Line(custom.vsense.gain * 1.01, 0.002)
        cal.set_calibration(2, custom)

    calibrate_channel(psu, meter, 1, fixture(), Tolerances(), log=quiet)
    assert cal.get_calibration(2).vsense.offset == pytest.approx(0.002)


def test_failed_verification_restores_previous_and_does_not_save():
    psu, meter = rig(1)
    cal = CalibrationInterface(psu)
    before = cal.get_calibration(1)

    impossible = Tolerances(voltage_rel=0, voltage_abs=1e-7, current_rel=0, current_abs=1e-7)
    result = calibrate_channel(psu, meter, 1, fixture(), impossible, log=quiet)

    assert not result.passed and not result.saved
    assert cal.get_calibration(1) == before
    assert cal.timestamp() == 0
    assert not cal.active


def test_clipped_current_readings_are_excluded_from_fit():
    # Large negative common-mode error: the amplifier clips at small currents
    channels = default_channels()
    channels[1].isense_prereg = -0.004  # about -17 mA at the 4.2 V minimum prereg
    psu, meter = rig(1, channels)
    result = calibrate_channel(psu, meter, 1, fixture(), Tolerances(), save=False, log=quiet)

    clipped = [s for s in result.samples if s.adc_i <= 16]
    assert clipped, "test setup should produce clipped points"
    assert result.fit.points_used["isense"] == len([s for s in result.samples if s.valid]) - len(clipped)
    assert result.fit.calibration.isense_prereg == pytest.approx(0.004, abs=5e-5)


def test_wrong_load_resistance_is_detected():
    psu, meter = rig(1, load_ohm=33.0)
    with pytest.raises(CalibrationError, match="current wiring"):
        calibrate_channel(psu, meter, 1, fixture(load_ohm=15.0), Tolerances(), log=quiet)
    # Outputs off and calibration mode left after the failure
    assert not CalibrationInterface(psu).active


def test_plan_stays_within_current_cap():
    config = fixture()
    for point in plan_points(NOMINAL, config):
        if point.kind == "cc":
            assert NOMINAL.iset.inverse(point.idac) <= config.max_current + 1e-3
        else:
            assert NOMINAL.vset.inverse(point.vdac) / config.load_ohm <= config.max_current + 1e-3


def test_calibration_mode_blocks_normal_commands():
    psu, _ = rig(1)
    from ampisu.exceptions import AmpisuCommandError

    with CalibrationInterface(psu):
        with pytest.raises(AmpisuCommandError):
            psu.channel1.voltage = 1.0
