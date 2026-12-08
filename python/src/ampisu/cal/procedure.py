"""
Calibration procedure: plan sweep points, acquire, fit, verify.

Fixture: a load resistor (default 15 ohm) on the channel output, with the
reference meter's ammeter in series on the low side and its voltmeter
across the output (see meter.Fluke8845A). Every point records the meter's
voltage and current plus the device's raw voltage/current ADC codes, so
each point feeds several fits:

- "cv" points sweep the voltage DAC with the current limit high: they fit
  vset (voltage -> DAC code) and the two sense paths.
- "cc" points sweep the current limit DAC with the voltage high, so the
  channel is in current limit: they fit iset and the sense paths.
- "prereg" points hold an operating point and step the preregulator: they
  separate the current sense's common-mode term (isense_prereg) from its
  gain, which a resistive load alone can't, since current and
  preregulator voltage would otherwise always rise together.

All points are planned from the nominal coefficients so that the load
current never exceeds max_current.
"""

from __future__ import annotations

import time
from dataclasses import asdict, dataclass, field
from typing import Callable, Dict, List, Optional

from .device import (
    ADC_MAX_CODE,
    CURRENT_MAX_A,
    DAC_MAX_CODE,
    PREREG_MAX_V,
    PREREG_MIN_V,
    VOLTAGE_MAX_V,
    CalibrationInterface,
    ChannelCalibration,
    Line,
    prereg_for,
)
from .meter import Meter


class CalibrationError(Exception):
    """The calibration could not be completed (fixture, wiring or fit problem)."""


@dataclass
class FixtureConfig:
    load_ohm: float = 15.0
    # Highest load current planned [A]. Points are planned from nominal
    # coefficients, so the actual current can be a few percent higher;
    # a reading more than 10 % above this aborts the run.
    max_current: float = 0.45
    max_voltage: float = 7.2  # highest CV calibration point [V]
    min_voltage: float = 0.3  # lowest CV calibration point [V]
    min_current: float = 0.01  # lowest current limit calibration point [A]
    cv_points: int = 12
    cc_points: int = 12
    prereg_steps: int = 5
    settle_s: float = 0.5
    # Readings are spread out in time because the current path carries
    # ripple that a single burst of ADC samples doesn't average out.
    adc_reads: int = 8  # raw ADC queries (16 samples each) averaged per point
    device_readings: int = 5  # MEAS? readings averaged per verification point
    reading_interval_s: float = 0.2  # spacing of device readings (firmware averages ~160 ms)
    adc_floor: float = 16  # current ADC codes at/below this count as clipped
    zero_readings: int = 5  # meter readings averaged for its zero offset
    zero_drift_limit: float = 0.3e-3  # max change of the meter's current zero during a channel [A]
    wiring_tolerance: float = 0.1  # meter current vs V/R on the first point


@dataclass
class Tolerances:
    """Verification limits: |error| <= gain_error * |value| + offset_error."""

    voltage_rel: float = 0.001
    voltage_abs: float = 0.005
    current_rel: float = 0.005
    current_abs: float = 0.001

    def voltage_ok(self, error: float, value: float) -> bool:
        return abs(error) <= self.voltage_rel * abs(value) + self.voltage_abs

    def current_ok(self, error: float, value: float) -> bool:
        return abs(error) <= self.current_rel * abs(value) + self.current_abs


@dataclass
class PlannedPoint:
    kind: str  # "cv", "cc" or "prereg"
    vdac: int
    idac: int
    prereg: float
    target: float  # intended output voltage (cv/prereg) or current (cc)


@dataclass
class Sample(PlannedPoint):
    adc_v: float = 0.0
    adc_i: float = 0.0
    meter_v: float = 0.0
    meter_i: float = 0.0
    valid: bool = True
    note: str = ""


@dataclass
class FitResult:
    calibration: ChannelCalibration
    residuals: Dict[str, Dict[str, float]]  # per path: rms/max in V or A
    points_used: Dict[str, int]


@dataclass
class VerifyRow:
    kind: str  # "cv" or "cc"
    setpoint: float
    meter_v: float
    meter_i: float
    measured_v: float
    measured_i: float
    errors: Dict[str, float]
    passed: bool


@dataclass
class MeterZero:
    """Meter readings with the channel output off, subtracted from all later readings."""

    voltage: float
    current: float


class ZeroedMeter:
    """A meter with its zero offset (readings with the output off) removed."""

    def __init__(self, meter: Meter, zero: MeterZero):
        self._meter = meter
        self.zero = zero

    def identify(self) -> str:
        return self._meter.identify()

    def measure_voltage(self) -> float:
        return self._meter.measure_voltage() - self.zero.voltage

    def measure_current(self) -> float:
        return self._meter.measure_current() - self.zero.current

    def close(self) -> None:
        self._meter.close()


def measure_meter_zero(meter: Meter, readings: int) -> MeterZero:
    voltage = sum(meter.measure_voltage() for _ in range(readings)) / readings
    current = sum(meter.measure_current() for _ in range(readings)) / readings
    return MeterZero(voltage, current)


@dataclass
class ChannelResult:
    channel: int
    previous: ChannelCalibration
    meter_zero: Optional[MeterZero] = None
    meter_zero_after: Optional[MeterZero] = None
    samples: List[Sample] = field(default_factory=list)
    fit: Optional[FitResult] = None
    verification: List[VerifyRow] = field(default_factory=list)
    passed: bool = False
    saved: bool = False

    def to_dict(self) -> dict:
        return asdict(self)


Log = Callable[[str], None]


def _linspace(start: float, stop: float, count: int) -> List[float]:
    if count < 2:
        return [start]
    step = (stop - start) / (count - 1)
    return [start + i * step for i in range(count)]


def _code(value: float) -> int:
    return int(min(max(round(value), 0), DAC_MAX_CODE))


def plan_points(nominal: ChannelCalibration, fixture: FixtureConfig) -> List[PlannedPoint]:
    r = fixture.load_ohm
    points: List[PlannedPoint] = []

    # CV: current limit at (nominal) maximum, voltage up to where V/R hits max_current
    v_top = min(fixture.max_voltage, fixture.max_current * r, VOLTAGE_MAX_V)
    if v_top <= fixture.min_voltage:
        raise CalibrationError(f"load of {r} ohm allows no CV points below {fixture.max_current} A")
    ilim_high = _code(nominal.iset(CURRENT_MAX_A))
    for v in _linspace(fixture.min_voltage, v_top, fixture.cv_points):
        points.append(PlannedPoint("cv", _code(nominal.vset(v)), ilim_high, prereg_for(v), v))

    # CC: voltage at maximum, current limit up to where I*R leaves voltage headroom
    v_high = VOLTAGE_MAX_V
    i_top = min(fixture.max_current, (v_high - 0.4) / r, CURRENT_MAX_A)
    if i_top <= fixture.min_current:
        raise CalibrationError(f"load of {r} ohm is too large to reach current limit")
    for i in _linspace(fixture.min_current, i_top, fixture.cc_points):
        points.append(PlannedPoint("cc", _code(nominal.vset(v_high)), _code(nominal.iset(i)), prereg_for(i * r), i))

    # Preregulator steps at two CV operating points
    for fraction in (0.2, 0.6):
        v = fixture.min_voltage + fraction * (v_top - fixture.min_voltage)
        for prereg in _linspace(prereg_for(v), PREREG_MAX_V, fixture.prereg_steps):
            points.append(PlannedPoint("prereg", _code(nominal.vset(v)), ilim_high, prereg, v))

    return points


def _classify(sample: Sample, nominal: ChannelCalibration) -> None:
    """Drop points not clearly in the intended regulation mode."""
    if sample.kind in ("cv", "prereg"):
        ilim = nominal.iset.inverse(sample.idac)
        if sample.meter_i > 0.95 * ilim:
            sample.valid, sample.note = False, "near current limit"
        elif abs(sample.meter_v - sample.target) > 0.1 * sample.target + 0.1:
            sample.valid, sample.note = False, "voltage far from target"
    else:
        vset = nominal.vset.inverse(sample.vdac)
        if sample.meter_v > vset - 0.3:
            sample.valid, sample.note = False, "not in current limit"
        elif abs(sample.meter_i - sample.target) > 0.1 * sample.target + 0.005:
            sample.valid, sample.note = False, "current far from target"


def _read_adc(cal: CalibrationInterface, channel: int, fixture: FixtureConfig):
    """Average raw voltage/current ADC codes over several spaced-out queries."""
    n = max(1, fixture.adc_reads)
    adc_v = adc_i = 0.0
    for k in range(n):
        if k:
            time.sleep(fixture.reading_interval_s / 4)
        adc_v += cal.read_voltage_adc(channel)
        adc_i += cal.read_current_adc(channel)
    return adc_v / n, adc_i / n


def acquire(
    cal: CalibrationInterface,
    meter: Meter,
    channel: int,
    nominal: ChannelCalibration,
    fixture: FixtureConfig,
    log: Log = print,
) -> List[Sample]:
    """Run the planned points (calibration mode must be active)."""
    points = plan_points(nominal, fixture)
    samples: List[Sample] = []
    for n, point in enumerate(points, 1):
        # Preregulator first, so the output never lacks headroom
        cal.set_prereg(channel, point.prereg)
        cal.set_current_dac(channel, point.idac)
        cal.set_voltage_dac(channel, point.vdac)
        time.sleep(fixture.settle_s)

        sample = Sample(**asdict(point))
        sample.adc_v, sample.adc_i = _read_adc(cal, channel, fixture)
        sample.meter_v = meter.measure_voltage()
        sample.meter_i = meter.measure_current()

        if sample.meter_i > 1.1 * fixture.max_current:
            cal.zero(channel)
            raise CalibrationError(
                f"load current {sample.meter_i * 1000:.1f} mA exceeds the {fixture.max_current * 1000:.0f} mA cap "
                "by more than 10 %: check --load-ohm"
            )
        if n == 1:
            _check_wiring(sample, fixture)
        _classify(sample, nominal)
        samples.append(sample)
        log(
            f"  [{n:2d}/{len(points)}] {point.kind:6s} {sample.meter_v:7.4f} V {sample.meter_i * 1000:8.3f} mA"
            f"  adc {sample.adc_v:7.1f} {sample.adc_i:7.1f}  prereg {point.prereg:4.2f} V"
            + (f"  (dropped: {sample.note})" if not sample.valid else "")
        )

    cal.zero(channel)
    return samples


def _check_wiring(sample: Sample, fixture: FixtureConfig) -> None:
    expected = sample.meter_v / fixture.load_ohm
    if sample.meter_v < 0.5 * sample.target:
        raise CalibrationError(
            f"meter reads {sample.meter_v:.3f} V at a {sample.target:.2f} V setpoint: "
            "check the voltage leads and that the fixture is on this channel"
        )
    if abs(sample.meter_i - expected) > fixture.wiring_tolerance * expected:
        raise CalibrationError(
            f"meter reads {sample.meter_i * 1000:.2f} mA, expected {expected * 1000:.2f} mA "
            f"({sample.meter_v:.3f} V / {fixture.load_ohm} ohm): check the current wiring, "
            "the meter's current input/range and --load-ohm"
        )


def _lstsq(rows: List[List[float]], y: List[float]):
    import numpy as np

    a = np.array(rows, dtype=float)
    b = np.array(y, dtype=float)
    coeffs, *_ = np.linalg.lstsq(a, b, rcond=None)
    residuals = b - a @ coeffs
    return coeffs, residuals


def _stats(residuals) -> Dict[str, float]:
    import numpy as np

    return {"rms": float(np.sqrt(np.mean(residuals**2))), "max": float(np.max(np.abs(residuals)))}


def fit(samples: List[Sample], fixture: FixtureConfig) -> FitResult:
    valid = [s for s in samples if s.valid]
    cv = [s for s in valid if s.kind in ("cv", "prereg")]
    cc = [s for s in valid if s.kind == "cc"]
    sense_i = [s for s in valid if fixture.adc_floor < s.adc_i < ADC_MAX_CODE - fixture.adc_floor]

    for name, group, minimum in (("CV", cv, 4), ("CC", cc, 4), ("current sense", sense_i, 6)):
        if len(group) < minimum:
            raise CalibrationError(f"only {len(group)} usable {name} points (need {minimum})")

    # vset: DAC code from measured voltage (residuals converted to volts)
    (g, o), res = _lstsq([[s.meter_v, 1] for s in cv], [s.vdac for s in cv])
    vset = Line(g, o)
    vset_res = _stats(res / g)

    (g, o), res = _lstsq([[s.meter_i, 1] for s in cc], [s.idac for s in cc])
    iset = Line(g, o)
    iset_res = _stats(res / g)

    (g, o), res = _lstsq([[s.adc_v, 1] for s in valid], [s.meter_v for s in valid])
    vsense = Line(g, o)
    vsense_res = _stats(res)

    (g, o, k), res = _lstsq([[s.adc_i, 1, s.prereg] for s in sense_i], [s.meter_i for s in sense_i])
    isense = Line(g, o)
    isense_res = _stats(res)

    return FitResult(
        calibration=ChannelCalibration(vset, iset, vsense, isense, float(k)),
        residuals={"vset_V": vset_res, "iset_A": iset_res, "vsense_V": vsense_res, "isense_A": isense_res},
        points_used={"vset": len(cv), "iset": len(cc), "vsense": len(valid), "isense": len(sense_i)},
    )


def verify(
    psu,
    meter: Meter,
    channel: int,
    fixture: FixtureConfig,
    tolerances: Tolerances,
    log: Log = print,
) -> List[VerifyRow]:
    """Check the active calibration through the normal SCPI commands."""
    ch = psu.channel(channel)
    r = fixture.load_ohm
    rows: List[VerifyRow] = []

    def measure_device():
        # The firmware averages over ~160 ms; space readings so each one
        # covers mostly new samples.
        n = max(1, fixture.device_readings)
        v = i = 0.0
        for k in range(n):
            if k:
                time.sleep(fixture.reading_interval_s)
            v += ch.measure_voltage()
            i += ch.measure_current()
        return v / n, i / n

    v_top = min(fixture.max_voltage, fixture.max_current * r * 0.98, VOLTAGE_MAX_V)
    cv_set = [v for v in (0.5, 1.0, 1.8, 3.3, 5.0, 7.0) if v <= v_top] + [v_top]
    i_top = min(fixture.max_current, (VOLTAGE_MAX_V - 0.4) / r, CURRENT_MAX_A)
    cc_set = [i for i in (0.02, 0.05, 0.1, 0.25, 0.4) if i <= i_top] + [i_top]

    try:
        ch.enabled = False
        ch.current_limit = CURRENT_MAX_A
        ch.voltage = cv_set[0]
        ch.enabled = True
        for v in cv_set:
            ch.voltage = v
            time.sleep(fixture.settle_s)
            mv, mi = meter.measure_voltage(), meter.measure_current()
            dv, di = measure_device()
            errors = {"set_V": mv - v, "meas_V": dv - mv, "meas_I": di - mi}
            ok = (
                tolerances.voltage_ok(errors["set_V"], v)
                and tolerances.voltage_ok(errors["meas_V"], mv)
                and tolerances.current_ok(errors["meas_I"], mi)
            )
            rows.append(VerifyRow("cv", v, mv, mi, dv, di, errors, ok))
            log(_format_row(rows[-1]))

        ch.voltage = VOLTAGE_MAX_V
        for i in cc_set:
            ch.current_limit = i
            time.sleep(fixture.settle_s)
            mv, mi = meter.measure_voltage(), meter.measure_current()
            dv, di = measure_device()
            errors = {"set_I": mi - i, "meas_V": dv - mv, "meas_I": di - mi}
            ok = (
                tolerances.current_ok(errors["set_I"], i)
                and tolerances.voltage_ok(errors["meas_V"], mv)
                and tolerances.current_ok(errors["meas_I"], mi)
            )
            rows.append(VerifyRow("cc", i, mv, mi, dv, di, errors, ok))
            log(_format_row(rows[-1]))
    finally:
        ch.enabled = False
    return rows


def _format_row(row: VerifyRow) -> str:
    unit = "V" if row.kind == "cv" else "A"
    errs = "  ".join(f"{name} {err * 1000:+7.2f} m{'V' if name.endswith('V') else 'A'}" for name, err in row.errors.items())
    return f"  {row.kind} {row.setpoint:6.3f} {unit}: meter {row.meter_v:7.4f} V {row.meter_i * 1000:8.3f} mA  {errs}  {'ok' if row.passed else 'FAIL'}"


def calibrate_channel(
    psu,
    meter: Meter,
    channel: int,
    fixture: FixtureConfig,
    tolerances: Tolerances,
    save: bool = True,
    log: Log = print,
) -> ChannelResult:
    """
    Calibrate one channel: sweep, fit, activate, verify, and (on pass) save.

    If anything fails, the previous coefficients are restored in RAM and
    nothing is saved; the stored calibration stays untouched.
    """
    cal = CalibrationInterface(psu)
    previous = {n: cal.get_calibration(n) for n in (1, 2)}
    result = ChannelResult(channel=channel, previous=previous[channel])

    try:
        with cal:
            # Plan from nominal values, independent of any old calibration.
            # load_defaults() affects both channels: put the other one back.
            cal.load_defaults()
            nominal = cal.get_calibration(channel)
            for n, prev in previous.items():
                cal.set_calibration(n, prev)

            # Meter zero, with this channel's output off
            cal.zero(channel)
            time.sleep(fixture.settle_s)
            result.meter_zero = measure_meter_zero(meter, fixture.zero_readings)
            log(
                f"CH{channel}: meter zero {result.meter_zero.voltage * 1000:+.4f} mV, "
                f"{result.meter_zero.current * 1000:+.4f} mA"
            )
            zeroed = ZeroedMeter(meter, result.meter_zero)

            log(f"CH{channel}: sweeping ({fixture.load_ohm} ohm load)")
            result.samples = acquire(cal, zeroed, channel, nominal, fixture, log)
            result.fit = fit(result.samples, fixture)
            _log_fit(result.fit, log)
            cal.set_calibration(channel, result.fit.calibration)

        log(f"CH{channel}: verifying")
        result.verification = verify(psu, zeroed, channel, fixture, tolerances, log)
        result.passed = all(row.passed for row in result.verification)

        # The zero must not have drifted, or the current results are off by the drift
        time.sleep(fixture.settle_s)
        result.meter_zero_after = measure_meter_zero(meter, fixture.zero_readings)
        drift = result.meter_zero_after.current - result.meter_zero.current
        log(f"CH{channel}: meter zero drift {drift * 1000:+.4f} mA")
        if abs(drift) > fixture.zero_drift_limit:
            log(f"CH{channel}: meter zero drifted by more than {fixture.zero_drift_limit * 1000:.2f} mA")
            result.passed = False

        if result.passed and save:
            with cal:
                cal.save()
            result.saved = True
    finally:
        if not result.passed:
            try:
                with cal:
                    cal.set_calibration(channel, previous[channel])
            except Exception as exc:  # don't mask the original failure
                log(f"CH{channel}: could not restore previous coefficients ({exc}); power-cycle to reload them")
    return result


def _log_fit(result: FitResult, log: Log) -> None:
    c = result.calibration
    log(f"  vset   {c.vset.gain:.6g} codes/V, {c.vset.offset:+.4g} codes")
    log(f"  iset   {c.iset.gain:.6g} codes/A, {c.iset.offset:+.4g} codes")
    log(f"  vsense {c.vsense.gain:.6g} V/code, {c.vsense.offset * 1000:+.3f} mV")
    log(
        f"  isense {c.isense.gain:.6g} A/code, {c.isense.offset * 1000:+.3f} mA, "
        f"{c.isense_prereg * 1000:+.4f} mA/V prereg"
    )
    for path, stats in result.residuals.items():
        scale, unit = (1000, "mV") if path.endswith("_V") else (1000, "mA")
        log(f"  residual {path[:-2]:6s} rms {stats['rms'] * scale:.3f} {unit}, max {stats['max'] * scale:.3f} {unit}")
