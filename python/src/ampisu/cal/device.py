"""Raw access to the Ampisu's CALibration SCPI subsystem."""

from __future__ import annotations

import time
from dataclasses import asdict, dataclass
from typing import TYPE_CHECKING, Optional

if TYPE_CHECKING:
    from ..instrument import Ampisu

# Firmware limits mirrored here for planning (see channel_manager.c)
PREREG_MIN_V = 4.2
PREREG_MAX_V = 9.5
PREREG_HEADROOM_V = 2.0
DAC_MAX_CODE = 4095
ADC_MAX_CODE = 4095
VOLTAGE_MAX_V = 7.5
CURRENT_MAX_A = 0.5


def prereg_for(output_voltage: float) -> float:
    """Preregulator voltage the firmware would use for an output voltage."""
    return min(max(output_voltage + PREREG_HEADROOM_V, PREREG_MIN_V), PREREG_MAX_V)


@dataclass
class Line:
    """y = gain * x + offset"""

    gain: float
    offset: float

    def __call__(self, x: float) -> float:
        return self.gain * x + self.offset

    def inverse(self, y: float) -> float:
        return (y - self.offset) / self.gain


@dataclass
class ChannelCalibration:
    """A channel's calibration, as stored in the device (see firmware cal.h).

    - vset:   output voltage [V]  -> voltage DAC code
    - iset:   current limit [A]   -> current limit DAC code
    - vsense: voltage ADC code    -> output voltage [V]
    - isense: current ADC code    -> output current [A], plus
      isense_prereg [A/V] times the commanded preregulator voltage
    """

    vset: Line
    iset: Line
    vsense: Line
    isense: Line
    isense_prereg: float = 0.0

    def current(self, adc_code: float, prereg_v: float) -> float:
        return self.isense(adc_code) + self.isense_prereg * prereg_v

    def to_dict(self) -> dict:
        return asdict(self)


def _parse_floats(reply: str, count: int) -> list:
    values = [float(v) for v in reply.split(",")]
    if len(values) != count:
        raise ValueError(f"expected {count} values, got {reply!r}")
    return values


class CalibrationInterface:
    """
    Raw DAC/ADC/preregulator access and coefficient storage of one Ampisu.

    While calibration mode is active, both outputs are off and the normal
    SOURce/OUTPut commands are rejected; the DACs are driven only through
    this interface. Use as a context manager to guarantee leaving
    calibration mode (which also zeroes the DACs)::

        with CalibrationInterface(psu) as cal:
            cal.set_prereg(1, 5.0)
            cal.set_voltage_dac(1, 1600)
    """

    def __init__(self, psu: "Ampisu"):
        self._psu = psu

    # --- mode -------------------------------------------------------

    @property
    def active(self) -> bool:
        return self._psu._query_bool("CAL:STAT?")

    def enter(self) -> None:
        self._psu._write("CAL:STAT ON")

    def exit(self) -> None:
        self._psu._write("CAL:STAT OFF")

    def __enter__(self) -> "CalibrationInterface":
        self.enter()
        return self

    def __exit__(self, *exc_info) -> None:
        self.exit()

    # --- raw access (calibration mode only) -----------------------

    def set_voltage_dac(self, channel: int, code: int) -> None:
        self._psu._write(f"CAL{channel}:DAC:VOLT {int(code)}")

    def set_current_dac(self, channel: int, code: int) -> None:
        self._psu._write(f"CAL{channel}:DAC:CURR {int(code)}")

    def set_prereg(self, channel: int, voltage: float) -> None:
        self._psu._write(f"CAL{channel}:PRER {voltage:.4f}")

    def prereg(self, channel: int) -> float:
        return self._psu._query_float(f"CAL{channel}:PRER?")

    def read_voltage_adc(self, channel: int) -> float:
        """Averaged raw voltage ADC code."""
        return self._psu._query_float(f"CAL{channel}:ADC:VOLT?")

    def read_current_adc(self, channel: int) -> float:
        """Averaged raw current ADC code."""
        return self._psu._query_float(f"CAL{channel}:ADC:CURR?")

    def zero(self, channel: int) -> None:
        self.set_voltage_dac(channel, 0)
        self.set_current_dac(channel, 0)
        self.set_prereg(channel, PREREG_MIN_V)

    # --- coefficients -----------------------------------------------

    def get_calibration(self, channel: int) -> ChannelCalibration:
        q = self._psu._query_line
        vset = Line(*_parse_floats(q(f"CAL{channel}:VSET?"), 2))
        iset = Line(*_parse_floats(q(f"CAL{channel}:ISET?"), 2))
        vsense = Line(*_parse_floats(q(f"CAL{channel}:VSEN?"), 2))
        gain, offset, prereg = _parse_floats(q(f"CAL{channel}:ISEN?"), 3)
        return ChannelCalibration(vset, iset, vsense, Line(gain, offset), prereg)

    def set_calibration(self, channel: int, cal: ChannelCalibration) -> None:
        """Make a calibration active (RAM only; see save()). Calibration mode only."""
        w = self._psu._write
        w(f"CAL{channel}:VSET {cal.vset.gain:.9g},{cal.vset.offset:.9g}")
        w(f"CAL{channel}:ISET {cal.iset.gain:.9g},{cal.iset.offset:.9g}")
        w(f"CAL{channel}:VSEN {cal.vsense.gain:.9g},{cal.vsense.offset:.9g}")
        w(f"CAL{channel}:ISEN {cal.isense.gain:.9g},{cal.isense.offset:.9g},{cal.isense_prereg:.9g}")

    def load_defaults(self) -> None:
        """Make the nominal (uncalibrated) coefficients active (RAM only)."""
        self._psu._write("CAL:DEF")

    def save(self, timestamp: Optional[int] = None) -> None:
        """Persist the active coefficients of both channels to flash."""
        if timestamp is None:
            timestamp = int(time.time())
        self._psu._write(f"CAL:SAVE {int(timestamp)}")

    def timestamp(self) -> int:
        """Unix time of the stored calibration, 0 if the device is uncalibrated."""
        return int(self._psu._query_line("CAL:DATE?"))
