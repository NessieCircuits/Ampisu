"""Channel and auxiliary-output control."""

from __future__ import annotations

from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from .instrument import Ampisu


class Channel:
    """One of the instrument's two independent power channels."""

    def __init__(self, instrument: "Ampisu", number: int):
        self._instrument = instrument
        self.number = number

    @property
    def voltage(self) -> float:
        """Voltage setpoint, in volts."""
        return self._instrument._query_float(f"SOUR{self.number}:VOLT?")

    @voltage.setter
    def voltage(self, value: float) -> None:
        self._instrument._write(f"SOUR{self.number}:VOLT {value}")

    @property
    def current_limit(self) -> float:
        """Current limit setpoint, in amps."""
        return self._instrument._query_float(f"SOUR{self.number}:CURR?")

    @current_limit.setter
    def current_limit(self, value: float) -> None:
        self._instrument._write(f"SOUR{self.number}:CURR {value}")

    @property
    def enabled(self) -> bool:
        """Whether the channel output is currently enabled."""
        return self._instrument._query_bool(f"OUTP{self.number}?")

    @enabled.setter
    def enabled(self, value: bool) -> None:
        self._instrument._write(f"OUTP{self.number} {'ON' if value else 'OFF'}")

    @property
    def mode(self) -> str:
        """Regulation mode: "CV" (constant voltage) or "CC" (in current limit)."""
        return self._instrument._query_line(f"OUTP{self.number}:MODE?")

    def measure_voltage(self) -> float:
        """Measured output voltage, in volts."""
        return self._instrument._query_float(f"MEAS{self.number}:VOLT?")

    def measure_current(self) -> float:
        """Measured output current, in amps."""
        return self._instrument._query_float(f"MEAS{self.number}:CURR?")

    def __repr__(self) -> str:
        return f"<Channel {self.number}>"


class AuxOutput:
    """The instrument's auxiliary DC/DC output (on/off only, no setpoints)."""

    def __init__(self, instrument: "Ampisu"):
        self._instrument = instrument

    @property
    def enabled(self) -> bool:
        """Whether the auxiliary output is currently enabled."""
        return self._instrument._query_bool("OUTP:AUX?")

    @enabled.setter
    def enabled(self, value: bool) -> None:
        self._instrument._write(f"OUTP:AUX {'ON' if value else 'OFF'}")

    def __repr__(self) -> str:
        return "<AuxOutput>"
