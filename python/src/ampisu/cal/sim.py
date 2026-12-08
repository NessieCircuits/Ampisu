"""
Simulated Ampisu + fixture + meter, for testing the calibration flow
without hardware (ampisu-calibrate --simulate, and the test suite).

The simulation works at the SCPI level, so the real CalibrationInterface and
Channel classes run on top of it unchanged. Each channel has "true" analog
errors; the firmware side applies whatever coefficients are active, exactly
like cal.c, so a correct fit makes the simulated outputs and readings
accurate.
"""

from __future__ import annotations

import random
import re
from dataclasses import dataclass, field
from typing import Dict, List, Optional

from ..channel import Channel
from .device import ADC_MAX_CODE, DAC_MAX_CODE, PREREG_MAX_V, PREREG_MIN_V, ChannelCalibration, Line, prereg_for

ADC_VREF_V = 3.3
NOMINAL = ChannelCalibration(
    vset=Line(390 / 900 / 3.3 * 4095, 0.0),
    iset=Line(6.49 / 3.3 * 4095, 0.0),
    vsense=Line(ADC_VREF_V / 4096 / (390 / 900), 0.0),
    isense=Line(ADC_VREF_V / 4096 / (78.7 / 12.1), 0.0),
    isense_prereg=0.0,
)


@dataclass
class TrueChannel:
    """Actual analog behaviour of one simulated channel."""

    vset: Line  # true volts -> DAC code
    iset: Line  # true amps -> DAC code
    vsense: Line  # ADC code -> true volts
    isense: Line  # ADC code -> true amps (before the common-mode term)
    isense_prereg: float  # A/V common-mode error added to the reading
    bias_a: float = 0.0001  # current through the shunt that doesn't reach the output
    dropout_v: float = 0.6
    adc_noise: float = 0.4  # codes (rms)


def default_channels() -> Dict[int, TrueChannel]:
    """CH1 mimics the prototype: negative common-mode error that clips small currents."""
    return {
        1: TrueChannel(
            vset=Line(NOMINAL.vset.gain * 1.012, 6.0),
            iset=Line(NOMINAL.iset.gain * 0.985, -9.0),
            vsense=Line(NOMINAL.vsense.gain * 0.993, 0.004),
            isense=Line(NOMINAL.isense.gain * 1.02, 0.0),
            isense_prereg=-0.0012,
        ),
        2: TrueChannel(
            vset=Line(NOMINAL.vset.gain * 0.991, -4.0),
            iset=Line(NOMINAL.iset.gain * 1.008, 5.0),
            vsense=Line(NOMINAL.vsense.gain * 1.006, -0.003),
            isense=Line(NOMINAL.isense.gain * 0.985, 0.0002),
            isense_prereg=0.00146,
        ),
    }


@dataclass
class _ChannelState:
    true: TrueChannel
    active: ChannelCalibration
    vdac: int = 0
    idac: int = 0
    prereg: float = PREREG_MIN_V
    enabled: bool = False
    v_setpoint: float = 0.0
    i_setpoint: float = 0.0
    load_ohm: Optional[float] = None  # None: open circuit


class SimulatedAmpisu:
    """Drop-in stand-in for ampisu.Ampisu, backed by a physics model."""

    def __init__(self, channels: Optional[Dict[int, TrueChannel]] = None, seed: int = 1):
        channels = channels or default_channels()
        self._rng = random.Random(seed)
        self._ch = {n: _ChannelState(true=t, active=_copy(NOMINAL)) for n, t in channels.items()}
        self._stored = {n: _copy(NOMINAL) for n in self._ch}
        self._stored_timestamp = 0
        self._cal_mode = False
        self._error = (0, "No error")
        self.channel1 = Channel(self, 1)
        self.channel2 = Channel(self, 2)
        self.port = "simulated"

    # --- fixture ----------------------------------------------------

    def connect_load(self, channel: int, load_ohm: Optional[float]) -> None:
        for n, state in self._ch.items():
            state.load_ohm = load_ohm if n == channel else None

    def output(self, channel: int):
        """True (voltage, load current, shunt current) of a channel."""
        s = self._ch[channel]
        t = s.true
        v_target = max(t.vset.inverse(s.vdac), 0.0)
        v_target = min(v_target, s.prereg - t.dropout_v)
        i_limit = max(t.iset.inverse(s.idac), 0.0)
        if s.load_ohm is None:
            v, i = v_target, 0.0
        elif v_target / s.load_ohm > i_limit:
            i = i_limit
            v = i * s.load_ohm
        else:
            v = v_target
            i = v / s.load_ohm
        shunt = i + (t.bias_a if v > 0 else 0.0)
        return v, i, shunt

    def _adc(self, channel: int, current: bool) -> float:
        s = self._ch[channel]
        t = s.true
        v, _, shunt = self.output(channel)
        if current:
            code = t.isense.inverse(shunt + t.isense_prereg * s.prereg)
        else:
            code = t.vsense.inverse(v)
        code += self._rng.gauss(0, t.adc_noise)
        return float(min(max(round(code), 0), ADC_MAX_CODE))

    # --- firmware emulation ------------------------------------------

    def _apply_normal(self, n: int) -> None:
        s = self._ch[n]
        s.prereg = prereg_for(s.v_setpoint)
        if s.enabled:
            s.vdac = _dac(s.active.vset(s.v_setpoint))
            s.idac = _dac(s.active.iset(s.i_setpoint))
        else:
            s.vdac = s.idac = 0

    def _measure(self, n: int, current: bool) -> float:
        s = self._ch[n]
        if not s.enabled:
            return 0.0
        code = self._adc(n, current)
        return s.active.current(code, s.prereg) if current else s.active.vsense(code)

    def _mode(self, n: int) -> str:
        s = self._ch[n]
        v, i, _ = self.output(n)
        return "CC" if s.enabled and s.i_setpoint > 0 and v < s.v_setpoint - 0.05 else "CV"

    # --- SCPI ---------------------------------------------------------

    def _set_error(self, code: int, message: str) -> None:
        self._error = (code, message)

    def _execute(self, line: str) -> Optional[str]:
        header, _, arg = line.strip().partition(" ")
        h = header.upper()
        arg = arg.strip()

        if h == "*IDN?":
            return "Nessie Circuits,Ampisu,SIM,0.1"
        if h == "*RST":
            self._cal_mode = False
            for n in self._ch:
                self._ch[n].enabled = False
                self._ch[n].v_setpoint = self._ch[n].i_setpoint = 0.0
                self._apply_normal(n)
            return None
        if h == "SYST:ERR?":
            code, msg = self._error
            self._error = (0, "No error")
            return f'{code},"{msg}"'

        m = re.fullmatch(r"(SOUR|OUTP|MEAS|CAL)(\d?):?(.*)", h)
        if not m:
            return self._set_error(-113, "Undefined header")
        root, num, rest = m.group(1), m.group(2), m.group(3)
        n = int(num) if num else None

        if root == "CAL":
            return self._cal(n, rest, arg)
        if n not in self._ch:
            return self._set_error(-109, "Missing or invalid channel index")
        s = self._ch[n]
        if root == "MEAS":
            return f"{self._measure(n, rest.startswith('CURR')):.4f}"
        if root == "OUTP" and rest == "MODE?":
            return self._mode(n)
        if root == "OUTP" and rest == "?":
            return "1" if s.enabled else "0"
        if root == "SOUR" and rest.endswith("?"):
            return f"{s.v_setpoint if rest.startswith('VOLT') else s.i_setpoint:.3f}"
        if self._cal_mode:
            return self._set_error(-221, "Settings conflict: calibration mode")
        if root == "OUTP":
            s.enabled = arg.upper() in ("ON", "1")
        elif rest.startswith("VOLT"):
            s.v_setpoint = float(arg)
        else:
            s.i_setpoint = float(arg)
        self._apply_normal(n)
        return None

    def _cal(self, n: Optional[int], rest: str, arg: str) -> Optional[str]:
        query = rest.endswith("?")
        rest = rest.rstrip("?")
        if n is None:
            if rest == "STAT":
                if query:
                    return "1" if self._cal_mode else "0"
                self._cal_mode = arg.upper() in ("ON", "1")
                for k, s in self._ch.items():
                    s.enabled = False
                    s.vdac = s.idac = 0
                    s.prereg = prereg_for(s.v_setpoint)
                return None
            if rest == "DATE":
                return str(self._stored_timestamp)
            if not self._cal_mode:
                return self._set_error(-221, "Settings conflict: CAL:STAT OFF")
            if rest == "SAVE":
                self._stored = {k: _copy(s.active) for k, s in self._ch.items()}
                self._stored_timestamp = int(arg)
            elif rest == "DEF":
                for s in self._ch.values():
                    s.active = _copy(NOMINAL)
            return None

        s = self._ch[n]
        if rest == "PRER" and query:
            return f"{s.prereg:.3f}"
        names = {"VSET": "vset", "ISET": "iset", "VSEN": "vsense", "ISEN": "isense"}
        if query and rest in names:
            line = getattr(s.active, names[rest])
            values = [line.gain, line.offset] + ([s.active.isense_prereg] if rest == "ISEN" else [])
            return ",".join(f"{v:.7g}" for v in values)
        if rest.startswith("ADC:") and query:
            if not self._cal_mode:
                return self._set_error(-221, "Settings conflict: CAL:STAT OFF")
            return f"{self._adc(n, rest.endswith('CURR')):.2f}"
        if not self._cal_mode:
            return self._set_error(-221, "Settings conflict: CAL:STAT OFF")
        if rest == "DAC:VOLT":
            s.vdac = int(arg)
        elif rest == "DAC:CURR":
            s.idac = int(arg)
        elif rest == "PRER":
            value = float(arg)
            if not PREREG_MIN_V <= value <= PREREG_MAX_V:
                return self._set_error(-222, "Data out of range")
            s.prereg = value
        elif rest in names:
            values = [float(v) for v in arg.split(",")]
            setattr(s.active, names[rest], Line(values[0], values[1]))
            if rest == "ISEN":
                s.active.isense_prereg = values[2]
        else:
            return self._set_error(-113, "Undefined header")
        return None

    # --- Ampisu-compatible transport ---------------------------------

    def _query_line(self, command: str) -> str:
        reply = self._execute(command)
        if reply is None:
            raise RuntimeError(f"simulated device gave no reply to {command!r}")
        return reply

    def _query_float(self, command: str) -> float:
        return float(self._query_line(command))

    def _query_bool(self, command: str) -> bool:
        return self._query_line(command) != "0"

    def _write(self, command: str) -> None:
        from ..exceptions import AmpisuCommandError

        self._execute(command)
        code, message = self._error
        self._error = (0, "No error")
        if code != 0:
            raise AmpisuCommandError(command, code, message)

    def channel(self, number: int) -> Channel:
        return self.channel1 if number == 1 else self.channel2

    def idn(self) -> str:
        return self._query_line("*IDN?")

    def reset(self) -> None:
        self._write("*RST")

    @property
    def serial_number(self) -> str:
        return "SIMULATED"

    def close(self) -> None:
        pass


@dataclass
class SimulatedMeter:
    """Ideal-ish meter on whichever channel the simulated load is connected to."""

    sim: SimulatedAmpisu
    channel: int = 1
    noise_v: float = 20e-6
    noise_a: float = 2e-6
    offset_v: float = 0.0
    offset_a: float = 0.0
    _rng: random.Random = field(default_factory=lambda: random.Random(2))

    def identify(self) -> str:
        return "SIMULATED,METER,0,0"

    def measure_voltage(self) -> float:
        v, _, _ = self.sim.output(self.channel)
        return v + self.offset_v + self._rng.gauss(0, self.noise_v)

    def measure_current(self) -> float:
        _, i, _ = self.sim.output(self.channel)
        return i + self.offset_a + self._rng.gauss(0, self.noise_a)

    def close(self) -> None:
        pass


def _copy(cal: ChannelCalibration) -> ChannelCalibration:
    return ChannelCalibration(
        Line(cal.vset.gain, cal.vset.offset),
        Line(cal.iset.gain, cal.iset.offset),
        Line(cal.vsense.gain, cal.vsense.offset),
        Line(cal.isense.gain, cal.isense.offset),
        cal.isense_prereg,
    )


def _dac(value: float) -> int:
    return int(min(max(round(value), 0), DAC_MAX_CODE))
