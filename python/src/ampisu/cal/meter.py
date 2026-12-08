"""Reference meters for calibration."""

from __future__ import annotations

import time
from typing import Optional, Protocol


class Meter(Protocol):
    """A meter wired to read the channel's output voltage and load current."""

    def identify(self) -> str: ...

    def measure_voltage(self) -> float: ...

    def measure_current(self) -> float: ...

    def close(self) -> None: ...


class Fluke8845A:
    """
    Fluke 8845A/8846A over VISA (RS-232, LAN or GPIB, via pyvisa).

    Both inputs stay wired; each reading switches the meter's function:

        Ampisu Out+ ──┬── load resistor ── A (10 A jack)
                      │                    COM ── Ampisu Out−
                      └── V-HI

    With the ammeter on the low side, V-HI to COM is exactly the output
    voltage. The default 1 A current range uses the 10 A jack.

    :param resource: VISA resource, e.g. "TCPIP::192.168.1.50::3490::SOCKET"
        (LAN, port 3490), "ASRL/dev/ttyUSB0::INSTR", "ASRL3::INSTR" (COM3)
        or "GPIB0::1::INSTR".
    :param baud_rate: For serial resources; must match the meter's setting.
    :param nplc: Integration time in power line cycles (higher = less noise).
    """

    def __init__(
        self,
        resource: str,
        voltage_range: float = 10.0,
        current_range: float = 1.0,
        nplc: float = 10,
        baud_rate: int = 9600,
        timeout_s: float = 10.0,
        visa_library: str = "",
    ):
        try:
            import pyvisa
        except ImportError as exc:
            raise ImportError("pyvisa is required for meter access: pip install ampisu[cal]") from exc

        self._voltage_range = voltage_range
        self._current_range = current_range
        self._nplc = nplc
        self._function: Optional[str] = None

        self._rm = pyvisa.ResourceManager(visa_library)
        kind = resource.upper()
        # Over RS-232 and LAN the meter refuses measurement commands while in
        # local mode (error 550); GPIB switches to remote via REN instead.
        self._needs_remote = not kind.startswith("GPIB")

        # The 8845A occasionally resets a fresh LAN connection; retry once.
        for attempt in (1, 2):
            try:
                self._inst = self._rm.open_resource(resource)
                self._inst.timeout = int(timeout_s * 1000)
                self._inst.write_termination = "\n"
                self._inst.read_termination = "\n"
                if kind.startswith("ASRL"):
                    self._inst.baud_rate = baud_rate
                if self._needs_remote:
                    self._write("SYST:REM")
                self._write("*RST")
                self._write("*CLS")
                self._check_error("initialization")
                break
            except (ConnectionError, pyvisa.errors.VisaIOError):
                if attempt == 2:
                    self._rm.close()
                    raise
                try:
                    self._inst.close()
                except Exception:
                    pass
                time.sleep(1.0)

    def _write(self, command: str) -> None:
        self._inst.write(command)

    def _query(self, command: str) -> str:
        return self._inst.query(command).strip()

    def _check_error(self, context: str) -> None:
        reply = self._query("SYST:ERR?")
        if not reply.startswith(("0,", "+0,")):
            raise RuntimeError(f"Fluke 8845A error after {context}: {reply}")

    def _select(self, function: str) -> None:
        if function == self._function:
            return
        if function == "volt":
            self._write(f"CONF:VOLT:DC {self._voltage_range}")
            self._write(f"VOLT:DC:NPLC {self._nplc}")
        else:
            self._write(f"CONF:CURR:DC {self._current_range}")
            self._write(f"CURR:DC:NPLC {self._nplc}")
        self._check_error(f"selecting {function}")
        self._function = function

    def identify(self) -> str:
        return self._query("*IDN?")

    def measure_voltage(self) -> float:
        self._select("volt")
        return float(self._query("READ?"))

    def measure_current(self) -> float:
        self._select("curr")
        return float(self._query("READ?"))

    def close(self) -> None:
        try:
            self._write("*RST")
            if self._needs_remote:
                self._write("SYST:LOC")  # give the front panel back
            self._inst.close()
        finally:
            self._rm.close()
