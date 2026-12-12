"""The Ampisu instrument driver."""

from __future__ import annotations

import threading
from typing import Optional, Tuple

import serial
from serial.tools import list_ports

from .channel import AuxOutput, Channel
from .discovery import discover_port
from .exceptions import AmpisuCommandError, AmpisuTimeoutError
from .power_on import PowerOnState


class Ampisu:
    """
    Driver for the Ampisu programmable power supply, talking SCPI over its
    dedicated USB-serial control interface.

    Example::

        with Ampisu() as psu:
            psu.channel1.voltage = 3.3
            psu.channel1.enabled = True
            print(psu.channel1.measure_voltage())
    """

    def __init__(self, port: Optional[str] = None, baudrate: int = 115200, timeout: float = 1.0):
        """
        :param port: Serial port to connect to (e.g. "/dev/ttyACM2" or
            "COM5"). If None, the device is auto-detected.
        :param baudrate: Baud rate to configure (the underlying transport is
            a virtual USB-CDC serial port, which ignores this, but it's set
            for host-side consistency).
        :param timeout: Read timeout, in seconds, for each command's reply.
        """
        if port is None:
            port = discover_port(probe_timeout=min(timeout, 0.5))

        self._serial = serial.Serial(port, baudrate=baudrate, timeout=timeout, write_timeout=timeout)
        self._lock = threading.Lock()

        self.channel1 = Channel(self, 1)
        self.channel2 = Channel(self, 2)
        self.channels: Tuple[Channel, Channel] = (self.channel1, self.channel2)
        self.aux = AuxOutput(self)

    def channel(self, number: int) -> Channel:
        """Get a channel by its 1-indexed number (1 or 2)."""
        if number == 1:
            return self.channel1
        if number == 2:
            return self.channel2
        raise ValueError(f"invalid channel number: {number} (must be 1 or 2)")

    def idn(self) -> str:
        """Return the instrument's *IDN? identification string."""
        return self._query_line("*IDN?")

    @property
    def port(self) -> str:
        """The serial port this instrument is connected on."""
        return self._serial.port

    @property
    def serial_number(self) -> Optional[str]:
        """The device's USB serial number (unique per unit), if the OS reports it."""
        for info in list_ports.comports():
            if info.device == self._serial.port:
                return info.serial_number
        return None

    def reset(self) -> None:
        """Reset the instrument: disable both channels and aux, clear setpoints."""
        self._write("*RST")

    @property
    def power_on_state(self) -> PowerOnState:
        """What the device does at power-up (stored in flash).

        If enabled, the channels power up with the stored setpoints and
        switched on or off as stored, so the device can run standalone on a
        USB-C supply. On
        sources advertising less than 1.5 A, the setpoints are loaded but
        outputs stay off.
        """
        return PowerOnState.parse(self._query_line("SYST:PON?"))

    @power_on_state.setter
    def power_on_state(self, state: PowerOnState) -> None:
        self._write(state.to_command())

    def clear(self) -> None:
        """Clear the instrument's error queue."""
        self._serial_write("*CLS")

    def last_error(self) -> Tuple[int, str]:
        """Pop the instrument's last error as (code, message); (0, "No error") if none."""
        line = self._query_line("SYST:ERR?")
        code_str, _, rest = line.partition(",")
        return int(code_str), rest.strip().strip('"')

    def close(self) -> None:
        """Close the underlying serial connection.

        Closes in a background thread: if a previous write was left
        undrained (e.g. `port` was pointed at the wrong interface), close()
        can otherwise block for tens of seconds at the OS/USB level.
        """
        threading.Thread(target=self._serial.close, daemon=True).start()

    def __enter__(self) -> "Ampisu":
        return self

    def __exit__(self, *exc_info) -> None:
        self.close()

    def __repr__(self) -> str:
        return f"<Ampisu port={self._serial.port!r}>"

    # --- low-level SCPI transport -----------------------------------

    def _serial_write(self, command: str) -> None:
        with self._lock:
            try:
                self._serial.write((command + "\n").encode("ascii"))
            except serial.SerialTimeoutException as exc:
                raise AmpisuTimeoutError(f"timed out sending {command!r} (wrong port?)") from exc

    def _query_line(self, command: str) -> str:
        with self._lock:
            self._serial.reset_input_buffer()
            try:
                self._serial.write((command + "\n").encode("ascii"))
            except serial.SerialTimeoutException as exc:
                raise AmpisuTimeoutError(f"timed out sending {command!r} (wrong port?)") from exc
            line = self._serial.readline()

        if not line:
            raise AmpisuTimeoutError(f"no response to {command!r}")
        return line.decode("ascii", errors="replace").strip()

    def _query_float(self, command: str) -> float:
        return float(self._query_line(command))

    def _query_bool(self, command: str) -> bool:
        return self._query_line(command) != "0"

    def _write(self, command: str) -> None:
        """Send a command that produces no reply, then raise if it errored.

        Real SCPI commands don't reply synchronously; this checks the error
        queue immediately afterward so Python callers get an exception
        instead of a silently ignored failure.
        """
        self._serial_write(command)
        code, message = self.last_error()
        if code != 0:
            raise AmpisuCommandError(command, code, message)
