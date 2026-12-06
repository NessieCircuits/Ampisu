"""Auto-discovery of the Ampisu SCPI serial port."""

from __future__ import annotations

import threading
from typing import List

import serial
from serial.tools import list_ports

from .exceptions import AmpisuNotFoundError

VID = 0x2FE3
PID = 0x000A
IDN_PREFIX = b"Nessie Circuits,Ampisu"


def _candidate_ports() -> List[str]:
    """Serial ports matching the instrument's USB VID:PID, SCPI-labeled ones first."""
    matches = [p for p in list_ports.comports() if p.vid == VID and p.pid == PID]
    matches.sort(key=lambda p: 0 if p.interface and "scpi" in p.interface.lower() else 1)
    return [p.device for p in matches]


def _close_in_background(ser: serial.Serial) -> None:
    """Close a port without blocking the caller on it.

    A write to a port whose other side never drains it (e.g. this device's
    log-only console UART, which a misidentified candidate here might be)
    can leave the OS with an outstanding USB transfer that close() then
    blocks on draining - tens of seconds, in practice, on Linux. That cost
    is harmless in the background; it is not acceptable to pay inline
    during discovery.
    """
    threading.Thread(target=ser.close, daemon=True).start()


def _looks_like_ampisu(port: str, probe_timeout: float) -> bool:
    """Open `port` and check whether it answers *IDN? as an Ampisu SCPI interface.

    The device exposes two CDC-ACM ports (console/log and SCPI); only the
    SCPI one replies to anything. Probing by protocol, rather than trusting
    the USB interface label alone, works even on platforms/drivers that
    don't surface that label.
    """
    try:
        ser = serial.Serial(port, baudrate=115200, timeout=probe_timeout, write_timeout=probe_timeout)
    except (serial.SerialException, OSError):
        return False

    try:
        ser.reset_input_buffer()
        ser.write(b"*IDN?\n")
        reply = ser.readline()
        return reply.startswith(IDN_PREFIX)
    except (serial.SerialException, OSError):
        return False
    finally:
        _close_in_background(ser)


def discover_port(probe_timeout: float = 0.3) -> str:
    """Find the serial port of the first connected Ampisu's SCPI interface.

    :param probe_timeout: How long to wait for each candidate port's *IDN? reply.
    :raises AmpisuNotFoundError: If no Ampisu SCPI interface could be found.
    """
    candidates = _candidate_ports()
    if not candidates:
        raise AmpisuNotFoundError(
            f"No Ampisu device found (no serial port with VID:PID {VID:04X}:{PID:04X}). "
            "Is it connected and powered?"
        )

    for port in candidates:
        if _looks_like_ampisu(port, probe_timeout):
            return port

    raise AmpisuNotFoundError(
        f"Found {len(candidates)} candidate port(s) matching VID:PID {VID:04X}:{PID:04X}, "
        "but none responded to *IDN? as an Ampisu SCPI interface."
    )
