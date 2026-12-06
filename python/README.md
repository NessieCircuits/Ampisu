# ampisu

Python driver for the [Ampisu](https://www.crowdsupply.com/nessie-circuits/ampisu)
programmable power supply (Nessie Circuits), controlling it over its SCPI
command interface.

It talks to the device over a standard serial port - the dedicated SCPI
USB-CDC interface - via [pyserial](https://pyserial.readthedocs.io/). No
platform-specific USB driver is needed: it works the same way on Linux,
macOS and Windows.

## Install

```
pip install -e .
```

(run from this directory; not published to PyPI)

## Usage

```python
from ampisu import Ampisu

with Ampisu() as psu:              # auto-detects the device
    print(psu.idn())

    psu.channel1.voltage = 3.3
    psu.channel1.current_limit = 0.5
    psu.channel1.enabled = True
    print(psu.channel1.measure_voltage(), "V")

    psu.aux.enabled = True
```

Connect to a specific port instead of auto-detecting:

```python
psu = Ampisu(port="/dev/ttyACM2")  # or "COM5" on Windows
```

## API

- `Ampisu(port=None, baudrate=115200, timeout=1.0)` - connect, auto-detecting
  the device if `port` is omitted.
- `psu.channel1`, `psu.channel2`, `psu.channel(n)` - the two power channels.
  Each has `.voltage`, `.current_limit`, `.enabled` (read/write properties)
  and `.measure_voltage()`, `.measure_current()`.
- `psu.aux.enabled` - the auxiliary DC/DC output (on/off only).
- `psu.idn()`, `psu.reset()`, `psu.clear()`, `psu.last_error()`.
- `psu.close()`, or use `psu` as a context manager.

Every property setter / write-style call checks the instrument's error queue
immediately afterward and raises `AmpisuCommandError` if it failed, so
mistakes (e.g. an unsupported value) surface as a normal Python exception
rather than silently doing nothing.

## Why serial, not the WebUSB interface?

The device exposes the same SCPI command set on two USB interfaces: a
dedicated CDC-ACM serial port, and a WebUSB bulk interface meant for
browser-based control. This package uses the serial interface because it
works everywhere without extra driver installation - the WebUSB bulk
transport needs a WinUSB driver on Windows (e.g. via Zadig) to be usable
outside a browser, which isn't "cross platform" in practice.
