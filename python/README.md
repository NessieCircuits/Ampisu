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
- `psu.power_on_state` - what the device does at power-up, a `PowerOnState`
  (read/write). If `enabled`, the channels power up with the stored
  setpoints and each output (and aux) switched on or off as stored, so the
  device can run standalone on a USB-C supply; on sources advertising less
  than 1.5 A the setpoints are loaded but outputs stay off. For example:
  `psu.power_on_state = PowerOnState(True, (ChannelPowerOnState(3.3, 0.2, True), ChannelPowerOnState(5.0, 0.1, False)), False)`
- `psu.idn()`, `psu.reset()`, `psu.clear()`, `psu.last_error()`.
- `psu.close()`, or use `psu` as a context manager.

Every property setter / write-style call checks the instrument's error queue
immediately afterward and raises `AmpisuCommandError` if it failed, so
mistakes (e.g. an unsupported value) surface as a normal Python exception
rather than silently doing nothing.

## Calibration

Each channel's voltage setpoint, current limit, voltage readback and current
readback are calibrated against a reference meter and stored on the device.
The calibration tool needs extra dependencies:

```
pip install -e ".[cal]"
```

### Fixture

A 15 ohm load resistor (rated for at least 4 W) and a Fluke 8845A/8846A with
both inputs wired at once, so no rewiring is needed during a channel's run:

```
Ampisu Out+ ──┬── 15 ohm ── A (10 A jack)
              │             COM ── Ampisu Out−
              └── V-HI
```

Keep the ammeter on the low side, as shown: the meter's V and A inputs share
COM, so V-HI to COM then reads exactly the output voltage. Clip the V-HI and
COM leads directly at the Ampisu's terminals.

### Running

```
ampisu-calibrate --meter "ASRL/dev/ttyUSB0::INSTR"     # meter on a USB-serial adapter
ampisu-calibrate --meter "ASRL3::INSTR"                # COM3 on Windows
ampisu-calibrate --simulate                            # try it without hardware
```

The tool asks you to move the fixture between channels. For each channel it:

1. **Sweeps** in the device's calibration mode, driving the DACs and the
   preregulator directly: voltage points (current limit high), current limit
   points (voltage high, so the channel is in current limit), and
   preregulator steps at fixed operating points. The load current stays at or
   below `--max-current` (default 0.45 A).
2. **Fits** the four linear paths. The current readback also gets a term
   proportional to the preregulator voltage, which corrects the current-sense
   amplifier's common-mode error. Current readings clipped at the
   amplifier's lower limit are excluded from the fit.
3. **Verifies** the new coefficients through the normal SCPI commands against
   tolerances (`--tol-voltage`, default 0.1 % + 5 mV; `--tol-current`,
   default 0.5 % + 1 mA).
4. **Saves** to the device's flash only if verification passed. Otherwise
   the previous calibration stays active and stored.

A report (`report.json` plus CSVs of every sample and verification point) is
written to `calibration-reports/<serial>-<time>/`.

The building blocks are also usable from Python: `ampisu.cal.CalibrationInterface`
(raw DAC/ADC access and coefficient storage), `ampisu.cal.Fluke8845A`, and
`ampisu.cal.calibrate_channel`.

### Tests

```
pip install -e ".[test]"
pytest
```

The tests run the full procedure against a simulated device and fixture.

## Why serial, not the WebUSB interface?

The device exposes the same SCPI command set on two USB interfaces: a
dedicated CDC-ACM serial port, and a WebUSB bulk interface meant for
browser-based control. This package uses the serial interface because it
works everywhere without extra driver installation - the WebUSB bulk
transport needs a WinUSB driver on Windows (e.g. via Zadig) to be usable
outside a browser, which isn't "cross platform" in practice.
