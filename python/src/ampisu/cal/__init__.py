"""
Calibration support for the Ampisu (requires the "cal" extra:
pip install ampisu[cal]).

- CalibrationInterface: raw DAC/ADC/preregulator access and coefficient storage
- Fluke8845A: reference meter driver (pyvisa)
- calibrate_channel: the sweep/fit/verify/save procedure
- ampisu-calibrate: command-line front end
"""

from __future__ import annotations

from .device import CalibrationInterface, ChannelCalibration, Line
from .meter import Fluke8845A, Meter
from .procedure import CalibrationError, FixtureConfig, Tolerances, calibrate_channel, fit, plan_points

__all__ = [
    "CalibrationInterface",
    "ChannelCalibration",
    "Line",
    "Meter",
    "Fluke8845A",
    "CalibrationError",
    "FixtureConfig",
    "Tolerances",
    "calibrate_channel",
    "fit",
    "plan_points",
]
