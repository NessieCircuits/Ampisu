"""ampisu: Python driver for the Ampisu programmable power supply."""

from __future__ import annotations

from .channel import AuxOutput, Channel
from .discovery import discover_port
from .exceptions import AmpisuCommandError, AmpisuError, AmpisuNotFoundError, AmpisuTimeoutError
from .instrument import Ampisu
from .power_on import ChannelPowerOnState, PowerOnState

__version__ = "0.1.0"

__all__ = [
    "Ampisu",
    "Channel",
    "AuxOutput",
    "PowerOnState",
    "ChannelPowerOnState",
    "discover_port",
    "AmpisuError",
    "AmpisuNotFoundError",
    "AmpisuTimeoutError",
    "AmpisuCommandError",
    "__version__",
]
