"""Power-on state of an Ampisu."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Tuple


@dataclass(frozen=True)
class ChannelPowerOnState:
    voltage: float
    """Voltage setpoint [V]."""
    current: float
    """Current limit [A]."""
    enabled: bool
    """Whether the output is switched on at power-up."""


@dataclass(frozen=True)
class PowerOnState:
    """What the device does when it powers up.

    If ``enabled``, the channels come up with these setpoints and each
    switched on if its ``enabled`` is set, the aux output on if
    ``aux_enabled``. Otherwise all outputs stay off.
    """

    enabled: bool
    channels: Tuple[ChannelPowerOnState, ChannelPowerOnState]
    aux_enabled: bool

    @classmethod
    def parse(cls, reply: str) -> "PowerOnState":
        """Parse a ``SYST:PON?`` reply."""
        fields = reply.strip().split(",")
        if len(fields) != 8:
            raise ValueError(f"unexpected SYST:PON? reply: {reply!r}")
        return cls(
            enabled=fields[0] == "1",
            channels=(
                ChannelPowerOnState(float(fields[1]), float(fields[2]), fields[3] == "1"),
                ChannelPowerOnState(float(fields[4]), float(fields[5]), fields[6] == "1"),
            ),
            aux_enabled=fields[7] == "1",
        )

    def to_command(self) -> str:
        """The ``SYST:PON`` command that stores this state."""
        ch1, ch2 = self.channels
        return (
            f"SYST:PON {int(self.enabled)},"
            f"{ch1.voltage:.3f},{ch1.current:.3f},{int(ch1.enabled)},"
            f"{ch2.voltage:.3f},{ch2.current:.3f},{int(ch2.enabled)},{int(self.aux_enabled)}"
        )
