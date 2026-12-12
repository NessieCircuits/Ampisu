import pytest

from ampisu import ChannelPowerOnState, PowerOnState

STATE = PowerOnState(
    enabled=True,
    channels=(ChannelPowerOnState(2.5, 0.1, True), ChannelPowerOnState(3.3, 0.2, False)),
    aux_enabled=False,
)


def test_parse():
    assert PowerOnState.parse("1,2.500,0.100,1,3.300,0.200,0,0\n") == STATE


def test_to_command():
    assert STATE.to_command() == "SYST:PON 1,2.500,0.100,1,3.300,0.200,0,0"


def test_parse_rejects_malformed_reply():
    with pytest.raises(ValueError):
        PowerOnState.parse("1,2.5")
