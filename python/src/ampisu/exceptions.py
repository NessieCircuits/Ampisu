"""Exceptions raised by the ampisu package."""

from __future__ import annotations


class AmpisuError(Exception):
    """Base class for all ampisu package errors."""


class AmpisuNotFoundError(AmpisuError):
    """Raised when no matching Ampisu device could be found or verified."""


class AmpisuTimeoutError(AmpisuError):
    """Raised when the instrument does not respond in time."""


class AmpisuCommandError(AmpisuError):
    """Raised when the instrument's SCPI error queue reports a failure after a command."""

    def __init__(self, command: str, code: int, message: str):
        super().__init__(f"{command!r} failed: {code} {message!r}")
        self.command = command
        self.code = code
        self.message = message
