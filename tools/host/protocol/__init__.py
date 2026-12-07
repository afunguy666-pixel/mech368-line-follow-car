"""Public interface for the two-probe serial protocol."""
from .codec import Event, crc8, encode
from .definitions import COMMANDS, ERRORS, EVENTS, STATES
from .parser import Parser

__all__ = ["Event", "Parser", "encode", "crc8", "COMMANDS", "ERRORS", "EVENTS", "STATES"]
