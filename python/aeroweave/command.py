"""What a controller tells a drone to do."""

import json
import numbers
from dataclasses import dataclass

from .types import CMD_TURN, CMD_VELOCITY

MAX_MESSAGE_BYTES = 256


def _checked_messages(messages):
    """((to_id, data), ...) with each data copied and checked, or ValueError."""
    checked = []
    for item in messages or ():
        try:
            to_id, data = item
        except (TypeError, ValueError):
            raise ValueError(f"a message must be (to_id, data), got {item!r}") from None
        if type(to_id) is not int or to_id < -1:
            raise ValueError(f"message to_id must be a drone id or -1, got {to_id!r}")
        try:
            text = json.dumps(data, allow_nan=False)
        except (TypeError, ValueError, RecursionError) as e:
            raise ValueError(f"message data is not JSON-able: {e}") from None
        if len(text.encode()) > MAX_MESSAGE_BYTES:
            raise ValueError(f"message data is {len(text.encode())} bytes as JSON, "
                             f"limit {MAX_MESSAGE_BYTES}")
        # A copy: changing the original afterwards does not change the message.
        checked.append((to_id, json.loads(text)))
    return tuple(checked)


@dataclass(frozen=True)
class Command:
    """One command for one drone. The drone id is the key it is sent under.

    messages: radio messages sent from that drone, a list of (to_id, data).
    to_id -1 = everyone in range. data: any JSON-able value, at most 256 bytes
    as JSON.
    c: the vertical part on model 3 (vz, or the climb rate). Models 1 and 2
    ignore it.
    """

    kind: int
    a: float = 0.0
    b: float = 0.0
    messages: tuple = ()
    c: float = 0.0

    def __post_init__(self):
        if self.messages != ():
            object.__setattr__(self, "messages", _checked_messages(self.messages))

    @classmethod
    def velocity(cls, vx, vy, vz=0.0, messages=None):
        """Fly at this velocity (m/s). vz: model 3 only; 0 holds the altitude."""
        if not isinstance(vz, numbers.Real):  # messages as the third argument
            vz, messages = 0.0, vz
        return cls(CMD_VELOCITY, float(vx), float(vy), messages or (), float(vz))

    @classmethod
    def turn(cls, speed, rate, climb=0.0, messages=None):
        """Fly at this speed (m/s) while turning (rad/s, counter-clockwise).
        climb (m/s): model 3 only; 0 holds the altitude."""
        if not isinstance(climb, numbers.Real):  # messages as the third argument
            climb, messages = 0.0, climb
        return cls(CMD_TURN, float(speed), float(rate), messages or (), float(climb))

    @classmethod
    def hold(cls, messages=None):
        """Stop and stay: velocity (0, 0)."""
        return cls.velocity(0.0, 0.0, messages)
