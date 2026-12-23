"""Plain data returned by every engine. Names mirror core/include/aeroweave.h;
the constants' values come from the generated _capi.py."""

from dataclasses import dataclass
from typing import Any, NamedTuple

from . import _capi

# Command kinds
CMD_NONE = _capi.AW_CMD_NONE
CMD_VELOCITY = _capi.AW_CMD_VELOCITY
CMD_TURN = _capi.AW_CMD_TURN
# Only in the engine's 3D commands; Command uses the two above, with a c.
CMD_VELOCITY3 = _capi.AW_CMD_VELOCITY3
CMD_TURN3 = _capi.AW_CMD_TURN3
# Engine model 4.
CMD_ATTITUDE = _capi.AW_CMD_ATTITUDE
CMD_RATES = _capi.AW_CMD_RATES
CMD_MOTORS = _capi.AW_CMD_MOTORS

# Drone status
DRONE_ACTIVE = _capi.AW_DRONE_ACTIVE
DRONE_CRASHED = _capi.AW_DRONE_CRASHED
DRONE_LANDED = _capi.AW_DRONE_LANDED

# Observation flags
OBS_POSITION = _capi.AW_OBS_POSITION
OBS_VELOCITY = _capi.AW_OBS_VELOCITY
OBS_HEADING = _capi.AW_OBS_HEADING
OBS_BATTERY = _capi.AW_OBS_BATTERY
OBS_ALTITUDE = _capi.AW_OBS_ALTITUDE

# Event types
EV_COLLISION = _capi.AW_EV_COLLISION
EV_FAULT = _capi.AW_EV_FAULT
EV_GOAL_REACHED = _capi.AW_EV_GOAL_REACHED
EV_DRONE_LOST = _capi.AW_EV_DRONE_LOST
EV_END = _capi.AW_EV_END
EV_FAULT_END = _capi.AW_EV_FAULT_END
# Defense events, made in Python by teams.py (the engine never emits them), so their
# numbers are well away from the engine's.
EV_ZONE_BREACH = 101    # drone_id = the intruder, value = the zone's index
EV_TAG = 102            # drone_id = the intruder, other_id = the defender, value = m

# Event value of EV_DRONE_LOST: why
LOST_CRASH = _capi.AW_LOST_CRASH
LOST_BATTERY = _capi.AW_LOST_BATTERY
LOST_FAILURE = _capi.AW_LOST_FAILURE
LOST_NAMES = {LOST_CRASH: "crash", LOST_BATTERY: "battery", LOST_FAILURE: "failure"}

# Overrides (World.override): switch one source of trouble off
OVERRIDE_CODES = {
    "perfect_neighbours": _capi.AW_OVR_PERFECT_NEIGHBOURS,
    "perfect_position": _capi.AW_OVR_PERFECT_POSITION,
    "perfect_velocity": _capi.AW_OVR_PERFECT_VELOCITY,
    "perfect_heading": _capi.AW_OVR_PERFECT_HEADING,
    "perfect_range": _capi.AW_OVR_PERFECT_RANGE,
    "perfect_radio": _capi.AW_OVR_PERFECT_RADIO,
    "perfect_ground_link": _capi.AW_OVR_PERFECT_GROUND_LINK,
    "no_faults": _capi.AW_OVR_NO_FAULTS,
    "no_wind": _capi.AW_OVR_NO_WIND,
    "perfect_altitude": _capi.AW_OVR_PERFECT_ALTITUDE,
    "no_downwash": _capi.AW_OVR_NO_DOWNWASH,      # model 4
}
OVERRIDE_NAMES = {code: name for name, code in OVERRIDE_CODES.items()}

# Fault codes (the event value of EV_FAULT and EV_FAULT_END)
FAULT_GPS_DROPOUT = _capi.AW_FAULT_GPS_DROPOUT
FAULT_GPS_NOISE = _capi.AW_FAULT_GPS_NOISE
FAULT_COMPASS_DRIFT = _capi.AW_FAULT_COMPASS_DRIFT
FAULT_RANGE_DEAD_BEAM = _capi.AW_FAULT_RANGE_DEAD_BEAM
FAULT_RADIO_LOSS = _capi.AW_FAULT_RADIO_LOSS
FAULT_RADIO_DELAY = _capi.AW_FAULT_RADIO_DELAY
FAULT_GROUND_LINK_LOSS = _capi.AW_FAULT_GROUND_LINK_LOSS
FAULT_MOTOR_WEAK = _capi.AW_FAULT_MOTOR_WEAK
FAULT_DRONE_FAILURE = _capi.AW_FAULT_DRONE_FAILURE
FAULT_BATTERY_DRAIN = _capi.AW_FAULT_BATTERY_DRAIN
FAULT_GPS_JUMP = _capi.AW_FAULT_GPS_JUMP
FAULT_RANGE_BURST = _capi.AW_FAULT_RANGE_BURST
FAULT_BARO_DRIFT = _capi.AW_FAULT_BARO_DRIFT
FAULT_ROTOR_FAILURE = _capi.AW_FAULT_ROTOR_FAILURE  # model 4; "beam" is the rotor
FAULT_ROTOR_DAMAGE = _capi.AW_FAULT_ROTOR_DAMAGE    # model 4; "beam" is the rotor
FAULT_NAMES = {
    FAULT_GPS_DROPOUT: "gps_dropout",
    FAULT_GPS_NOISE: "gps_noise",
    FAULT_COMPASS_DRIFT: "compass_drift",
    FAULT_RANGE_DEAD_BEAM: "range_dead_beam",
    FAULT_RADIO_LOSS: "radio_loss",
    FAULT_RADIO_DELAY: "radio_delay",
    FAULT_GROUND_LINK_LOSS: "ground_link_loss",
    FAULT_MOTOR_WEAK: "motor_weak",
    FAULT_DRONE_FAILURE: "drone_failure",
    FAULT_BATTERY_DRAIN: "battery_drain",
    FAULT_GPS_JUMP: "gps_jump",
    FAULT_RANGE_BURST: "range_burst",
    FAULT_BARO_DRIFT: "baro_drift",
    FAULT_ROTOR_FAILURE: "rotor_failure",
    FAULT_ROTOR_DAMAGE: "rotor_damage",
}
FAULT_CODES = {name: code for code, name in FAULT_NAMES.items()}
# Strength used when none is given. Faults not listed ignore it.
FAULT_STRENGTHS = {
    FAULT_GPS_NOISE: 3.0,
    FAULT_COMPASS_DRIFT: 0.05,
    FAULT_RADIO_LOSS: 1.0,
    FAULT_RADIO_DELAY: 1.0,
    FAULT_MOTOR_WEAK: 0.5,
    FAULT_BATTERY_DRAIN: 5.0,
    FAULT_GPS_JUMP: 3.0,
    FAULT_RANGE_BURST: 0.3,
    FAULT_BARO_DRIFT: 0.5,
    FAULT_ROTOR_DAMAGE: 0.5,
}

# Radio outcomes: which link, what became of the message, what made a loss possible
LINK_RADIO = _capi.AW_LINK_RADIO
LINK_UPLINK = _capi.AW_LINK_UPLINK
LINK_DOWNLINK = _capi.AW_LINK_DOWNLINK
LINK_NAMES = {LINK_RADIO: "radio", LINK_UPLINK: "uplink", LINK_DOWNLINK: "downlink"}
OUT_DELIVERED = _capi.AW_OUT_DELIVERED
OUT_OUT_OF_RANGE = _capi.AW_OUT_OUT_OF_RANGE
OUT_LOST = _capi.AW_OUT_LOST
OUT_RECEIVER_GONE = _capi.AW_OUT_RECEIVER_GONE
OUT_SENDER_GONE = _capi.AW_OUT_SENDER_GONE
OUTCOME_NAMES = {
    OUT_DELIVERED: "delivered",
    OUT_OUT_OF_RANGE: "out_of_range",
    OUT_LOST: "lost",
    OUT_RECEIVER_GONE: "receiver_gone",
    OUT_SENDER_GONE: "sender_gone",
}
CAUSE_BASE_LOSS = _capi.AW_CAUSE_BASE_LOSS
CAUSE_FAULT = _capi.AW_CAUSE_FAULT
CAUSE_JAMMING = _capi.AW_CAUSE_JAMMING
CAUSE_NAMES = {CAUSE_BASE_LOSS: "base", CAUSE_FAULT: "fault", CAUSE_JAMMING: "jamming"}

# Event value of EV_COLLISION: what was hit
HIT_EDGE = 0
HIT_OBSTACLE = 1
HIT_DRONE = 2
HIT_GROUND = 3           # model 3 only

_EVENT_NAMES = {
    EV_COLLISION: "collision",
    EV_FAULT: "fault",
    EV_GOAL_REACHED: "goal_reached",
    EV_DRONE_LOST: "drone_lost",
    EV_END: "end",
    EV_FAULT_END: "fault_end",
    EV_ZONE_BREACH: "zone_breach",
    EV_TAG: "tag",
}

_FRESH = ((OBS_POSITION, "position"), (OBS_VELOCITY, "velocity"),
          (OBS_HEADING, "heading"), (OBS_BATTERY, "battery"),
          (OBS_ALTITUDE, "altitude"))


class Neighbour(NamedTuple):
    """Another drone as one drone's neighbour sensor sees it (noisy)."""

    other_id: int
    dx: float        # other position minus own position (m)
    dy: float
    dvx: float       # other velocity minus own velocity (m/s)
    dvy: float
    heading: float   # other drone's heading (rad, absolute)
    dz: float = 0.0  # model 3
    dvz: float = 0.0


class Range(NamedTuple):
    """One range-finder beam (World.range_beams)."""

    beam: int
    angle: float             # rad, relative to the drone's true heading
    distance: float          # m, None = dead beam
    elevation: float = 0.0   # rad, up from level (model 3)


class Message(NamedTuple):
    """A radio message a drone has received."""

    msg_id: int
    from_id: int
    data: Any        # what the sender passed, after a trip through JSON


class Envelope(NamedTuple):
    """The part of a radio message the engine sees (the payload stays in Python)."""

    msg_id: int
    from_id: int
    to_id: int       # send: receiver or -1 = all in range. received: who got it


@dataclass(frozen=True)
class Obs:
    """What a drone's sensors report (noisy)."""

    drone_id: int
    flags: int
    x: float
    y: float
    vx: float
    vy: float
    heading: float
    battery: float
    neighbours: tuple = ()   # of Neighbour, sorted by other_id
    messages: tuple = ()     # of Message, received since the last step
    ranges: tuple = ()       # range-finder distances by beam (m), None = dead beam
    age: float = 0.0         # s since it was made; above 0 only over the ground link
    z: float = 0.0           # GPS height (m); this and the next two: model 3
    vz: float = 0.0
    altitude: float = 0.0    # barometer (m)
    # Model 3 IMU, only if the drone type has "imu": true (else 0.0 and has_imu False).
    # Body frame: x forward along the heading, y left, z up, no gravity; the turn rates
    # follow the right-hand rule in it (see aeroweave.h, aw_imu_reading3).
    ax: float = 0.0          # acceleration (m/s^2)
    ay: float = 0.0
    az: float = 0.0
    roll_rate: float = 0.0   # turn rates (rad/s)
    pitch_rate: float = 0.0
    yaw_rate: float = 0.0
    has_imu: bool = False
    # Model 4: ax, ay, az are the specific force a real accelerometer feels (0, 0,
    # 9.81 at rest) in the body axes, and the rates are the body rates.
    specific_force: bool = False

    @property
    def has_altitude(self):
        """True if altitude holds a barometer reading."""
        return bool(self.flags & OBS_ALTITUDE)

    @property
    def fresh(self):
        """The readings that are new: "position", "velocity", "heading", "battery",
        and on model 3 "altitude".

        A reading that is not fresh holds the last value (0 if there never was one).
        """
        return {name for flag, name in _FRESH if self.flags & flag}


class GroundObs(NamedTuple):
    """A drone's newest observation at the ground station."""

    obs: Obs         # flags 0 if nothing ever arrived
    age: float       # s since it was made, -1 if nothing ever arrived


class RadioOutcome(NamedTuple):
    """What became of one message for one receiver, once that is final."""

    sent: float      # s, when it left the sender (was resolved)
    done: float      # s, when delivered, = sent if it never left
    link: int        # LINK_*
    msg_id: int      # radio: the id given to send(); ground link: -1
    from_id: int     # drone id, -1 = ground station
    to_id: int       # drone id, -1 = ground station (or a broadcast never sent)
    outcome: int     # OUT_*
    cause: int       # CAUSE_* bits, for OUT_LOST

    @property
    def link_name(self):
        return LINK_NAMES.get(self.link, "unknown")

    @property
    def outcome_name(self):
        return OUTCOME_NAMES.get(self.outcome, "unknown")

    @property
    def causes(self):
        """Names of the cause bits that are set: "base", "fault", "jamming"."""
        return tuple(name for bit, name in CAUSE_NAMES.items() if self.cause & bit)


@dataclass(frozen=True)
class State:
    """Exact state of a drone."""

    drone_id: int
    status: int
    x: float
    y: float
    vx: float
    vy: float
    heading: float
    radius: float
    battery: float
    z: float = 0.0       # this and the next three: model 3
    vz: float = 0.0
    tilt: float = 0.0    # rad from vertical of the thrust
    thrust: float = 0.0  # share of the most the motors give, 0..1


class State4(NamedTuple):
    """The body and rotors of a model 4 drone (World.truth4); zeros on other models."""

    drone_id: int
    status: int
    q: tuple             # (w, x, y, z), body to world
    rates: tuple         # body rates (rad/s): x forward, y left, z up
    rotor_speeds: tuple  # 8 numbers (rad/s), 0 for rotors it does not have
    voltage: float       # V
    power: float         # W
    wake: float          # downwash it feels (m/s)


@dataclass(frozen=True)
class Event:
    """Something that happened in the world."""

    time: float
    type: int
    drone_id: int
    other_id: int
    value: float

    @property
    def name(self):
        return _EVENT_NAMES.get(self.type, "unknown")
