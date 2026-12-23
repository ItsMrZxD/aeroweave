"""AEROWEAVE: virtual laboratory for autonomous systems."""

from .byo import attacker_factories
from .cengine import CEngine
from .command import Command
from .controller import MAX_NOTE_NUMBERS, MAX_NOTES, DroneController, FleetController
from .determinism import (Qualification, Rerun, classify, qualify, qualify_runs,
                          toolchain_fingerprint)
from .engine import Engine, EngineError, World
from .evidence import (Claim, EvidenceBuilder, EvidenceError, Verification,
                       claim_from_minimised, claim_from_rate, claims_from_regression,
                       domain_of, load_bundle, render_html, render_markdown,
                       sut_identity, verify_bundle, write_diff, write_fault_spans,
                       write_report)
from .env import (AeroEnv, Box, Discrete, PolicyController, default_reward,
                  gymnasium_env, register_gymnasium)
from .vecenv import AeroVecEnv, VecEnv
from .falsify import (Minimised, Score, ddmin, falsify_search, freeze_faults, minimise,
                      score_run, to_3d, violation_rate, write_robustness)
from .faultsched import FaultSchedule, fault, jam_window
from .hooks import InjectAt, WorldView
from .intruders import CurvedApproach, Passerby, ScriptedPath, StraightApproach
from .oracle import (Formula, SignalUnavailable, Spec, SpecResult, Trace, always, and_,
                     check_spec, check_specs, evaluate, eventually, implies, load_specs,
                     not_, or_, parse_formula, pred, until, zone_distance)
from .recorder import Recorder
from .regression import (Decision, DiffCase, Outcome, Profile, Report, calibrate, gate,
                         judge, outcomes_of, regress)
from .runner import DroneOutcome, RunResult, run
from .scenario import (ScenarioError, load_scenario, scenario_hash,
                       validate_scenario)
from .defender import DefenderConfig, TeamDefender
from .sensors_defense import Detection, Sensor, SensorField
from .teams import (ROLES, TeamResult, TeamRunner, Zone, roles_of, zones_of)
from .toyengine import ToyEngine
from .tracker import Track, Tracker, TrackerConfig
from .types import (CMD_NONE, CMD_TURN, CMD_VELOCITY, DRONE_ACTIVE, DRONE_CRASHED,
                    DRONE_LANDED, EV_COLLISION, EV_DRONE_LOST, EV_END, EV_FAULT,
                    EV_FAULT_END, EV_GOAL_REACHED, FAULT_BATTERY_DRAIN, FAULT_CODES,
                    FAULT_COMPASS_DRIFT, FAULT_DRONE_FAILURE, FAULT_GPS_DROPOUT,
                    FAULT_GPS_NOISE, FAULT_GROUND_LINK_LOSS, FAULT_MOTOR_WEAK,
                    FAULT_GPS_JUMP, FAULT_RANGE_BURST,
                    FAULT_ROTOR_DAMAGE, FAULT_ROTOR_FAILURE,
                    FAULT_NAMES, FAULT_RADIO_DELAY, FAULT_RADIO_LOSS,
                    FAULT_RANGE_DEAD_BEAM, FAULT_STRENGTHS, HIT_DRONE, HIT_EDGE,
                    HIT_OBSTACLE, LOST_BATTERY, LOST_CRASH, LOST_FAILURE, LOST_NAMES,
                    OBS_BATTERY, OBS_HEADING, OBS_POSITION, OBS_VELOCITY, Envelope,
                    Event, GroundObs, Message, Neighbour, Obs, State)
from .types import (CAUSE_BASE_LOSS, CAUSE_FAULT, CAUSE_JAMMING, CAUSE_NAMES,
                    LINK_DOWNLINK, LINK_NAMES, LINK_RADIO, LINK_UPLINK, OUT_DELIVERED,
                    OUT_LOST, OUT_OUT_OF_RANGE, OUT_RECEIVER_GONE, OUT_SENDER_GONE,
                    OUTCOME_NAMES, RadioOutcome)
from .types import OVERRIDE_CODES, OVERRIDE_NAMES
from .types import EV_TAG, EV_ZONE_BREACH

__all__ = [
    "CEngine", "Command", "DroneController", "FleetController", "Engine",
    "EngineError", "World", "Recorder", "RunResult", "run", "load_scenario",
    "CMD_NONE", "CMD_TURN", "CMD_VELOCITY", "DRONE_ACTIVE", "DRONE_CRASHED",
    "DRONE_LANDED", "EV_COLLISION", "EV_DRONE_LOST", "EV_END", "EV_FAULT",
    "EV_GOAL_REACHED", "OBS_BATTERY", "OBS_HEADING", "OBS_POSITION",
    "OBS_VELOCITY", "Event", "Obs", "State", "ToyEngine", "Envelope", "Message",
    "Neighbour", "HIT_DRONE", "HIT_EDGE", "HIT_OBSTACLE",
    "GroundObs", "EV_FAULT_END", "FAULT_CODES", "FAULT_NAMES", "FAULT_STRENGTHS",
    "FAULT_GPS_DROPOUT", "FAULT_GPS_NOISE", "FAULT_COMPASS_DRIFT",
    "FAULT_RANGE_DEAD_BEAM", "FAULT_RADIO_LOSS", "FAULT_RADIO_DELAY",
    "FAULT_GROUND_LINK_LOSS", "FAULT_MOTOR_WEAK", "FAULT_DRONE_FAILURE",
    "FAULT_BATTERY_DRAIN", "FAULT_GPS_JUMP", "FAULT_RANGE_BURST", "FAULT_ROTOR_DAMAGE", "FAULT_ROTOR_FAILURE",
    "LOST_CRASH", "LOST_BATTERY", "LOST_FAILURE", "LOST_NAMES",
    "WorldView", "RadioOutcome", "LINK_RADIO", "LINK_UPLINK", "LINK_DOWNLINK",
    "LINK_NAMES", "OUT_DELIVERED", "OUT_OUT_OF_RANGE", "OUT_LOST",
    "OUT_RECEIVER_GONE", "OUT_SENDER_GONE", "OUTCOME_NAMES", "CAUSE_BASE_LOSS",
    "CAUSE_FAULT", "CAUSE_JAMMING", "CAUSE_NAMES", "MAX_NOTES", "MAX_NOTE_NUMBERS",
    "OVERRIDE_CODES", "OVERRIDE_NAMES", "DroneOutcome", "InjectAt",
    "ScenarioError", "scenario_hash", "validate_scenario",
    "AeroEnv", "Box", "Discrete", "PolicyController", "default_reward",
    "gymnasium_env", "register_gymnasium", "AeroVecEnv", "VecEnv",
    "ROLES", "TeamResult", "TeamRunner", "Zone", "roles_of", "zones_of",
    "EV_TAG", "EV_ZONE_BREACH", "CurvedApproach", "Passerby", "ScriptedPath",
    "StraightApproach", "Detection", "Sensor", "SensorField",
    "TeamDefender", "DefenderConfig",
    "Track", "Tracker", "TrackerConfig", "attacker_factories",
    "Formula", "SignalUnavailable", "Spec", "SpecResult", "Trace", "always", "and_",
    "check_spec", "check_specs", "evaluate", "eventually", "implies", "load_specs",
    "not_", "or_", "parse_formula", "pred", "until", "zone_distance",
    "FaultSchedule", "fault", "jam_window",
    "Qualification", "Rerun", "classify", "qualify", "qualify_runs",
    "toolchain_fingerprint",
    "Minimised", "Score", "ddmin", "falsify_search", "freeze_faults", "minimise",
    "score_run", "to_3d", "violation_rate", "write_robustness",
    "Decision", "DiffCase", "Outcome", "Profile", "Report", "gate", "judge",
    "outcomes_of", "regress", "calibrate",
    "Claim", "EvidenceBuilder", "EvidenceError", "Verification", "claim_from_minimised",
    "claim_from_rate", "claims_from_regression", "domain_of", "load_bundle",
    "render_html", "render_markdown", "sut_identity", "verify_bundle", "write_diff",
    "write_fault_spans", "write_report",
]
