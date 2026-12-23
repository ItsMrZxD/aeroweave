# Generated from core/include/aeroweave.h: do not edit, run tools/gen_capi.py
"""The engine's C API for ctypes: constants, structs and function signatures."""

import ctypes

API_VERSION = 12

AW_API_VERSION = 12
AW_OK = 0
AW_ERR_INVALID_ARG = -1
AW_ERR_NOT_IMPLEMENTED = -2
AW_ERR_SCENARIO = -3
AW_ERR_BUFFER_TOO_SMALL = -4
AW_ERR_INTERNAL = -5
AW_CMD_NONE = 0
AW_CMD_VELOCITY = 1
AW_CMD_TURN = 2
AW_CMD_VELOCITY3 = 3
AW_CMD_TURN3 = 4
AW_CMD_ATTITUDE = 5
AW_CMD_RATES = 6
AW_CMD_MOTORS = 7
AW_DRONE_ACTIVE = 0
AW_DRONE_CRASHED = 1
AW_DRONE_LANDED = 2
AW_OBS_POSITION = 0x1
AW_OBS_VELOCITY = 0x2
AW_OBS_HEADING = 0x4
AW_OBS_BATTERY = 0x8
AW_OBS_ALTITUDE = 0x10
AW_EV_COLLISION = 1
AW_EV_FAULT = 2
AW_EV_GOAL_REACHED = 3
AW_EV_DRONE_LOST = 4
AW_EV_END = 5
AW_EV_FAULT_END = 6
AW_LOST_CRASH = 1
AW_LOST_BATTERY = 2
AW_LOST_FAILURE = 3
AW_FAULT_GPS_DROPOUT = 1
AW_FAULT_GPS_NOISE = 2
AW_FAULT_COMPASS_DRIFT = 3
AW_FAULT_RANGE_DEAD_BEAM = 4
AW_FAULT_RADIO_LOSS = 5
AW_FAULT_RADIO_DELAY = 6
AW_FAULT_GROUND_LINK_LOSS = 7
AW_FAULT_MOTOR_WEAK = 8
AW_FAULT_DRONE_FAILURE = 9
AW_FAULT_BATTERY_DRAIN = 10
AW_FAULT_GPS_JUMP = 11
AW_FAULT_RANGE_BURST = 12
AW_FAULT_BARO_DRIFT = 13
AW_FAULT_ROTOR_FAILURE = 14
AW_FAULT_ROTOR_DAMAGE = 15
AW_LINK_RADIO = 0
AW_LINK_UPLINK = 1
AW_LINK_DOWNLINK = 2
AW_OUT_DELIVERED = 1
AW_OUT_OUT_OF_RANGE = 2
AW_OUT_LOST = 3
AW_OUT_RECEIVER_GONE = 4
AW_OUT_SENDER_GONE = 5
AW_CAUSE_BASE_LOSS = 0x1
AW_CAUSE_FAULT = 0x2
AW_CAUSE_JAMMING = 0x4
AW_OUTCOMES_ALL = 0
AW_OUTCOMES_NO_OUT_OF_RANGE = 1
AW_OUTCOMES_OFF = 2
AW_OVR_PERFECT_NEIGHBOURS = 1
AW_OVR_PERFECT_POSITION = 2
AW_OVR_PERFECT_VELOCITY = 3
AW_OVR_PERFECT_HEADING = 4
AW_OVR_PERFECT_RANGE = 5
AW_OVR_PERFECT_RADIO = 6
AW_OVR_PERFECT_GROUND_LINK = 7
AW_OVR_NO_FAULTS = 8
AW_OVR_NO_WIND = 9
AW_OVR_PERFECT_ALTITUDE = 10
AW_OVR_NO_DOWNWASH = 11
AW_IMU_PRESENT = 0x1
AW_IMU_SPECIFIC_FORCE = 0x2


class aw_command(ctypes.Structure):
    _fields_ = [
        ("drone_id", ctypes.c_int32),
        ("kind", ctypes.c_int32),
        ("a", ctypes.c_double),
        ("b", ctypes.c_double),
    ]


class aw_obs(ctypes.Structure):
    _fields_ = [
        ("drone_id", ctypes.c_int32),
        ("flags", ctypes.c_int32),
        ("x", ctypes.c_double),
        ("y", ctypes.c_double),
        ("vx", ctypes.c_double),
        ("vy", ctypes.c_double),
        ("heading", ctypes.c_double),
        ("battery", ctypes.c_double),
    ]


class aw_state(ctypes.Structure):
    _fields_ = [
        ("drone_id", ctypes.c_int32),
        ("status", ctypes.c_int32),
        ("x", ctypes.c_double),
        ("y", ctypes.c_double),
        ("vx", ctypes.c_double),
        ("vy", ctypes.c_double),
        ("heading", ctypes.c_double),
        ("radius", ctypes.c_double),
        ("battery", ctypes.c_double),
    ]


class aw_event(ctypes.Structure):
    _fields_ = [
        ("time", ctypes.c_double),
        ("type", ctypes.c_int32),
        ("drone_id", ctypes.c_int32),
        ("other_id", ctypes.c_int32),
        ("pad", ctypes.c_int32),
        ("value", ctypes.c_double),
    ]


class aw_neighbour(ctypes.Structure):
    _fields_ = [
        ("observer_id", ctypes.c_int32),
        ("other_id", ctypes.c_int32),
        ("dx", ctypes.c_double),
        ("dy", ctypes.c_double),
        ("dvx", ctypes.c_double),
        ("dvy", ctypes.c_double),
        ("heading", ctypes.c_double),
    ]


class aw_radio_msg(ctypes.Structure):
    _fields_ = [
        ("msg_id", ctypes.c_int32),
        ("from_id", ctypes.c_int32),
        ("to_id", ctypes.c_int32),
        ("pad", ctypes.c_int32),
    ]


class aw_range(ctypes.Structure):
    _fields_ = [
        ("drone_id", ctypes.c_int32),
        ("beam", ctypes.c_int32),
        ("angle", ctypes.c_double),
        ("distance", ctypes.c_double),
    ]


class aw_fault(ctypes.Structure):
    _fields_ = [
        ("kind", ctypes.c_int32),
        ("drone_id", ctypes.c_int32),
        ("beam", ctypes.c_int32),
        ("pad", ctypes.c_int32),
        ("duration", ctypes.c_double),
        ("strength", ctypes.c_double),
    ]


class aw_ground_obs(ctypes.Structure):
    _fields_ = [
        ("obs", aw_obs),
        ("age", ctypes.c_double),
    ]


class aw_radio_outcome(ctypes.Structure):
    _fields_ = [
        ("sent", ctypes.c_double),
        ("done", ctypes.c_double),
        ("link", ctypes.c_int32),
        ("msg_id", ctypes.c_int32),
        ("from_id", ctypes.c_int32),
        ("to_id", ctypes.c_int32),
        ("outcome", ctypes.c_int32),
        ("cause", ctypes.c_int32),
    ]


class aw_command3(ctypes.Structure):
    _fields_ = [
        ("drone_id", ctypes.c_int32),
        ("kind", ctypes.c_int32),
        ("a", ctypes.c_double),
        ("b", ctypes.c_double),
        ("c", ctypes.c_double),
        ("d", ctypes.c_double),
    ]


class aw_state3(ctypes.Structure):
    _fields_ = [
        ("drone_id", ctypes.c_int32),
        ("status", ctypes.c_int32),
        ("x", ctypes.c_double),
        ("y", ctypes.c_double),
        ("z", ctypes.c_double),
        ("vx", ctypes.c_double),
        ("vy", ctypes.c_double),
        ("vz", ctypes.c_double),
        ("heading", ctypes.c_double),
        ("tilt", ctypes.c_double),
        ("thrust", ctypes.c_double),
        ("radius", ctypes.c_double),
        ("battery", ctypes.c_double),
    ]


class aw_obs3(ctypes.Structure):
    _fields_ = [
        ("drone_id", ctypes.c_int32),
        ("flags", ctypes.c_int32),
        ("x", ctypes.c_double),
        ("y", ctypes.c_double),
        ("z", ctypes.c_double),
        ("vx", ctypes.c_double),
        ("vy", ctypes.c_double),
        ("vz", ctypes.c_double),
        ("heading", ctypes.c_double),
        ("battery", ctypes.c_double),
        ("altitude", ctypes.c_double),
    ]


class aw_neighbour3(ctypes.Structure):
    _fields_ = [
        ("observer_id", ctypes.c_int32),
        ("other_id", ctypes.c_int32),
        ("dx", ctypes.c_double),
        ("dy", ctypes.c_double),
        ("dz", ctypes.c_double),
        ("dvx", ctypes.c_double),
        ("dvy", ctypes.c_double),
        ("dvz", ctypes.c_double),
        ("heading", ctypes.c_double),
    ]


class aw_range3(ctypes.Structure):
    _fields_ = [
        ("drone_id", ctypes.c_int32),
        ("beam", ctypes.c_int32),
        ("angle", ctypes.c_double),
        ("elevation", ctypes.c_double),
        ("distance", ctypes.c_double),
    ]


class aw_ground_obs3(ctypes.Structure):
    _fields_ = [
        ("obs", aw_obs3),
        ("age", ctypes.c_double),
    ]


class aw_imu_reading3(ctypes.Structure):
    _fields_ = [
        ("drone_id", ctypes.c_int32),
        ("flags", ctypes.c_int32),
        ("ax", ctypes.c_double),
        ("ay", ctypes.c_double),
        ("az", ctypes.c_double),
        ("roll_rate", ctypes.c_double),
        ("pitch_rate", ctypes.c_double),
        ("yaw_rate", ctypes.c_double),
    ]


class aw_state4(ctypes.Structure):
    _fields_ = [
        ("drone_id", ctypes.c_int32),
        ("status", ctypes.c_int32),
        ("qw", ctypes.c_double),
        ("qx", ctypes.c_double),
        ("qy", ctypes.c_double),
        ("qz", ctypes.c_double),
        ("wx", ctypes.c_double),
        ("wy", ctypes.c_double),
        ("wz", ctypes.c_double),
        ("rotor0", ctypes.c_double),
        ("rotor1", ctypes.c_double),
        ("rotor2", ctypes.c_double),
        ("rotor3", ctypes.c_double),
        ("rotor4", ctypes.c_double),
        ("rotor5", ctypes.c_double),
        ("rotor6", ctypes.c_double),
        ("rotor7", ctypes.c_double),
        ("voltage", ctypes.c_double),
        ("power", ctypes.c_double),
        ("wake", ctypes.c_double),
    ]


STRUCTS = (
    aw_command,
    aw_obs,
    aw_state,
    aw_event,
    aw_neighbour,
    aw_radio_msg,
    aw_range,
    aw_fault,
    aw_ground_obs,
    aw_radio_outcome,
    aw_command3,
    aw_state3,
    aw_obs3,
    aw_neighbour3,
    aw_range3,
    aw_ground_obs3,
    aw_imu_reading3,
    aw_state4,
)

# name: (restype, [argtypes])
SIGNATURES = {
    "aw_api_version": (
        ctypes.c_int,
        []),
    "aw_engine_version": (
        ctypes.c_char_p,
        []),
    "aw_build_info": (
        ctypes.c_char_p,
        []),
    "aw_create": (
        ctypes.c_void_p,
        [ctypes.c_char_p, ctypes.c_uint64, ctypes.c_int]),
    "aw_model_version": (
        ctypes.c_int,
        [ctypes.c_void_p]),
    "aw_destroy": (
        None,
        [ctypes.c_void_p]),
    "aw_step": (
        ctypes.c_int,
        [ctypes.c_void_p, ctypes.POINTER(aw_command), ctypes.c_int]),
    "aw_observations": (
        ctypes.c_int,
        [ctypes.c_void_p, ctypes.POINTER(aw_obs), ctypes.c_int]),
    "aw_truth": (
        ctypes.c_int,
        [ctypes.c_void_p, ctypes.POINTER(aw_state), ctypes.c_int]),
    "aw_events": (
        ctypes.c_int,
        [ctypes.c_void_p, ctypes.POINTER(aw_event), ctypes.c_int]),
    "aw_neighbours": (
        ctypes.c_int,
        [ctypes.c_void_p, ctypes.POINTER(aw_neighbour), ctypes.c_int]),
    "aw_send": (
        ctypes.c_int,
        [ctypes.c_void_p, ctypes.POINTER(aw_radio_msg), ctypes.c_int]),
    "aw_received": (
        ctypes.c_int,
        [ctypes.c_void_p, ctypes.POINTER(aw_radio_msg), ctypes.c_int]),
    "aw_ranges": (
        ctypes.c_int,
        [ctypes.c_void_p, ctypes.POINTER(aw_range), ctypes.c_int]),
    "aw_inject": (
        ctypes.c_int,
        [ctypes.c_void_p, ctypes.POINTER(aw_fault)]),
    "aw_step_ground": (
        ctypes.c_int,
        [ctypes.c_void_p, ctypes.POINTER(aw_command), ctypes.c_int]),
    "aw_ground_observations": (
        ctypes.c_int,
        [ctypes.c_void_p, ctypes.POINTER(aw_ground_obs), ctypes.c_int]),
    "aw_radio_outcomes": (
        ctypes.c_int,
        [ctypes.c_void_p, ctypes.POINTER(aw_radio_outcome), ctypes.c_int]),
    "aw_set_outcome_detail": (
        ctypes.c_int,
        [ctypes.c_void_p, ctypes.c_int]),
    "aw_out_of_range_counts": (
        ctypes.c_int,
        [ctypes.c_void_p, ctypes.POINTER(ctypes.c_int64), ctypes.c_int]),
    "aw_override": (
        ctypes.c_int,
        [ctypes.c_void_p, ctypes.c_int, ctypes.c_int32, ctypes.c_int]),
    "aw_time": (
        ctypes.c_double,
        [ctypes.c_void_p]),
    "aw_done": (
        ctypes.c_int,
        [ctypes.c_void_p]),
    "aw_snapshot": (
        ctypes.c_int,
        [ctypes.c_void_p, ctypes.c_void_p, ctypes.c_int]),
    "aw_restore": (
        ctypes.c_int,
        [ctypes.c_void_p, ctypes.c_void_p, ctypes.c_int]),
    "aw_step3": (
        ctypes.c_int,
        [ctypes.c_void_p, ctypes.POINTER(aw_command3), ctypes.c_int]),
    "aw_step_ground3": (
        ctypes.c_int,
        [ctypes.c_void_p, ctypes.POINTER(aw_command3), ctypes.c_int]),
    "aw_truth3": (
        ctypes.c_int,
        [ctypes.c_void_p, ctypes.POINTER(aw_state3), ctypes.c_int]),
    "aw_observations3": (
        ctypes.c_int,
        [ctypes.c_void_p, ctypes.POINTER(aw_obs3), ctypes.c_int]),
    "aw_neighbours3": (
        ctypes.c_int,
        [ctypes.c_void_p, ctypes.POINTER(aw_neighbour3), ctypes.c_int]),
    "aw_ranges3": (
        ctypes.c_int,
        [ctypes.c_void_p, ctypes.POINTER(aw_range3), ctypes.c_int]),
    "aw_ground_observations3": (
        ctypes.c_int,
        [ctypes.c_void_p, ctypes.POINTER(aw_ground_obs3), ctypes.c_int]),
    "aw_imu3": (
        ctypes.c_int,
        [ctypes.c_void_p, ctypes.POINTER(aw_imu_reading3), ctypes.c_int]),
    "aw_truth4": (
        ctypes.c_int,
        [ctypes.c_void_p, ctypes.POINTER(aw_state4), ctypes.c_int]),
    "aw_rotor_model": (
        ctypes.c_int,
        [ctypes.c_void_p, ctypes.c_int32, ctypes.POINTER(ctypes.c_double), ctypes.POINTER(ctypes.c_double), ctypes.POINTER(ctypes.c_double), ctypes.POINTER(ctypes.c_double), ctypes.POINTER(ctypes.c_double)]),
    "aw_track_separation": (
        ctypes.c_int,
        [ctypes.c_void_p, ctypes.c_int]),
    "aw_min_separation": (
        ctypes.c_int,
        [ctypes.c_void_p, ctypes.POINTER(ctypes.c_double), ctypes.c_int]),
    "aw_set_voxels": (
        ctypes.c_int,
        [ctypes.c_void_p, ctypes.c_double, ctypes.c_double, ctypes.c_double, ctypes.c_double, ctypes.c_int, ctypes.c_int, ctypes.c_int, ctypes.c_void_p, ctypes.c_int]),
    "aw_last_error": (
        ctypes.c_char_p,
        [ctypes.c_void_p]),
}
