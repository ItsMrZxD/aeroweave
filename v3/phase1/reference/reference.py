"""A second, independent implementation of AEROWEAVE engine model 4.

Written only from docs/model4.md, sections 1 to 8 and the amendments of
section 11 (marked "amendment N" below, up to 29), so that it can be
compared with the C++ engine (pass mark 11) and read by someone who wants to
learn the physics. Readability comes before speed. Solid cells (voxels) and
polygon obstacles are not modelled; of the obstacles only "rect" is.

Frames (spec section 1)
    world: z up.
    body:  x forward, y left, z up along the thrust.
    q = (w, x, y, z) turns a body vector into a world vector.
Units are SI throughout: m, kg, s, rad, N, N m, W, V.

Every "CHOICE" comment marks a place where the spec text allows more than one
reading. They are explained in notes.md.

    python reference.py flights.json [flight name] [-o file.json]
"""

import json
import math
import random
import sys
from pathlib import Path

G0 = 9.81            # m/s^2
RHO = 1.225          # kg/m^3, scenario key air_density
PHYSICS_HZ = 200
DT = 1.0 / PHYSICS_HZ  # s, one tick
WAVES = 48           # turbulence waves (spec section 4)

# THE CONTROLLER SWITCH. False: model 4 as the spec stands, with disturbance
# estimates (amendment 13). True: the earlier controller of amendment 6, with a
# velocity integral and no estimates, kept until the engine's first part has
# been compared with it. Then this switch and the integral go.
INTEGRAL_CONTROLLER = False

# Readings that are still open. `python checks.py --choices` shows how far the
# other one moves the comparison flights.
CHOICES = {
    "wake_thrust": "no_wake",  # thrust that sets v0: without wake, or as last felt
    # the rotor terms in the torque the estimator expects (amendments 13, 14):
    # "torques" -s Jr dW/dt and -w x h, or "momentum", the exact change of L
    "expected_rotor_terms": "torques",
    # bounce 0.3 of a wall or drone hit, if faster than 0.2 m/s: the closing
    # speed of the two touching "points", or of the "centre"s
    "bump_bounce": "points",
    "bump_holds": "yes",       # a bump holds the force estimate of its tick
    "effect_over_tops": "yes",  # ground effect over obstacle tops
}

ZERO = (0.0, 0.0, 0.0)


# --------------------------------------------------------------------------
# Vectors and quaternions
# --------------------------------------------------------------------------

def add(a, b):
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def sub(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def scale(a, k):
    return (a[0] * k, a[1] * k, a[2] * k)


def dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def cross(a, b):
    return (a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0])


def norm(a):
    return math.sqrt(dot(a, a))


def unit(a, fallback=(0.0, 0.0, 1.0)):
    n = norm(a)
    return scale(a, 1.0 / n) if n > 1e-12 else fallback


def clamp(x, low, high):
    return low if x < low else high if x > high else x


def wrap_angle(a):
    """The same angle, in (-pi, pi]."""
    a = math.remainder(a, 2.0 * math.pi)
    return a + 2.0 * math.pi if a <= -math.pi else a


def q_mul(a, b):
    return (a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
            a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
            a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
            a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0])


def q_conj(q):
    return (q[0], -q[1], -q[2], -q[3])


def q_unit(q):
    n = math.sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3])
    return (q[0] / n, q[1] / n, q[2] / n, q[3] / n)


def to_world(q, v):
    """R v: a body vector in world axes."""
    w, r = q[0], (q[1], q[2], q[3])
    t = scale(cross(r, v), 2.0)
    return add(add(v, scale(t, w)), cross(r, t))


def to_body(q, v):
    """R^T v: a world vector in body axes."""
    return to_world(q_conj(q), v)


def q_from_rate(w, dt):
    """The rotation made by turning at the constant body rate w for dt."""
    speed = norm(w)
    if speed * dt < 1e-12:
        return q_unit((1.0, 0.5 * w[0] * dt, 0.5 * w[1] * dt, 0.5 * w[2] * dt))
    half = 0.5 * speed * dt
    s = math.sin(half) / speed
    return (math.cos(half), w[0] * s, w[1] * s, w[2] * s)


def q_from_yaw(yaw):
    return (math.cos(0.5 * yaw), 0.0, 0.0, math.sin(0.5 * yaw))


def q_from_axes(b1, b2, b3):
    """The quaternion of the rotation matrix with columns b1, b2, b3 (Shepperd)."""
    m00, m10, m20 = b1
    m01, m11, m21 = b2
    m02, m12, m22 = b3
    trace = m00 + m11 + m22
    if trace > 0.0:
        s = 2.0 * math.sqrt(trace + 1.0)
        q = (0.25 * s, (m21 - m12) / s, (m02 - m20) / s, (m10 - m01) / s)
    elif m00 > m11 and m00 > m22:
        s = 2.0 * math.sqrt(1.0 + m00 - m11 - m22)
        q = ((m21 - m12) / s, 0.25 * s, (m01 + m10) / s, (m02 + m20) / s)
    elif m11 > m22:
        s = 2.0 * math.sqrt(1.0 + m11 - m00 - m22)
        q = ((m02 - m20) / s, (m01 + m10) / s, 0.25 * s, (m12 + m21) / s)
    else:
        s = 2.0 * math.sqrt(1.0 + m22 - m00 - m11)
        q = ((m10 - m01) / s, (m02 + m20) / s, (m12 + m21) / s, 0.25 * s)
    return q_unit(q)


def q_between(a, b):
    """The shortest rotation that takes the unit vector a to the unit vector b."""
    c = dot(a, b)
    if c < -1.0 + 1e-9:  # opposite: any axis across a will do
        axis = unit(cross(a, (1.0, 0.0, 0.0)), fallback=(0.0, 1.0, 0.0))
        return (0.0, axis[0], axis[1], axis[2])
    x = cross(a, b)
    return q_unit((1.0 + c, x[0], x[1], x[2]))


def yaw_of(q):
    """Heading of the body x axis."""
    f = to_world(q, (1.0, 0.0, 0.0))
    return math.atan2(f[1], f[0])


# --------------------------------------------------------------------------
# The drone type (spec section 2)
# --------------------------------------------------------------------------

# THE DEFAULT IS A GUESS: a 1 kg camera quad put together from typical values
# for 9 to 10 inch propellers. No number here comes from a measurement.
DEFAULT_TYPE = {
    "mass": 1.0,                      # kg
    "inertia": [0.008, 0.008, 0.014],  # kg m^2
    "rotors": {"count": 4, "arm": 0.17, "radius": 0.12, "layout": "x"},
    "thrust_coeff": 9.0e-6,           # N s^2 (N per (rad/s)^2)
    "torque_coeff": 1.4e-7,           # N m s^2
    "rotor_inertia": 6.0e-5,          # kg m^2
    "max_rotor_speed": 950.0,         # rad/s
    "min_rotor_speed": 100.0,         # rad/s
    "motor_tau_up": 0.03,             # s
    "motor_tau_down": 0.05,           # s
    "zero_thrust_pitch": 0.022,       # m/rad
    "rotor_drag": 1.4e-4,             # kg (N per (rad/s * m/s))
    "translational_lift": 0.002,      # kg/m (N per (m/s)^2)
    "drag_area": [0.015, 0.015, 0.03],  # m^2, CdA
    "skid_height": 0.07,              # m
    # keys inherited from model 3
    "max_speed": 10.0, "max_climb": 5.0, "max_descent": 3.0,  # m/s
    "max_accel": 6.0,                 # m/s^2
    "max_tilt": 0.7,                  # rad
    "response_time": 0.4,             # s
    "crash_speed": 2.0,               # m/s
    "yaw": "travel",
}


def drone_type(changes=None):
    """A full drone type: the default with `changes` on top. The body `radius`
    defaults to the longest arm plus the rotor radius (amendment 10)."""
    t = dict(DEFAULT_TYPE)
    t.update(changes or {})
    t["rotors"] = dict(DEFAULT_TYPE["rotors"], **(changes or {}).get("rotors", {}))
    t.setdefault("radius", arm_length(t) + t["rotors"]["radius"])
    return t


def in_air(t, rho):
    """kT, kM, kd and kh hold at 1.225 kg/m^3 and scale with the air density
    (amendment 8). The functions below take a type as it is in the air at hand."""
    share = rho / RHO
    out = dict(t)
    for key in ("thrust_coeff", "torque_coeff", "rotor_drag", "translational_lift"):
        out[key] = t[key] * share
    return out


def arm_length(t):
    """Distance from the centre to a hub. `arm` is that length, or (amendment 2,
    4 rotors only) the two lever arms [along the nose, to the side]."""
    arm = t["rotors"]["arm"]
    return math.hypot(arm[0], arm[1]) if isinstance(arm, (list, tuple)) else arm


def rotor_positions(t):
    """Hub of rotor i at angle (i + 1/2) 360/count from the nose, counter-clockwise.
    CHOICE: the hubs are in the plane of the centre of mass (z = 0)."""
    n, arm = t["rotors"]["count"], t["rotors"]["arm"]
    if isinstance(arm, (list, tuple)):
        if n != 4:
            raise ValueError("arm [x, y] is for 4 rotors only")
        x, y = arm
        return [(x, y, 0.0), (-x, y, 0.0), (-x, -y, 0.0), (x, -y, 0.0)]
    angles = [(i + 0.5) * 2.0 * math.pi / n for i in range(n)]
    return [(arm * math.cos(a), arm * math.sin(a), 0.0) for a in angles]


def spin_directions(t):
    """+1 spins counter-clockwise seen from above; rotor 0 does, then they
    alternate round the drone (amendment 10)."""
    return [1 if i % 2 == 0 else -1 for i in range(t["rotors"]["count"])]


def hover_speed(t, g=G0):
    """n kT W^2 = m g. 0 where nothing can hover (no air)."""
    lift = t["rotors"]["count"] * t["thrust_coeff"]
    return math.sqrt(t["mass"] * g / lift) if lift > 0.0 else 0.0


# --------------------------------------------------------------------------
# Rotors and body (spec section 2)
# --------------------------------------------------------------------------

def disc_area(t):
    """S, the total area of the rotor discs."""
    return t["rotors"]["count"] * math.pi * t["rotors"]["radius"] ** 2


def hover_downwash(t, rho=RHO, g=G0):
    """v0 = sqrt(m g / (2 rho S)), momentum theory. Without air it is infinite."""
    if rho <= 0.0:
        return math.inf
    return math.sqrt(t["mass"] * g / (2.0 * rho * disc_area(t)))


def forward_lift(t, speed, u, v0, w_hover):
    """kh (u_x^2 + u_y^2) / (1 + (u_x^2 + u_y^2) / (2 v0)^2) * W / W_hover
    (amendments 1 and 8).

    The extra lift is lost downwash times blade speed: it levels off with forward
    speed instead of growing for ever, and a stopped rotor has none."""
    level = u[0] * u[0] + u[1] * u[1]
    if v0 <= 0.0 or w_hover <= 0.0:
        return 0.0
    return t["translational_lift"] * level / (1.0 + level / (2.0 * v0) ** 2) * speed / w_hover


def rotor_thrust(t, speed, u, v0, w_hover, ground_effect=1.0):
    """T = G kT W^2 - (kT/p) W u_z + forward lift, not below 0.

    u is the hub's velocity through the air in body axes. The second term: a
    propeller with pitch p "screws" forward p metres per radian, so when the air
    already comes through at u_z = p W the blades have nothing left to push on
    and G kT W^2 - (kT/p) W u_z reaches zero (for G = 1).
    """
    kt = t["thrust_coeff"]
    thrust = (ground_effect * kt * speed * speed
              - kt / t["zero_thrust_pitch"] * speed * u[2]
              + forward_lift(t, speed, u, v0, w_hover))
    return max(thrust, 0.0)


def rotor_drag_force(t, speed, u):
    """F_xy = -kd W (u_x, u_y): a spinning rotor resists moving sideways."""
    k = -t["rotor_drag"] * speed
    return (k * u[0], k * u[1], 0.0)


def body_drag_force(t, u, rho):
    """F = -0.5 rho |u| (Cx u_x, Cy u_y, Cz u_z), u in body axes."""
    cda = t["drag_area"]
    k = -0.5 * rho * norm(u)
    return (k * cda[0] * u[0], k * cda[1] * u[1], k * cda[2] * u[2])


def tumbling_torque(t, w, rho):
    """-0.5 rho a^5 |w| w with a = arm + rotor radius: air resisting the spin."""
    a = arm_length(t) + t["rotors"]["radius"]
    return scale(w, -0.5 * rho * a ** 5 * norm(w))


def rotor_momentum(t, speeds):
    """sum of s Jr W: the rotors' angular momentum about body z."""
    return t["rotor_inertia"] * sum(s * w for s, w in zip(spin_directions(t), speeds))


def rotor_terms(t, rates, speeds, accel):
    """The torques the rotors' own momentum puts on the body: -s Jr dW/dt about z
    and the gyroscopic -w x (0, 0, s Jr W). The world does not add them: they
    follow from keeping the total momentum (amendment 14). The disturbance
    estimate needs them to know what to expect."""
    spin_up = (0.0, 0.0, -rotor_momentum(t, accel))
    return sub(spin_up, cross(rates, (0.0, 0.0, rotor_momentum(t, speeds))))


def rotor_model(t, velocity, rates, speeds, ground=None, health=None,
                wake=None, centre_wake=(0.0, 0.0, 0.0), rho=RHO, g=G0):
    """Force and torque from outside on the drone, in body axes, without gravity:
    rotors, their reaction torque, the body's drag. No world is changed. The
    rotors' own momentum is not here (see rotor_terms; aw_rotor_model also
    reports the gyroscopic part). t is a type as it is in this air (in_air); rho
    and g set the body drag and the hover state.

    velocity  the centre's velocity through the air, body axes, m/s
    rates     body rates w, rad/s
    speeds    rotor speeds W_i, rad/s
    ground    ground effect factor per rotor
    health    thrust and torque factor per rotor (rotor_damage)
    wake      extra air velocity per rotor in body axes (downwash)
    centre_wake  the same at the drone's centre, for the body drag (amendment 3)
    Returns (force, torque, thrusts).
    """
    n = t["rotors"]["count"]
    ground = ground or [1.0] * n
    health = health or [1.0] * n
    spins = spin_directions(t)
    force = body_drag_force(t, sub(velocity, centre_wake), rho)
    v0 = hover_downwash(t, rho, g)
    w_hover = hover_speed(t, g)
    torque = tumbling_torque(t, rates, rho)
    thrusts = []
    for i, hub in enumerate(rotor_positions(t)):
        u = add(velocity, cross(rates, hub))  # the hub's own velocity through the air
        if wake:
            u = sub(u, wake[i])
        thrust = health[i] * rotor_thrust(t, speeds[i], u, v0, w_hover, ground[i])
        push = add((0.0, 0.0, thrust), rotor_drag_force(t, speeds[i], u))
        force = add(force, push)
        torque = add(torque, cross(hub, push))
        # the motor pushes the blades round, the air and the rotor push back
        reaction = -spins[i] * health[i] * t["torque_coeff"] * speeds[i] * speeds[i]
        torque = add(torque, (0.0, 0.0, reaction))
        thrusts.append(thrust)
    return force, torque, thrusts


def own_aero_force(t, air, speeds, rho=RHO, g=G0):
    """What the controller expects the air to do to it (amendment 6): body drag,
    rotor drag, axial inflow and forward lift, from the type's own numbers and
    the measured rotor speeds. It knows nothing of the wake, ground effect or
    damage. It is the whole force minus the thrust the mixer asked for,
    sum kT W^2 along body z. `air` is the velocity through the air, body axes.
    CHOICE: taken at the centre; the rates are left out."""
    rates = (0.0, 0.0, 0.0)
    force = rotor_model(t, air, rates, speeds, rho=rho, g=g)[0]
    return sub(force, (0.0, 0.0, t["thrust_coeff"] * sum(s * s for s in speeds)))


def motor_step(speed, command, tau_up, tau_down, h):
    """dW/dt = (W_cmd - W)/tau, solved exactly over h."""
    tau = tau_up if command > speed else tau_down
    if tau <= 0.0:
        return command
    return command + (speed - command) * math.exp(-h / tau)


# --------------------------------------------------------------------------
# Rotation (spec section 2, "Motion")
# --------------------------------------------------------------------------

def angular_momentum(q, inertia, w, rotor=0.0):
    """L = R (J w + rotor z), in world axes; rotor = sum s Jr W (amendment 14)."""
    return to_world(q, (inertia[0] * w[0], inertia[1] * w[1], inertia[2] * w[2] + rotor))


def rates_from_momentum(q, inertia, momentum, rotor=0.0):
    """w = J^-1 (R^T L - rotor z)."""
    b = to_body(q, momentum)
    return (b[0] / inertia[0], b[1] / inertia[1], (b[2] - rotor) / inertia[2])


def rotate_step(q, w, torque_body, inertia, h, rotor_before=0.0, rotor_after=0.0):
    """One substep of rotation keeping the total angular momentum.

    L = R (J w + rotor z);  L += R torque h;  q turned by the body's rate in the
    middle of the step;  w = J^-1 (R^T L - rotor z) with the rotors' momentum at
    the end. Without torque from outside L never changes, so speeding a rotor up
    turns the body the other way and a turning rotor is a gyroscope, with no
    term for either (amendment 14).
    CHOICE: the middle rate is found by turning half a step with the rate at the
    start, both using the new L (explicit midpoint).
    """
    momentum = add(angular_momentum(q, inertia, w, rotor_before),
                   scale(to_world(q, torque_body), h))
    w0 = rates_from_momentum(q, inertia, momentum, rotor_after)
    q_half = q_mul(q, q_from_rate(w0, 0.5 * h))
    w_half = rates_from_momentum(q_half, inertia, momentum, rotor_after)
    q_new = q_unit(q_mul(q, q_from_rate(w_half, h)))
    return q_new, rates_from_momentum(q_new, inertia, momentum, rotor_after)


# --------------------------------------------------------------------------
# Flight controller (spec section 3)
# --------------------------------------------------------------------------

def gains(t):
    """k_rate = 1/(2.5 tau_up), k_att = k_rate/3 (section 3) and kv =
    min(1/response_time, k_att/1.5) (amendment 6), unless the type gives them.
    ki = kv^2/40 is used by the integral controller only."""
    k_rate = t.get("k_rate", 1.0 / (2.5 * t["motor_tau_up"]))
    k_att = t.get("k_att", k_rate / 3.0)
    kv = t.get("kv", min(1.0 / t["response_time"], k_att / 1.5))
    ki = t.get("ki", kv * kv / 40.0)
    return {"k_rate": k_rate, "k_att": k_att, "kv": kv, "ki": ki}


def cut_length(x, y, limit):
    """(x, y) shortened to the given length; also says whether it was cut."""
    size = math.hypot(x, y)
    if size <= limit:
        return x, y, False
    return x * limit / size, y * limit / size, True


def velocity_setpoint(t, cmd):
    """The command cut to max_speed, max_climb and max_descent."""
    x, y, _ = cut_length(cmd[0], cmd[1], t["max_speed"])
    return (x, y, clamp(cmd[2], -t["max_descent"], t["max_climb"]))


def velocity_loop(t, k, v_set, v, integral, aero, max_thrust, g=G0, dt=DT):
    """Stage 1, once a tick. Returns (wanted force in N, new integral).

    a = kv (v_set - v) + I - aero/m.
    `aero` (world axes, N) is the force the controller knows the drone will get
    from elsewhere and cancels: its own aerodynamic force, as models 1 to 3
    cancel their drag (amendment 6), plus the disturbance estimate d_f
    (amendment 13). max_accel limits the level part of kv (v_set - v) only; then
    the tilt and the thrust limit give way, height first as on model 3.
    I belongs to the integral controller (I' = ki (v_set - v), limited to
    max_accel, frozen while a limit is active); otherwise it is zero.
    """
    error = sub(v_set, v)
    p = scale(error, k["kv"])
    px, py, limited = cut_length(p[0], p[1], t["max_accel"])
    p = (px, py, p[2])
    a = sub(add(p, integral), scale(aero, 1.0 / t["mass"]))
    up = a[2] + g                      # per kg
    if up < 0.0:                       # it cannot push itself down
        up, limited = 0.0, True
    side_x, side_y, cut = cut_length(a[0], a[1], up * math.tan(t["max_tilt"]))
    limited = limited or cut
    most = max_thrust / t["mass"]
    if up >= most:
        up, side_x, side_y, limited = most, 0.0, 0.0, True
    else:
        side_x, side_y, cut = cut_length(side_x, side_y, math.sqrt(most * most - up * up))
        limited = limited or cut
    if not limited:
        integral = add(integral, scale(error, k["ki"] * dt))
    size = norm(integral)
    if size > t["max_accel"]:
        integral = scale(integral, t["max_accel"] / size)
    return scale((side_x, side_y, up), t["mass"]), integral


def wanted_yaw(t, v_set, yaw, dt=DT):
    """Stage 2: face the direction of travel above 1 m/s of commanded level
    speed, turning the wanted yaw at most 2 rad/s. Otherwise hold."""
    if t.get("yaw", "travel") != "travel" or math.hypot(v_set[0], v_set[1]) <= 1.0:
        return yaw
    change = wrap_angle(math.atan2(v_set[1], v_set[0]) - yaw)
    return wrap_angle(yaw + clamp(change, -2.0 * dt, 2.0 * dt))


def attitude_from(axis, yaw):
    """The attitude whose z axis is `axis` and whose heading is `yaw`.
    y = z cross x_c, x = y cross z, with x_c the level heading vector
    (amendment 10, as Mellinger and Kumar 2011)."""
    x_c = (math.cos(yaw), math.sin(yaw), 0.0)
    side = unit(cross(axis, x_c), fallback=(-math.sin(yaw), math.cos(yaw), 0.0))
    return q_from_axes(cross(side, axis), side, axis)


def attitude_rates(q, axis, yaw, k_att):
    """Stage 3: body rates that turn q towards (thrust axis, yaw), tilt first.

    Split the error into the shortest tilt that brings the z axis onto `axis`
    and the turn about that axis that is left, and ask for only 0.4 of the turn
    (Brescianini, Hehn and D'Andrea 2013). For a small error, 2 * vector part of
    the error quaternion is the error angle, so rates = 2 k_att * that part.
    """
    full = attitude_from(axis, yaw)
    z_now = to_world(q, (0.0, 0.0, 1.0))
    tilted = q_mul(q_between(z_now, axis), q)         # tilt only
    turn = q_mul(q_conj(tilted), full)                # (c, 0, 0, s), about z
    if turn[0] < 0.0:
        turn = (-turn[0], -turn[1], -turn[2], -turn[3])
    half = 0.4 * math.atan2(turn[3], turn[0])
    target = q_mul(tilted, (math.cos(half), 0.0, 0.0, math.sin(half)))
    error = q_mul(q_conj(q), target)
    k = 2.0 * k_att if error[0] >= 0.0 else -2.0 * k_att
    return (clamp(k * error[1], -10.0, 10.0),
            clamp(k * error[2], -10.0, 10.0),
            clamp(k * error[3], -3.0, 3.0))


# Disturbance estimates (amendment 13), in the spirit of incremental dynamic
# inversion. What really happened to the drone, minus what its own numbers say
# its rotors and the air should have done, is something it did not know about: a
# weak rotor, the wake of another drone. A low-pass filter of that difference is
# then cancelled.

def torque_disturbance(old, inertia, w_before, w_after, expected, tau, h, limit):
    """d_t += (1 - exp(-h/T_t)) (J dw/h + w x J w - expected torque - d_t), once
    a substep, with w at the start of the substep (amendment 30). Cut per axis to
    `limit`."""
    spun = tuple(inertia[i] * w_before[i] for i in range(3))
    seen = add(tuple(inertia[i] * (w_after[i] - w_before[i]) / h for i in range(3)),
               cross(w_before, spun))
    share = 1.0 - math.exp(-h / tau)
    new = add(old, scale(sub(sub(seen, expected), old), share))
    return tuple(clamp(new[i], -limit[i], limit[i]) for i in range(3))


def force_disturbance(old, mass, v_before, v_after, g, expected, tau, dt, limit):
    """d_f += (1 - exp(-dt/T_f)) (m dv/dt + m g z - expected force - d_f), once a
    tick, world axes. Cut by length to `limit`."""
    seen = add(scale(sub(v_after, v_before), mass / dt), (0.0, 0.0, mass * g))
    share = 1.0 - math.exp(-dt / tau)
    new = add(old, scale(sub(sub(seen, expected), old), share))
    size = norm(new)
    return scale(new, limit / size) if size > limit else new


def torque_limits(t):
    """What the rotors can give about each axis: half of them full and half
    stopped, at max_rotor_speed."""
    full = t["max_rotor_speed"] ** 2
    hubs = rotor_positions(t)
    thrust = t["thrust_coeff"] * full
    return (thrust * sum(abs(h[1]) for h in hubs) / 2.0,
            thrust * sum(abs(h[0]) for h in hubs) / 2.0,
            len(hubs) / 2.0 * t["torque_coeff"] * full)


def rate_torque(inertia, w_set, w, k_rate):
    """Stage 4: torque = J k_rate (w_set - w) + w x J w."""
    jw = (inertia[0] * w[0], inertia[1] * w[1], inertia[2] * w[2])
    gyro = cross(w, jw)
    return tuple(inertia[i] * k_rate * (w_set[i] - w[i]) + gyro[i] for i in range(3))


def invert(m):
    """Inverse of a small square matrix (Gauss-Jordan with pivoting)."""
    n = len(m)
    a = [list(row) + [1.0 if i == j else 0.0 for j in range(n)] for i, row in enumerate(m)]
    for col in range(n):
        pivot = max(range(col, n), key=lambda r: abs(a[r][col]))
        a[col], a[pivot] = a[pivot], a[col]
        a[col] = [x / a[col][col] for x in a[col]]
        for r in range(n):
            if r != col:
                factor = a[r][col]
                a[r] = [x - factor * y for x, y in zip(a[r], a[col])]
    return [row[n:] for row in a]


def allocation_inverse(t):
    """Stage 5, made at start. The ideal rotor i with thrust T_i gives total
    thrust T_i, torques (y_i T_i, -x_i T_i) and yaw -s_i (kM/kT) T_i. A is that
    4 x n map and B = A^T (A A^T)^-1 its pseudo-inverse."""
    ratio = t["torque_coeff"] / t["thrust_coeff"]
    hubs, spins = rotor_positions(t), spin_directions(t)
    a = [[1.0] * len(hubs),
         [h[1] for h in hubs],
         [-h[0] for h in hubs],
         [-s * ratio for s in spins]]
    n = len(hubs)
    aat = [[sum(a[i][k] * a[j][k] for k in range(n)) for j in range(4)] for i in range(4)]
    inv = invert(aat)
    return [[sum(a[r][k] * inv[r][c] for r in range(4)) for c in range(4)] for k in range(n)]


def mix(b, thrust, torque, low, high):
    """Rotor thrusts for a total thrust and three torques, each in [low, high[i]].
    Give up yaw first, then move the collective, then scale roll and pitch.
    The largest share of the yaw part (0 to 1) that brings every rotor into its range is
    kept, also when the rest alone would not fit (amendment 30); `high` may differ per rotor."""
    n = len(b)
    base = [b[i][0] * thrust + b[i][1] * torque[0] + b[i][2] * torque[1] for i in range(n)]
    yaw = [b[i][3] * torque[2] for i in range(n)]
    full = [base[i] + yaw[i] for i in range(n)]
    if all(low <= full[i] <= high[i] for i in range(n)):
        return full
    smallest, largest = 0.0, 1.0        # shares of yaw for which every rotor fits
    for i in range(n):
        if yaw[i] == 0.0:
            if not low <= base[i] <= high[i]:
                largest = -1.0
            continue
        ends = sorted(((low - base[i]) / yaw[i], (high[i] - base[i]) / yaw[i]))
        smallest, largest = max(smallest, ends[0]), min(largest, ends[1])
    if smallest <= largest:
        return [base[i] + largest * yaw[i] for i in range(n)]
    # no yaw at all; move every rotor by the same amount if that is enough
    least = max(low - base[i] for i in range(n))       # shift needed upwards
    most = min(high[i] - base[i] for i in range(n))    # shift allowed upwards
    if least <= most:
        shift = clamp(0.0, least, most)
        return [x + shift for x in base]
    # roll and pitch alone are too wide: shrink them about the collective
    collective = [b[i][0] * thrust for i in range(n)]
    part = [base[i] - collective[i] for i in range(n)]
    spread = max(part) - min(part)
    room = min(high) - low
    k = min(1.0, room / spread) if spread > 0.0 else 1.0
    shift = min(high[i] - collective[i] - k * part[i] for i in range(n))
    return [clamp(collective[i] + k * part[i] + shift, low, high[i]) for i in range(n)]


# --------------------------------------------------------------------------
# Wind (spec section 4)
# --------------------------------------------------------------------------

def shear(z, z0):
    """ln((z + z0)/z0) / ln((10 + z0)/z0): 1 at 10 m, 0 at the ground."""
    if z0 <= 0.0:
        return 1.0
    return math.log((max(z, 0.0) + z0) / z0) / math.log((10.0 + z0) / z0)


def energy_below(x):
    """Share of the turbulence energy at wave numbers below x = L k, for
    E ~ x^4 / (1 + x^2)^3. The integral from 0 to infinity is 3 pi/16 and the
    antiderivative is (3/8) atan x - (5x^3 + 3x) / (8 (1 + x^2)^2)."""
    part = 0.375 * math.atan(x) - (5.0 * x ** 3 + 3.0 * x) / (8.0 * (1.0 + x * x) ** 2)
    return part / (3.0 * math.pi / 16.0)


def wave_number(share, length):
    """k with energy_below(L k) = share (bisection)."""
    low, high = 0.0, 1.0
    while energy_below(high) < share:
        high *= 2.0
    for _ in range(80):
        mid = 0.5 * (low + high)
        low, high = (mid, high) if energy_below(mid) < share else (low, mid)
    return 0.5 * (low + high) / length


def random_direction(rng):
    z = rng.uniform(-1.0, 1.0)
    a = rng.uniform(0.0, 2.0 * math.pi)
    r = math.sqrt(1.0 - z * z)
    return (r * math.cos(a), r * math.sin(a), z)


def make_waves(seed, sigma, length=20.0, gust_time=4.0, count=WAVES):
    """This file's own generator (the engine's random keys are not in the spec).
    One wave per equal share of energy, taken at the middle of its share.

    The waves come in 16 sets of three perpendicular directions (a, b, c), with
    (k, e) = (a, b), (b, c), (c, a) (amendment 7). Each e is across its k, and
    in every set the three e are perpendicular unit vectors, so
    sum e_i e_j = 16 delta_ij exactly: with A = sigma sqrt(6/48) each axis gets
    the mean square 16 A^2/2 = sigma^2 for any seed.
    CHOICE: a set takes three neighbouring wave numbers."""
    rng = random.Random(seed)
    waves = []
    for i in range(count):
        if i % 3 == 0:  # a new random frame
            a = random_direction(rng)
            b = unit(cross(a, random_direction(rng)))
            frame = (a, b, cross(a, b))
        size = wave_number((i + 0.5) / count, length)
        waves.append({"k": list(scale(frame[i % 3], size)), "e": list(frame[(i + 1) % 3]),
                      "amp": sigma * math.sqrt(6.0 / count),
                      "phase": rng.uniform(0.0, 2.0 * math.pi),
                      "omega": rng.gauss(0.0, 1.0 / gust_time)})
    return waves


def turbulence(waves, x, time, carry):
    """sum of A e cos(k . (x - U t) + f + W t): a pure function of place and time."""
    px = x[0] - carry[0] * time
    py = x[1] - carry[1] * time
    pz = x[2] - carry[2] * time
    u = v = w = 0.0
    for wave in waves:
        k, e = wave["k"], wave["e"]
        c = wave["amp"] * math.cos(k[0] * px + k[1] * py + k[2] * pz
                                   + wave["phase"] + wave["omega"] * time)
        u += c * e[0]
        v += c * e[1]
        w += c * e[2]
    return (u, v, w)


class Wind:
    """Steady wind with height profile, box zones and the turbulence field."""

    def __init__(self, spec, seed):
        spec = spec or {}
        steady = list(spec.get("steady", [0.0, 0.0])) + [0.0]
        self.steady = (steady[0], steady[1], spec.get("steady_z", steady[2]))  # at 10 m
        self.z0 = spec.get("roughness", 0.1)
        self.zones = spec.get("zones", [])
        sigma = spec.get("gust_strength", 0.0)
        waves = spec.get("waves")
        if isinstance(waves, str):  # a JSON file, for example dumped by the engine
            waves = json.loads(Path(waves).read_text(encoding="utf-8"))
        if isinstance(waves, dict):
            waves = waves["waves"]
        if waves:
            waves = [dict({"amp": sigma * math.sqrt(6.0 / len(waves))}, **w) for w in waves]
        elif sigma > 0.0:
            waves = make_waves(seed, sigma, spec.get("gust_length", 20.0),
                               spec.get("gust_time", 4.0))
        self.waves = waves or []

    def at(self, x, time):
        total = scale(self.steady, shear(x[2], self.z0))
        for zone in self.zones:  # "added as before": rect zones, any height given
            if (zone["x"] <= x[0] <= zone["x"] + zone["w"]
                    and zone["y"] <= x[1] <= zone["y"] + zone["h"]
                    and zone.get("z0", 0.0) <= x[2] <= zone.get("z1", math.inf)):
                wind = list(zone.get("wind", [0.0, 0.0])) + [0.0]
                total = add(total, (wind[0], wind[1], zone.get("wind_z", wind[2])))
        if self.waves:
            total = add(total, turbulence(self.waves, x, time, self.steady))
        return total


# --------------------------------------------------------------------------
# Downwash and ground effect (spec section 5)
# --------------------------------------------------------------------------

def wake_start(thrust, disc_area, rho=RHO):
    """Momentum theory: induced speed v0 = sqrt(T/(2 rho S)); the far wake moves
    twice as fast, w0 = 2 v0, in a jet of half the disc area, D = sqrt(2 S/pi)."""
    if rho <= 0.0:  # no air, no wake
        return 0.0, 0.0
    v0 = math.sqrt(max(thrust, 0.0) / (2.0 * rho * disc_area))
    return 2.0 * v0, math.sqrt(2.0 * disc_area / math.pi)


def wake_speed(s, y, w0, diameter):
    """Turbulent round jet, s along the axis and y from it."""
    if s <= 0.0 or w0 <= 0.0 or s >= 50.0 * diameter:
        return 0.0
    speed = w0 * min(1.0, 6.0 * diameter / s)
    half = max(0.5 * diameter, 0.1 * s)          # radius where the speed is half
    speed *= math.exp(-math.log(2.0) * (y / half) ** 2)
    if s > 40.0 * diameter:                      # CHOICE: smooth step from 40 to 50 D
        f = (s - 40.0 * diameter) / (10.0 * diameter)
        speed *= 1.0 - f * f * (3.0 - 2.0 * f)
    return speed


def ground_effect(rotor_radius, height):
    """Cheeseman and Bennett: G = 1 / (1 - (R/(4 z))^2), z at least R/2."""
    z = max(height, 0.5 * rotor_radius)
    r = rotor_radius / (4.0 * z)
    return 1.0 / (1.0 - r * r)


# --------------------------------------------------------------------------
# Battery (spec section 7)
# --------------------------------------------------------------------------

CELL_CURVE = [(0.0, 3.0), (0.10, 3.5), (0.40, 3.75), (0.80, 3.95), (1.0, 4.2)]


def open_voltage_per_cell(charge):
    """Straight pieces through the points of the spec; charge 0..1."""
    charge = clamp(charge, 0.0, 1.0)
    for (c0, v0), (c1, v1) in zip(CELL_CURVE, CELL_CURVE[1:]):
        if charge <= c1:
            return v0 + (v1 - v0) * (charge - c0) / (c1 - c0)
    return CELL_CURVE[-1][1]


def loaded_voltage(v_open, resistance, power):
    """V = V_open - R P / V, the upper root of V^2 - V_open V + R P = 0.
    CHOICE: if the pack cannot give that power, the voltage of maximum power."""
    inside = v_open * v_open - 4.0 * resistance * power
    return 0.5 * (v_open + math.sqrt(max(inside, 0.0)))


def electric_power(t, speeds, health, idle, efficiency):
    """P = sum kM W^3 / efficiency + idle: shaft power is torque times speed."""
    shaft = sum(h * t["torque_coeff"] * w ** 3 for w, h in zip(speeds, health))
    return shaft / efficiency + idle


# --------------------------------------------------------------------------
# Ground and tops (spec section 6, amendments 16, 20 and 24)
# --------------------------------------------------------------------------

def contact_points(t):
    """In this order: a foot under each hub, skid_height below it; then each
    rotor tip, one rotor radius further out than the hub, in the rotor plane."""
    radius = t["rotors"]["radius"]
    hubs = rotor_positions(t)
    feet = [(x, y, -t["skid_height"]) for x, y, _ in hubs]
    tips = [scale(hub, 1.0 + radius / math.hypot(hub[0], hub[1])) for hub in hubs]
    return feet + tips


def point_heights(t, pos, q):
    """World position of every contact point."""
    return [add(pos, to_world(q, p)) for p in contact_points(t)]


def touching(t, pos, q, surfaces=None):
    """Is any contact point within 1 mm of its surface, or below it (amendment 24)?
    surfaces: one height per contact point; None means the ground, z = 0."""
    points = point_heights(t, pos, q)
    surfaces = surfaces or [0.0] * len(points)
    return any(p[2] - s < 0.001 for p, s in zip(points, surfaces))


def turn_of(q, inertia, impulse_torque):
    """The change of the world angular velocity an angular impulse makes."""
    b = to_body(q, impulse_torque)
    return to_world(q, (b[0] / inertia[0], b[1] / inertia[1], b[2] / inertia[2]))


def give_at(t, q, r, n):
    """How much the speed of the point r (world, from the centre) along n changes
    per unit of impulse along n: 1/m + n . ((I^-1 (r x n)) x r)."""
    return 1.0 / t["mass"] + dot(cross(turn_of(q, t["inertia"], cross(r, n)), r), n)


def ground_contact(t, pos, q, v, w, surfaces=None):
    """The contact of one substep, after the motion, with the ground and tops.

    Two passes over the points below their surface, in order, each acting on one
    that still moves into it: a normal impulse j = -(1 + e) v_n / k, then
    friction against the sliding there, at most 0.5 j. e is decided once for all
    points together: 0.3 when the centre moves down faster than 0.2 m/s before
    the first pass, else 0 (amendment 20). Then the drone is lifted until its
    deepest point is on its surface. The rotors' momentum does not change in an
    impulse, so only the body's inertia appears.
    Returns (pos, v, w, fastest approach of a point before the first pass, hit).
    CHOICE: friction is found after the normal impulse, with k along the
    direction of sliding.
    """
    spin = to_world(q, w)
    surfaces = surfaces or [0.0] * len(contact_points(t))
    below, deepest, approach = [], 0.0, 0.0
    bounce = 0.3 if v[2] < -0.2 else 0.0
    for point, surface in zip(contact_points(t), surfaces):
        r = to_world(q, point)
        height = pos[2] + r[2] - surface
        if height < 0.0:
            below.append(r)
            deepest = max(deepest, -height)
            approach = max(approach, -add(v, cross(spin, r))[2])
    if not below:
        return pos, v, w, 0.0, False

    up = (0.0, 0.0, 1.0)
    for _ in range(2):
        for r in below:
            speed = add(v, cross(spin, r))[2]
            if speed >= 0.0:
                continue
            j = -(1.0 + bounce) * speed / give_at(t, q, r, up)
            v = add(v, scale(up, j / t["mass"]))
            spin = add(spin, turn_of(q, t["inertia"], cross(r, scale(up, j))))

            moving = add(v, cross(spin, r))
            slide = (moving[0], moving[1], 0.0)
            if norm(slide) > 1e-12:
                along = scale(unit(slide), -1.0)
                size = min(norm(slide) / give_at(t, q, r, along), 0.5 * j)
                impulse = scale(along, size)
                v = add(v, scale(impulse, 1.0 / t["mass"]))
                spin = add(spin, turn_of(q, t["inertia"], cross(r, impulse)))
    return (pos[0], pos[1], pos[2] + deepest), v, to_body(q, spin), approach, True


def at_rest(t, pos, q, v, w, thrust, weight, surfaces=None):
    """All feet or all rotor tips within 1 mm of their surface, speed under
    0.05 m/s, rates under 0.5 rad/s and thrust under 0.999 of the weight
    (amendments 16 and 20): it stands still. Or any points that have the centre
    between them, seen from above: a drone on its side (amendment 31)."""
    n = t["rotors"]["count"]
    points = point_heights(t, pos, q)
    surfaces = surfaces or [0.0] * len(points)
    down = [abs(p[2] - s) <= 0.001 for p, s in zip(points, surfaces)]
    return (thrust < 0.999 * weight and norm(v) < 0.05 and norm(w) < 0.5
            and (all(down[:n]) or all(down[n:])
                 or centre_between([(p[0] - pos[0], p[1] - pos[1])
                                    for p, is_down in zip(points, down) if is_down])))


def centre_between(points):
    """Has every point (x, y from the centre) another one strictly to its left and
    another strictly to its right, as seen from the centre? Needs at least 3."""
    turns = [[a[0] * b[1] - a[1] * b[0] for b in points] for a in points]
    return len(points) >= 3 and all(max(row) > 0.0 > min(row) for row in turns)


# --------------------------------------------------------------------------
# Obstacles, world edges and other drones (amendment 25)
# --------------------------------------------------------------------------

def box_contact(box, centre, radius):
    """The ball of the body against a box (x0, x1, y0, y1, z0, z1). Returns
    (normal from the box to the centre, depth) or None if they do not overlap.
    With the centre inside, the nearest face counts, the bottom only if the box
    does not stand on the ground."""
    x0, x1, y0, y1, z0, z1 = box
    near = (clamp(centre[0], x0, x1), clamp(centre[1], y0, y1), clamp(centre[2], z0, z1))
    away = sub(centre, near)
    gap = norm(away)
    if gap > 1e-12:
        return (scale(away, 1.0 / gap), radius - gap) if gap < radius else None
    faces = [(centre[0] - x0, (-1.0, 0.0, 0.0)), (x1 - centre[0], (1.0, 0.0, 0.0)),
             (centre[1] - y0, (0.0, -1.0, 0.0)), (y1 - centre[1], (0.0, 1.0, 0.0)),
             (z1 - centre[2], (0.0, 0.0, 1.0))]
    if z0 > 0.0:
        faces.append((centre[2] - z0, (0.0, 0.0, -1.0)))
    depth, normal = min(faces, key=lambda f: f[0])
    return normal, radius + depth


def rim_point(q, radius, towards):
    """Where the impulse acts: `radius` from the centre along the part of the
    direction to the obstacle that lies in the rotor plane; at the centre if
    there is none."""
    up = to_world(q, (0.0, 0.0, 1.0))
    flat = sub(towards, scale(up, dot(towards, up)))
    size = norm(flat)
    return scale(flat, radius / size) if size > 1e-9 else ZERO


def bump(first, second, normal):
    """One impulse pass between the drone `first` and `second` (None: a thing
    that does not move). `normal` points towards `first`. Bounce 0.3 if the two
    touching points close faster than 0.2 m/s, else 0; friction 0.5."""
    bodies = [(first, rim_point(first.q, first.type["radius"], scale(normal, -1.0)), 1.0)]
    if second is not None:
        bodies.append((second, rim_point(second.q, second.type["radius"], normal), -1.0))

    def relative():
        total = ZERO
        for d, r, sign in bodies:
            total = add(total, scale(add(d.vel, cross(to_world(d.q, d.w), r)), sign))
        return total

    def give(n):
        return sum(give_at(d.type, d.q, r, n) for d, r, _ in bodies)

    def push(impulse):
        for d, r, sign in bodies:
            part = scale(impulse, sign)
            d.vel = add(d.vel, scale(part, 1.0 / d.type["mass"]))
            spin = add(to_world(d.q, d.w), turn_of(d.q, d.type["inertia"], cross(r, part)))
            d.w = to_body(d.q, spin)

    closing = -dot(relative(), normal)
    if closing <= 0.0:
        return
    judged = closing
    if CHOICES["bump_bounce"] == "centre":
        judged = -dot(sub(first.vel, second.vel if second else ZERO), normal)
    j = (1.0 + (0.3 if judged > 0.2 else 0.0)) * closing / give(normal)
    push(scale(normal, j))
    moving = relative()
    slide = sub(moving, scale(normal, dot(moving, normal)))
    if norm(slide) > 1e-12:
        along = scale(unit(slide), -1.0)
        push(scale(along, min(norm(slide) / give(along), 0.5 * j)))


def closing_speed(first, second, normal):
    """How fast the two touching points come together."""
    speed = ZERO
    for d, towards, sign in ((first, scale(normal, -1.0), 1.0), (second, normal, -1.0)):
        if d is not None:
            r = rim_point(d.q, d.type["radius"], towards)
            speed = add(speed, scale(add(d.vel, cross(to_world(d.q, d.w), r)), sign))
    return -dot(speed, normal)


# --------------------------------------------------------------------------
# The world
# --------------------------------------------------------------------------

KINDS = {"none": 0, "velocity": 1, "turn": 2, "velocity3": 3, "turn3": 4,
         "attitude": 5, "rates": 6, "motors": 7}


class Drone:
    def __init__(self, ident, spec, start, g, rho):
        nominal = drone_type(spec)
        if nominal.get("commands") == "turn":
            raise ValueError("model 4 does not fly turn-command drones")
        t = in_air(nominal, rho)  # CHOICE: the controller knows these values too
        self.id, self.type = ident, t
        self.n = t["rotors"]["count"]
        self.gains = gains(t)
        self.b = allocation_inverse(nominal)  # kM/kT does not depend on the air
        self.pos = (float(start["x"]), float(start["y"]), float(start.get("z", 5.0)))
        self.vel = (0.0, 0.0, 0.0)
        self.q = q_from_yaw(start.get("heading", 0.0))
        self.w = (0.0, 0.0, 0.0)
        # CHOICE: the drone starts already hovering, as model 3 starts with hover thrust.
        self.speeds = [hover_speed(t, g)] * self.n
        self.integral = ZERO           # integral controller only
        # disturbance estimates and what one tick needs to make the force one
        self.d_torque, self.d_force = ZERO, ZERO   # N m body, N world
        self.t_torque = t["motor_tau_up"]          # s
        self.t_force = 1.0 / self.gains["k_att"]   # s
        self.torque_limit = torque_limits(t)
        self.vel_before = ZERO                     # velocity when the tick began
        self.force_sum, self.samples = ZERO, 0     # expected force over the substeps
        self.touched = False                       # held for the rest of the tick
        self.yaw = wrap_angle(start.get("heading", 0.0))
        self.kind = KINDS["velocity3"]   # AW_CMD_NONE at the start: velocity 0
        self.cmd = (0.0, 0.0, 0.0, 0.0)
        self.force = (0.0, 0.0, t["mass"] * g)  # wanted force, world, from the velocity loop
        # faults
        self.health = [1.0] * self.n
        self.stopped = [False] * self.n
        self.motor_weak = 1.0
        self.failed = False      # drone_failure: motors off, lost at the next touch
        self.crashed = False
        self.out = None          # "crash", "failure" or "battery": out of play, a wreck
        self.still = False       # a wreck that has come to rest
        self.touching_since = {}  # thing -> last tick it was touched (events)
        # battery
        battery = t.get("battery")
        if battery and "capacity_wh" not in battery:
            raise ValueError("a battery block needs capacity_wh")
        self.charge = float((battery or {}).get("charge", 1.0))  # "charge": not in the spec
        self.voltage = 3.8 * battery.get("cells", 4) if battery else 3.8
        self.power = 0.0
        # for the wake and the outputs
        self.thrusts = [t["mass"] * g / self.n] * self.n
        self.wake = [(0.0, 0.0, 0.0)] * self.n   # world, per rotor
        self.centre_wake = (0.0, 0.0, 0.0)       # world, for the body drag
        self.wind = (0.0, 0.0, 0.0)

    def top_speed(self):
        """Top rotor speed scales with V / (3.8 cells), at most 1.1."""
        t = self.type
        battery = t.get("battery")
        if not battery:
            return t["max_rotor_speed"]
        return t["max_rotor_speed"] * min(self.voltage / (3.8 * battery.get("cells", 4)), 1.1)

    def nominal_thrust(self):
        """All rotors at max_rotor_speed. CHOICE: what "thrust 0..1" is a share
        of, and the thrust limit of the velocity loop."""
        t = self.type
        return self.n * t["thrust_coeff"] * t["max_rotor_speed"] ** 2


class World:
    def __init__(self, scenario, seed=1):
        world = scenario.get("world", {})
        self.substeps = int(scenario.get("substeps", 4))
        if not 1 <= self.substeps <= 20:
            raise ValueError("substeps must be 1 to 20")
        self.rho = scenario.get("air_density", RHO)
        self.g = scenario.get("gravity", G0)          # not a spec key: for check 5
        self.ground = scenario.get("ground_contact", True)  # likewise
        self.downwash = scenario.get("downwash", True)
        self.width, self.depth = world.get("width"), world.get("height")
        # a world with no size (unit tests, checks.py) has no edges and no ceiling
        self.ceiling = world.get("ceiling", 50.0 if self.width else math.inf)
        self.collisions = scenario.get("collisions", "crash") != "ignore"
        self.obstacles = []
        for o in scenario.get("obstacles", []):
            if o.get("type") != "rect":
                raise ValueError("only rect obstacles are modelled here")
            self.obstacles.append((o["x"], o["x"] + o["w"], o["y"], o["y"] + o["h"],
                                   o.get("z0", 0.0), o.get("z1", self.ceiling)))
        self.highest = max([0.0] + [b[5] for b in self.obstacles if self.collisions])
        self.events = []
        self.wind = Wind(scenario.get("wind"), scenario.get("seed", seed))
        start_z = world.get("start_altitude", 5.0)
        self.drones = [Drone(d["id"], scenario["drone_types"][d["type"]],
                             dict({"z": start_z}, **d), self.g, self.rho)
                       for d in sorted(scenario["drones"], key=lambda d: d["id"])]
        self.tick = 0
        self.faults = []  # (start tick, end tick or None, drone id, fault, rotor, strength)
        for f in scenario.get("faults", []):
            targets = [d.id for d in self.drones] if f["drone"] == "all" else [f["drone"]]
            start = round(f["at"] * PHYSICS_HZ)
            end = start + round(f["duration"] * PHYSICS_HZ) if f.get("duration") else None
            if f["fault"].startswith("rotor_"):
                if any(not 0 <= f.get("beam", 0) < self.drone(i).n for i in targets):
                    raise ValueError(f"a drone has no rotor {f.get('beam')}")
            for ident in targets:
                self.faults.append((start, end, ident, f["fault"], f.get("beam", 0),
                                    f.get("strength")))
        if self.ground:  # a drone that starts with a foot below its surface stands
            for d in self.drones:
                feet = point_heights(d.type, d.pos, d.q)[:d.n]
                lift = max(self.surface_under(p, p[2]) - p[2] for p in feet)
                if lift > 0.0:
                    d.pos = (d.pos[0], d.pos[1], d.pos[2] + lift)

    def surface_under(self, point, z_before):
        """The ground, or with collisions on the highest top under the point that
        the point was not more than 1 cm below at the start (amendment 24)."""
        surface = 0.0
        if self.collisions:
            for x0, x1, y0, y1, _, z1 in self.obstacles:
                if x0 <= point[0] <= x1 and y0 <= point[1] <= y1 and z_before >= z1 - 0.01:
                    surface = max(surface, z1)
        return surface

    def drone(self, ident):
        return next(d for d in self.drones if d.id == ident)

    def command(self, ident, kind, a=0.0, b=0.0, c=0.0, d=0.0):
        """AW_CMD_*: velocity (vx, vy), velocity3 (vx, vy, vz), attitude (roll,
        pitch, yaw rate, thrust), rates (three rates, thrust), motors (4 levels)."""
        drone = self.drone(ident)
        kind = KINDS[kind] if isinstance(kind, str) else kind
        if kind == KINDS["none"]:
            return
        if kind in (KINDS["turn"], KINDS["turn3"]):
            raise ValueError("model 4 does not fly turn-command drones")
        if kind not in KINDS.values():
            raise ValueError(f"unknown command kind {kind}")
        if kind == KINDS["motors"] and drone.n != 4:
            raise ValueError("motor commands are for 4-rotor drones only")
        if kind == KINDS["velocity"]:
            kind, c = KINDS["velocity3"], 0.0
        # numbers outside their range are cut to it (core/include/aeroweave.h)
        if kind == KINDS["attitude"]:
            a, b, _ = cut_length(a, b, drone.type["max_tilt"])
            c, d = clamp(c, -3.0, 3.0), clamp(d, 0.0, 1.0)
        elif kind == KINDS["rates"]:
            a, b = clamp(a, -10.0, 10.0), clamp(b, -10.0, 10.0)
            c, d = clamp(c, -3.0, 3.0), clamp(d, 0.0, 1.0)
        elif kind == KINDS["motors"]:
            a, b, c, d = (clamp(x, 0.0, 1.0) for x in (a, b, c, d))
        drone.kind, drone.cmd = kind, (a, b, c, d)

    def fault(self, ident, kind, rotor=0, strength=None, on=True):
        """on=False ends the fault (amendment 29: the rotor works again)."""
        drone = self.drone(ident)
        strength = 0.5 if strength is None else clamp(strength, 0.0, 1.0)
        if kind == "drone_failure":
            drone.failed = drone.failed or on
        elif kind == "motor_weak":
            drone.motor_weak = strength if on else 1.0
        elif kind == "rotor_failure":
            drone.stopped[rotor] = on
        elif kind == "rotor_damage":
            drone.health[rotor] = strength if on else 1.0
        else:
            raise ValueError(f"unknown fault {kind}")

    def lose(self, d, cause):
        """Out of play at once; the wreck falls with its motors off (amendment 26)."""
        d.out = cause
        d.crashed = d.crashed or cause == "crash"
        self.events.append({"t": self.tick * DT, "drone": d.id, "what": "lost", "cause": cause})

    def collided(self, d, thing, crash):
        """One event per contact: the next only after 0.1 s without touching."""
        last = d.touching_since.get(thing)
        d.touching_since[thing] = self.tick
        if crash or last is None or self.tick - last > PHYSICS_HZ // 10:
            self.events.append({"t": self.tick * DT, "drone": d.id, "what": "collision",
                                "with": thing})

    # ---- once a tick ------------------------------------------------------

    def step_tick(self):
        time = self.tick * DT
        for start, end, ident, kind, rotor, strength in self.faults:
            if end == self.tick:
                self.fault(ident, kind, rotor, strength, on=False)
        for start, end, ident, kind, rotor, strength in self.faults:
            if start == self.tick:
                self.fault(ident, kind, rotor, strength)
        for d in self.drones:  # wind at the centre, once per tick
            d.wind = self.wind.at(d.pos, time)
        self.update_wakes()    # from everyone's state at the start of the tick
        for d in self.drones:
            self.update_battery(d)
            if not d.out:
                self.outer_loop(d)
        h = DT / self.substeps
        for d in self.drones:
            for _ in range(self.substeps):
                if not d.still:
                    self.substep(d, h)
        self.body_contacts()   # once per tick, after everyone moved (amendment 25)
        self.tick += 1

    def body_contacts(self):
        """Obstacles, world edges, the ceiling and other drones."""
        found = []  # (drone, other drone or None, thing, normal, depth)
        for d in self.drones:
            if d.still:
                continue
            radius = d.type["radius"]
            if self.collisions:
                for k, box in enumerate(self.obstacles):
                    if box[5] > d.pos[2] + 0.01:
                        hit = box_contact(box, d.pos, radius)
                        if hit:
                            found.append((d, None, ("obstacle", k)) + hit)
            if self.width:
                for k, (depth, normal) in enumerate((
                        (radius - d.pos[0], (1.0, 0.0, 0.0)),
                        (d.pos[0] + radius - self.width, (-1.0, 0.0, 0.0)),
                        (radius - d.pos[1], (0.0, 1.0, 0.0)),
                        (d.pos[1] + radius - self.depth, (0.0, -1.0, 0.0)))):
                    if depth > 0.0:
                        found.append((d, None, ("edge", k), normal, depth))
        if self.collisions:
            live = [d for d in self.drones if not d.out]
            for i, a in enumerate(live):
                for b in live[i + 1:]:
                    apart = sub(a.pos, b.pos)
                    depth = a.type["radius"] + b.type["radius"] - norm(apart)
                    if depth > 0.0:
                        found.append((a, b, ("drone", a.id, b.id),
                                      unit(apart, (1.0, 0.0, 0.0)), depth))

        # crashes are judged for all pairs before any impulse, each by its own limit
        crashed, touched = [], []
        for a, b, thing, normal, _ in found:
            speed = closing_speed(a, b, normal)
            for d in (a, b):
                if d is None or d.out:
                    continue
                fast = self.collisions and speed > d.type["crash_speed"]
                self.collided(d, thing, fast)
                if fast:
                    crashed.append(d)
                touched.append(d)

        for a, b, thing, normal, depth in found:
            bump(a, b, normal)
            share = 1.0 if b is None else b.type["mass"] / (a.type["mass"] + b.type["mass"])
            a.pos = add(a.pos, scale(normal, depth * share))
            if b is not None:
                b.pos = sub(b.pos, scale(normal, depth * (1.0 - share)))

        for d in self.drones:  # the ceiling: a height limit, not a thing
            if d.pos[2] > self.ceiling and not d.still:
                if not d.out:
                    self.collided(d, ("ceiling",), False)
                d.pos = (d.pos[0], d.pos[1], self.ceiling)
                d.vel = (d.vel[0], d.vel[1], min(d.vel[2], 0.0))

        for d in touched:
            if CHOICES["bump_holds"] == "yes":
                d.touched = True   # a bump: the estimates are held (amendment 13)
            if not d.out:
                if d in crashed:
                    self.lose(d, "crash")
                elif d.failed:
                    self.lose(d, "failure")

    def update_wakes(self):
        if len(self.drones) < 2:
            return
        sources = []
        for d in self.drones:
            if not self.downwash or d.out:
                continue
            up = to_world(d.q, (0.0, 0.0, 1.0))
            area = disc_area(d.type)
            if CHOICES["wake_thrust"] == "no_wake":
                air = to_body(d.q, sub(d.vel, d.wind))
                _, _, thrusts = rotor_model(d.type, air, d.w, d.speeds,
                                            ground=self.ground_factors(d),
                                            health=d.health, rho=self.rho, g=self.g)
            else:
                thrusts = d.thrusts
            w0, diameter = wake_start(sum(thrusts), area, self.rho)
            if w0 <= 0.0:
                continue
            axis = unit(add(scale(up, -w0), sub(d.wind, d.vel)), fallback=scale(up, -1.0))
            sources.append((d, axis, scale(up, -1.0), w0, diameter))

        for d in self.drones:
            mine = [] if d.out else sources   # a wreck feels no wake
            d.wake = [self.wake_at(add(d.pos, to_world(d.q, hub)), d, mine)
                      for hub in rotor_positions(d.type)]
            d.centre_wake = self.wake_at(d.pos, d, mine)

    def wake_at(self, p, drone, sources):
        """Air velocity at the point p from the wakes of all drones but this one."""
        air = (0.0, 0.0, 0.0)
        for other, axis, down, w0, diameter in sources:
            if other is drone or p[2] < 0.0:
                continue
            r = sub(p, other.pos)
            s = dot(r, axis)
            y = norm(sub(r, scale(axis, s)))
            air = add(air, scale(down, wake_speed(s, y, w0, diameter)))
        return air

    def update_battery(self, d):
        """Once a tick, from the rotor speeds at that moment (amendment 27). The
        pack loses V_open I with I = P/V, the heat in the cells included
        (amendment 9). resistance is that of the whole pack."""
        battery = d.type.get("battery") or {}
        d.power = electric_power(d.type, d.speeds, d.health, battery.get("idle_power", 0.0),
                                 battery.get("efficiency", 1.0))
        if not battery:
            return
        v_open = battery.get("cells", 4) * open_voltage_per_cell(d.charge)
        d.voltage = loaded_voltage(v_open, battery.get("resistance", 0.0), d.power)
        drawn = v_open * d.power / d.voltage  # W taken from the cells
        d.charge = max(d.charge - drawn * DT / (3600.0 * battery["capacity_wh"]), 0.0)
        if d.charge <= 0.0 and not d.out:
            self.lose(d, "battery")

    def update_force_estimate(self, d):
        """From the tick that has just ended; held if the drone touched anything."""
        t = d.type
        if d.samples and not d.touched and not INTEGRAL_CONTROLLER:
            d.d_force = force_disturbance(
                d.d_force, t["mass"], d.vel_before, d.vel, self.g,
                scale(d.force_sum, 1.0 / d.samples), d.t_force, DT, t["mass"] * t["max_accel"])
        d.force_sum, d.samples, d.vel_before, d.touched = ZERO, 0, d.vel, False

    def outer_loop(self, d):
        """The parts of the controller that run once a tick."""
        self.update_force_estimate(d)  # before the velocity loop
        if d.kind == KINDS["velocity3"]:
            v_set = velocity_setpoint(d.type, d.cmd)
            known = self.expected_aero(d)
            if INTEGRAL_CONTROLLER:
                d.force, d.integral = velocity_loop(
                    d.type, d.gains, v_set, d.vel, d.integral, known,
                    d.nominal_thrust(), self.g)
            else:
                d.force, _ = velocity_loop(
                    d.type, d.gains, v_set, d.vel, ZERO, add(known, d.d_force),
                    d.nominal_thrust(), self.g)
            d.yaw = wanted_yaw(d.type, v_set, d.yaw)
        elif d.kind == KINDS["attitude"]:
            d.yaw = wrap_angle(d.yaw + d.cmd[2] * DT)
        else:  # rates and motors: CHOICE: the wanted yaw follows the real one
            d.yaw = yaw_of(d.q)

    def expected_aero(self, d):
        """The drone's own aerodynamic force in world axes, from its true speed
        and the true wind, never the wake (amendment 6)."""
        air = to_body(d.q, sub(d.vel, d.wind))
        return to_world(d.q, own_aero_force(d.type, air, d.speeds, self.rho, self.g))

    # ---- every substep ----------------------------------------------------

    def motor_commands(self, d):
        """Stages 3 to 5: the speed each motor is asked for."""
        t = d.type
        low = t["min_rotor_speed"]
        # motor_weak: "thrust limit times strength", so the top speed times its root
        top = d.top_speed() * math.sqrt(d.motor_weak)
        if d.failed or d.out:
            return [0.0] * d.n

        if d.kind == KINDS["motors"]:  # from min_rotor_speed to the present top (amendment 28)
            speeds = [low + level * max(top - low, 0.0) for level in d.cmd]
        else:
            if d.kind == KINDS["velocity3"]:
                b3 = to_world(d.q, (0.0, 0.0, 1.0))
                axis = unit(d.force)
                thrust = max(dot(d.force, b3), 0.0)  # projected on body z
                w_set = attitude_rates(d.q, axis, d.yaw, d.gains["k_att"])
            elif d.kind == KINDS["attitude"]:
                roll, pitch = d.cmd[0], d.cmd[1]
                # z axis of Rz(yaw) Ry(pitch) Rx(roll); positive pitch is nose down
                x = math.sin(pitch) * math.cos(roll)
                y = -math.sin(roll)
                c, s = math.cos(d.yaw), math.sin(d.yaw)
                axis = (c * x - s * y, s * x + c * y, math.cos(pitch) * math.cos(roll))
                thrust = clamp(d.cmd[3], 0.0, 1.0) * d.nominal_thrust()
                w_set = attitude_rates(d.q, axis, d.yaw, d.gains["k_att"])
            else:  # rates
                w_set = d.cmd[:3]
                thrust = clamp(d.cmd[3], 0.0, 1.0) * d.nominal_thrust()
            torque = rate_torque(t["inertia"], w_set, d.w, d.gains["k_rate"])
            if not INTEGRAL_CONTROLLER:
                torque = sub(torque, d.d_torque)
            kt = t["thrust_coeff"]
            wanted = mix(d.b, thrust, torque, kt * low * low, [kt * top * top] * d.n)
            speeds = [clamp(math.sqrt(max(x, 0.0) / kt), low, top) if kt > 0.0 else low
                      for x in wanted]
        return [0.0 if d.stopped[i] else speeds[i] for i in range(d.n)]

    def ground_factors(self, d):
        radius = d.type["rotors"]["radius"]
        if not self.ground:
            return [1.0] * d.n
        hubs = [add(d.pos, to_world(d.q, hub)) for hub in rotor_positions(d.type)]
        # height over the ground, or over the top below the rotor
        over = CHOICES["effect_over_tops"] == "yes"
        return [ground_effect(radius, p[2] - (self.surface_under(p, p[2]) if over else 0.0))
                for p in hubs]

    def substep(self, d, h):
        t = d.type
        commands = self.motor_commands(d)
        new = [motor_step(d.speeds[i], commands[i], t["motor_tau_up"],
                          t["motor_tau_down"], h) for i in range(d.n)]
        accel = [(new[i] - d.speeds[i]) / h for i in range(d.n)]
        momentum = rotor_momentum(t, d.speeds), rotor_momentum(t, new)
        # forces over the substep: the mean of the speed before and after (amendment 17)
        used = [0.5 * (before + after) for before, after in zip(d.speeds, new)]
        q, w, air = d.q, d.w, to_body(d.q, sub(d.vel, d.wind))  # at the start
        force, torque, d.thrusts = rotor_model(
            t, air, d.w, used, ground=self.ground_factors(d),
            health=d.health, wake=[to_body(d.q, a) for a in d.wake],
            centre_wake=to_body(d.q, d.centre_wake), rho=self.rho, g=self.g)
        d.speeds = new
        pos_before = d.pos

        # semi-implicit: velocity first, then position with the new velocity
        a = add(scale(to_world(d.q, force), 1.0 / t["mass"]), (0.0, 0.0, -self.g))
        d.vel = add(d.vel, scale(a, h))
        d.pos = add(d.pos, scale(d.vel, h))
        d.q, d.w = rotate_step(d.q, d.w, torque, t["inertia"], h, *momentum)

        reach = arm_length(t) + t["rotors"]["radius"] + t["skid_height"]
        if self.ground and d.pos[2] - reach < self.highest + 0.001:
            self.surface_contact(d, pos_before, q)

        if not INTEGRAL_CONTROLLER and not d.out:
            self.estimate(d, q, w, air, used, accel, h)

    def surface_contact(self, d, pos_before, q_before):
        """Contact with ground and tops after a substep, and what follows."""
        t = d.type
        before = point_heights(t, pos_before, q_before)
        surfaces = [self.surface_under(p, p0[2])
                    for p, p0 in zip(point_heights(t, d.pos, d.q), before)]
        d.pos, d.vel, d.w, approach, hit = ground_contact(t, d.pos, d.q, d.vel, d.w, surfaces)
        if hit and not d.out:
            if approach > t["crash_speed"]:
                self.collided(d, ("ground",), True)
                self.lose(d, "crash")
            elif d.failed:
                self.lose(d, "failure")
        d.touched = d.touched or touching(t, d.pos, d.q, surfaces)
        if at_rest(t, d.pos, d.q, d.vel, d.w, sum(d.thrusts), t["mass"] * self.g, surfaces):
            d.vel, d.w = ZERO, ZERO
            if d.out:  # a wreck at rest stays put
                d.speeds, d.still = [0.0] * d.n, True

    def estimate(self, d, q, w, air, used, accel, h):
        """After a substep: what the drone's own, undamaged numbers expected of it
        (the rotor speeds the forces used, state at the start, true wind, each hub
        with w x r; no wake, ground effect or damage), and the torque estimate
        from it."""
        t = d.type
        force, torque, _ = rotor_model(t, air, w, used, rho=self.rho, g=self.g)
        inertia = t["inertia"]
        if CHOICES["expected_rotor_terms"] == "torques":
            torque = add(torque, rotor_terms(t, w, used, accel))
        else:  # what the total momentum says the body got, less the body's own part
            before = rotor_momentum(t, [s - a * h for s, a in zip(d.speeds, accel)])
            start = angular_momentum(q, inertia, w, before)
            end = angular_momentum(d.q, inertia, d.w, rotor_momentum(t, d.speeds))
            seen = to_body(q, scale(sub(end, start), 1.0 / h))
            mean = scale(add(w, d.w), 0.5)
            body = add(tuple(inertia[i] * (d.w[i] - w[i]) / h for i in range(3)),
                       cross(mean, tuple(inertia[i] * mean[i] for i in range(3))))
            torque = add(torque, sub(body, seen))
        d.force_sum = add(d.force_sum, to_world(q, force))
        d.samples += 1
        if not d.touched:
            d.d_torque = torque_disturbance(d.d_torque, inertia, w, d.w, torque,
                                            d.t_torque, h, d.torque_limit)

    def run(self, seconds, each_tick=None):
        for _ in range(round(seconds * PHYSICS_HZ)):
            self.step_tick()
            if each_tick:
                each_tick(self)


# --------------------------------------------------------------------------
# Trajectories for the comparison with the engine
# --------------------------------------------------------------------------

def fly(scenario_dict, commands, seconds):
    """Positions, quaternions (w, x, y, z) and body rates at 50 Hz.

    commands: list of {"t": s, "drone": id, "kind": name or AW_CMD_* number,
    "a", "b", "c", "d"}; each takes effect at the first control step at or after
    t and is kept until the next. control_hz (default 50) sets the control step.
    """
    world = World(scenario_dict)
    control = int(scenario_dict.get("control_hz", 50))
    if PHYSICS_HZ % control:
        raise ValueError("control_hz must divide 200")
    per_step = PHYSICS_HZ // control
    due = {}
    for c in commands:
        due.setdefault(math.ceil(c["t"] * control - 1e-9) * per_step, []).append(c)
    out = {"hz": 50, "t": [], "drones": {str(d.id): {"pos": [], "quat": [], "rates": []}
                                         for d in world.drones}}

    def record():
        out["t"].append(world.tick * DT)
        for d in world.drones:
            rows = out["drones"][str(d.id)]
            rows["pos"].append(list(d.pos))
            rows["quat"].append(list(d.q))
            rows["rates"].append(list(d.w))

    record()
    for tick in range(round(seconds * PHYSICS_HZ)):
        for c in due.get(tick, []):
            world.command(c["drone"], c["kind"], c.get("a", 0.0), c.get("b", 0.0),
                          c.get("c", 0.0), c.get("d", 0.0))
        world.step_tick()
        if world.tick % (PHYSICS_HZ // 50) == 0:
            record()
    return out


def main(argv):
    if not argv:
        print(__doc__)
        return 2
    folder = None
    if "-o" in argv:
        i = argv.index("-o")
        folder = Path(argv[i + 1])
        argv = argv[:i] + argv[i + 2:]
    flights = json.loads(Path(argv[0]).read_text(encoding="utf-8"))["flights"]
    for flight in flights:
        if len(argv) > 1 and flight["name"] not in argv[1:]:
            continue
        out = fly(flight["scenario"], flight["commands"], flight["seconds"])
        if folder:
            folder.mkdir(parents=True, exist_ok=True)
            (folder / f"{flight['name']}.json").write_text(json.dumps(out), encoding="utf-8")
        for ident, rows in out["drones"].items():
            end = ", ".join(f"{x:.4f}" for x in rows["pos"][-1])
            print(f"{flight['name']:14s} drone {ident}: ends at ({end})")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
