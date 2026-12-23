"""Recompute the consistency checks of the presets from presets.json.

Standard library only. Run: python check_presets.py
The formulas are those of docs/model4.md (sections 2, 3, 5 and 7).
"""
import json
import math
import os

HERE = os.path.dirname(os.path.abspath(__file__))
with open(os.path.join(HERE, "presets.json"), encoding="utf-8") as f:
    DATA = json.load(f)
RHO, GRAV = DATA["rho"], DATA["g"]


def values(preset):
    return {k: v["value"] for k, v in preset["params"].items()}


def open_voltage_full(cells):
    return 4.2 * cells


def loaded_voltage(v, power):
    """V = Vopen - R P / V, the upper root."""
    cells = v["battery.cells"]
    vo = open_voltage_full(cells)
    disc = vo * vo - 4.0 * v["battery.resistance"] * power
    if disc < 0:
        return vo / 2.0
    return (vo + math.sqrt(disc)) / 2.0


def electric_power(v, w):
    n = v["rotor_count"]
    return n * v["torque_coeff"] * w ** 3 / v["battery.efficiency"] + v["battery.idle_power"]


def top_speed_full_battery(v):
    """Top rotor speed once the sag of a full battery at that speed is counted."""
    w = v["max_rotor_speed"]
    for _ in range(200):
        volt = loaded_voltage(v, electric_power(v, w))
        scale = min(1.1, volt / (3.8 * v["battery.cells"]))
        w = 0.5 * w + 0.5 * v["max_rotor_speed"] * scale
    return w


def thrust_n(v, w):
    return v["rotor_count"] * v["thrust_coeff"] * w * w


def forward_lift(v, ux):
    """Extra thrust per rotor from forward speed. It levels off (spec, amendment 1)."""
    area = v["rotor_count"] * math.pi * v["radius"] ** 2
    v0 = math.sqrt(v["mass"] * GRAV / (2 * RHO * area))
    return v["translational_lift"] * ux * ux / (1 + (ux / (2 * v0)) ** 2)


def trim_at_speed(v, speed):
    """Level flight, still air: tilt (rad) and rotor speed needed at an airspeed."""
    n, kt = v["rotor_count"], v["thrust_coeff"]
    p, kd = v["zero_thrust_pitch"], v["rotor_drag"]
    cx, _, cz = v["drag_area"]
    weight = v["mass"] * GRAV

    def forces(tilt, w):
        ux, uz = speed * math.cos(tilt), speed * math.sin(tilt)
        t = max(0.0, n * (kt * w * w - kt / p * w * uz + forward_lift(v, ux)))
        h = n * kd * w * ux + 0.5 * RHO * speed * cx * ux
        dz = 0.5 * RHO * speed * cz * uz
        up = t * math.cos(tilt) + h * math.sin(tilt) - dz * math.cos(tilt)
        fwd = t * math.sin(tilt) - h * math.cos(tilt) - dz * math.sin(tilt)
        return up - weight, fwd

    def rotor_speed(tilt):
        lo, hi = 0.0, 4.0 * v["max_rotor_speed"]
        for _ in range(100):
            mid = 0.5 * (lo + hi)
            if forces(tilt, mid)[0] > 0:
                hi = mid
            else:
                lo = mid
        return hi

    lo, hi = 0.0, 1.55
    for _ in range(100):
        mid = 0.5 * (lo + hi)
        if forces(mid, rotor_speed(mid))[1] > 0:
            hi = mid
        else:
            lo = mid
    return hi, rotor_speed(hi)


def downwash(v, gap):
    """Spec section 5: thrust lost by a hovering drone 'gap' metres below a twin."""
    n, r = v["rotor_count"], v["radius"]
    area = n * math.pi * r * r
    t = v["mass"] * GRAV
    v0 = math.sqrt(t / (2 * RHO * area))
    w0 = 2 * v0
    d = math.sqrt(2 * area / math.pi)
    speed = w0 * min(1.0, 6 * d / gap)
    half = max(d / 2, 0.1 * gap)
    at_hub = speed * math.exp(-math.log(2) * (v["arm"] / half) ** 2)
    w = math.sqrt(t / (n * v["thrust_coeff"]))
    rotors = n * v["thrust_coeff"] / v["zero_thrust_pitch"] * w * at_hub
    body = 0.5 * RHO * v["drag_area"][2] * speed * speed
    return at_hub, speed, rotors, body


def published(preset, key):
    rows = preset["published"].get(key, [])
    text = ", ".join("%g%s (%s)" % (r["value"], "" if r["unit"] == "-" else " " + r["unit"], r["source"])
                     for r in rows)
    return text or "none found"


def report(name, preset):
    v = values(preset)
    print("\n== %s: %s" % (name, preset["label"]))
    n, m = v["rotor_count"], v["mass"]
    wh = math.sqrt(m * GRAV / (n * v["thrust_coeff"]))
    print("hover speed        %.0f rad/s (%.0f rpm), %.0f %% of max rotor speed"
          % (wh, wh * 30 / math.pi, 100 * wh / v["max_rotor_speed"]))
    print("  published        " + published(preset, "hover_speed"))
    weight = m * GRAV
    wtop = top_speed_full_battery(v)
    print("thrust to weight   %.2f at max_rotor_speed, %.2f with full-battery sag"
          % (thrust_n(v, v["max_rotor_speed"]) / weight, thrust_n(v, wtop) / weight))
    print("  published        " + published(preset, "thrust_to_weight"))
    power = electric_power(v, wh)
    print("hover power        %.1f W" % power)
    print("  published        " + published(preset, "hover_power"))
    minutes = v["battery.capacity_wh"] / power * 60
    print("flight time        %.1f min to empty, %.1f min at 85 %%" % (minutes, 0.85 * minutes))
    print("  published        " + published(preset, "flight_time"))
    cx, _, cz = v["drag_area"]
    print("terminal fall      %.1f m/s (motors off, level)" % math.sqrt(2 * m * GRAV / (RHO * cz)))
    tilt, w = trim_at_speed(v, v["max_speed"])
    print("at max_speed %-5g  tilt %.2f rad (limit %.2f), rotor %.0f rad/s (limit %.0f)"
          % (v["max_speed"], tilt, v["max_tilt"], w, v["max_rotor_speed"]))
    k_rate = 1 / (2.5 * v["motor_tau_up"])
    k_att = k_rate / 3
    kv = min(1 / v["response_time"], k_att / 2.5)
    print("default gains      k_rate %.1f, k_att %.2f, kv %.2f 1/s%s"
          % (k_rate, k_att, kv, " (motors, not response_time, set kv)" if kv < 1 / v["response_time"] else ""))


def downwash_check():
    print("\n== downwash, pass mark 8 (published: about 9 g, Shi et al. 2020)")
    v = values(DATA["presets"]["palm_crazyflie2"])
    at_hub, centre, rotors, body = downwash(v, 0.30)
    print("wake speed %.1f m/s on the axis, %.1f m/s at the rotor hubs" % (centre, at_hub))
    print("rotor thrust lost   %.1f g" % (rotors / GRAV * 1000))
    print("body drag if it sees the axis speed   %.1f g" % (body / GRAV * 1000))
    v2 = dict(v, zero_thrust_pitch=0.005)
    print("rotor thrust lost with p = 0.005 (geometric guess)   %.1f g"
          % (downwash(v2, 0.30)[2] / GRAV * 1000))


def wind_tunnel_check():
    preset = DATA["presets"]["camera_phantom3"]
    v = values(preset)
    tunnel = preset["wind_tunnel"]
    speed = tunnel["airspeed"]
    kt, p, kd = v["thrust_coeff"], v["zero_thrust_pitch"], v["rotor_drag"]
    cx, _, cz = v["drag_area"]
    lift_err, drag_err = [], []
    for rpm, pitch, lift, drag in tunnel["rows"]:
        w = rpm * math.pi / 30
        tilt = -math.radians(pitch)
        ux, uz = speed * math.cos(tilt), speed * math.sin(tilt)
        t = 4 * (kt * w * w - kt / p * w * uz + forward_lift(v, ux))
        h = 4 * kd * w * ux + 0.5 * RHO * speed * cx * ux
        dz = 0.5 * RHO * speed * cz * uz
        up = t * math.cos(tilt) + h * math.sin(tilt) - dz * math.cos(tilt)
        back = -t * math.sin(tilt) + h * math.cos(tilt) + dz * math.sin(tilt)
        lift_err.append(up - lift)
        drag_err.append(back - drag)

    def rms(e):
        return math.sqrt(sum(x * x for x in e) / len(e))

    print("\n== Phantom against the wind tunnel at %.1f m/s, %d points" % (speed, len(lift_err)))
    print("RMS error lift %.2f N, drag %.2f N (drone weighs %.2f N)"
          % (rms(lift_err), rms(drag_err), v["mass"] * GRAV))


def guesses():
    print("\n== values marked as guesses")
    for name, preset in DATA["presets"].items():
        keys = [k for k, p in preset["params"].items() if p["kind"].startswith("guess")]
        print("%s (%d of %d): %s" % (name, len(keys), len(preset["params"]), ", ".join(keys)))


if __name__ == "__main__":
    for key, item in DATA["presets"].items():
        report(key, item)
    downwash_check()
    wind_tunnel_check()
    guesses()
