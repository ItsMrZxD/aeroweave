"""Other settings of the sensor and radio models, to check that a conclusion does
not hang on the hand-picked ones (docs/review-fix-2-spec.md B1).

    default      the scenario as it is
    mild         the keys below x 0.5
    harsh        the keys below x 2; a probability goes up to 0.95 at most
    correlated   default, plus faults by chance that hit all of a sensor at once

Keys mild and harsh scale (* = a probability):

    drone_types.<type>.sensors:  position_noise, velocity_noise, heading_noise,
                                 neighbour_noise, neighbour_miss*, position_drift,
                                 velocity_bias, heading_drift
    drone_types.<type>.sensors.range:  noise, p_short*, p_max*, p_rand*
    drone_types.<type>.radio:    loss*
    ground:                      loss*
    wind:                        gust_strength

Where a scenario leaves out position_noise (engine default 0.5), velocity_noise
(0.1), heading_noise (0.02), neighbour_noise (0.3, only with a neighbour sensor)
or range.noise (0.05, only with a range finder), the engine's default is scaled
and written in. Every other key left out is 0 and stays 0.

A probability already above 0.95 is not lowered by harsh. If the scaled p_short,
p_max and p_rand add up to more than 0.95 (or than they did before, if that was
more), all three are shrunk by the same factor, as the engine allows 1 at most.

Not scaled: ranges, delays, update rates, position_drift_time, radio_zones[].loss
and wind zones (the scenario's design, like obstacles), steady wind, and the
strengths of the scenario's faults.

correlated appends to "faults", keeping the ones there are:

    gps_jump     every drone: chance_per_s 0.01, duration 2 s, strength 3 m
    range_burst  every drone with a range finder: duration 1 s, strength 0.3 and
                 chance_per_s 0.01 in all. A fault entry has one beam, so there is
                 one entry per beam with 0.01 / beams each: which beam a burst
                 hits is then drawn at random, from the entry's own key.
"""

import copy

PRESETS = ("default", "mild", "harsh", "correlated")
FACTORS = {"mild": 0.5, "harsh": 2.0}
PROBABILITY_CAP = 0.95

# (key, the engine's value when it is left out)
SENSOR_KEYS = (("position_noise", 0.5), ("velocity_noise", 0.1),
               ("heading_noise", 0.02), ("neighbour_noise", 0.3),
               ("neighbour_miss", 0.0), ("position_drift", 0.0),
               ("velocity_bias", 0.0), ("heading_drift", 0.0))
RANGE_KEYS = (("noise", 0.05), ("p_short", 0.0), ("p_max", 0.0), ("p_rand", 0.0))
RANGE_CHANCES = ("p_short", "p_max", "p_rand")
PROBABILITIES = ("neighbour_miss", *RANGE_CHANCES, "loss")
DEFAULT_BEAMS = 16

GPS_JUMP = {"fault": "gps_jump", "chance_per_s": 0.01, "duration": 2.0,
            "strength": 3.0}
RANGE_BURST = {"fault": "range_burst", "chance_per_s": 0.01, "duration": 1.0,
               "strength": 0.3}


def apply_preset(scenario, name):
    """A new scenario dict: `scenario` under the preset `name`.

    A value of the wrong kind is left alone, for the engine to refuse.
    """
    if name not in PRESETS:
        raise ValueError(f"unknown preset {name!r}; known: {', '.join(PRESETS)}")
    made = copy.deepcopy(scenario)
    if name in FACTORS:
        _scale_all(made, FACTORS[name])
    elif name == "correlated":
        _add_faults(made)
    return made


def _is_number(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool)


def _scale(block, key, factor, default=0.0):
    """Scale block[key]; a key left out counts as `default`."""
    value = block.get(key, default)
    if not _is_number(value) or (key not in block and not value):
        return
    scaled = value * factor
    if key in PROBABILITIES:
        scaled = min(scaled, max(value, PROBABILITY_CAP))
    block[key] = scaled


def _drone_types(scenario):
    types = scenario.get("drone_types")
    if not isinstance(types, dict):
        return {}
    return {name: kind for name, kind in types.items() if isinstance(kind, dict)}


def _scale_all(scenario, factor):
    for kind in _drone_types(scenario).values():
        sensors = kind.setdefault("sensors", {})
        if isinstance(sensors, dict):
            seen = sensors.get("neighbour_range", 0)
            for key, default in SENSOR_KEYS:
                if key == "neighbour_noise" and not (_is_number(seen) and seen > 0):
                    default = 0.0           # no neighbour sensor: nothing to add
                _scale(sensors, key, factor, default)
            if isinstance(sensors.get("range"), dict):
                _scale_range(sensors["range"], factor)
        if isinstance(kind.get("radio"), dict):
            _scale(kind["radio"], "loss", factor)
    if isinstance(scenario.get("ground"), dict):
        _scale(scenario["ground"], "loss", factor)
    if isinstance(scenario.get("wind"), dict):
        _scale(scenario["wind"], "gust_strength", factor)


def _scale_range(finder, factor):
    before = sum(finder.get(k, 0) for k in RANGE_CHANCES
                 if _is_number(finder.get(k, 0)))
    for key, default in RANGE_KEYS:
        _scale(finder, key, factor, default)
    present = [k for k in RANGE_CHANCES if _is_number(finder.get(k))]
    total = sum(finder[k] for k in present)
    limit = max(before, PROBABILITY_CAP)
    if total > limit:
        for key in present:
            finder[key] *= limit / total


def _add_faults(scenario):
    faults = scenario.get("faults", [])
    if not isinstance(faults, list):
        return
    added = [{**GPS_JUMP, "drone": "all"}]
    types = _drone_types(scenario)
    for drone in scenario.get("drones", []):
        sensors = types.get(drone.get("type"), {}).get("sensors")
        finder = sensors.get("range") if isinstance(sensors, dict) else None
        if not isinstance(finder, dict):
            continue
        beams = finder.get("beams", DEFAULT_BEAMS)
        if not _is_number(beams) or beams < 1:
            continue
        beams = int(beams)
        chance = RANGE_BURST["chance_per_s"] / beams
        added += [{**RANGE_BURST, "drone": drone.get("id"), "chance_per_s": chance,
                   "beam": beam} for beam in range(beams)]
    # At the end: model 2 draws a fault by chance from its place in the list.
    scenario["faults"] = faults + added
