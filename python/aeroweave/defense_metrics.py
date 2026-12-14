"""Score a recorded defense run and aggregate seed-paired results (docs/p4e-spec.md,
P4e).

Pure readers of a run folder: they produce the defense metric bundle for one run and
aggregate / compare bundles across seeds with the project's existing stats helpers.
No sim, no truth read live -- only the files TeamRunner wrote.
"""

import bisect
import json
import math
from pathlib import Path

from .stats import mean_summary, paired_rate, paired_summary, rate_summary
from .types import DRONE_ACTIVE

_BOOL_METRICS = ("any_leak", "any_false_response")
_NUMERIC_METRICS = (
    "leak_rate", "tagged_rate", "false_engaged", "time_to_first_detection",
    "time_to_tag", "misses", "ghosts", "id_switches", "mota", "mota_intruder",
    "responders_used", "responders_per_tag", "friendly_collisions")
# Bounded [0, 1] rates: a difference lives in [-1, 1], so compare() uses the bounded
# paired_rate (bootstrap + exact McNemar) for these, not the Student-t paired_summary.
_RATE_METRICS = ("leak_rate", "tagged_rate")


def _read_json(path):
    with open(path, "r", encoding="utf-8") as handle:
        return json.load(handle)


def _read_jsonl(path):
    rows = []
    if not Path(path).exists():
        return rows
    with open(path, "r", encoding="utf-8") as handle:
        for line in handle:
            line = line.strip()
            if line:
                rows.append(json.loads(line))
    return rows


def _sort_by_time(rows):
    return sorted(rows, key=lambda row: row["t"])


def _nearest_frame(frames, time):
    if not frames:
        return None
    times = [frame["t"] for frame in frames]
    index = bisect.bisect_left(times, time)
    if index == 0:
        return frames[0]
    if index >= len(frames):
        return frames[-1]
    before, after = frames[index - 1], frames[index]
    if abs(before["t"] - time) <= abs(after["t"] - time):
        return before
    return after


def _live_drones(frame):
    if not frame:
        return []
    return [row for row in frame.get("truth", [])
            if len(row) > 4 and row[1] == DRONE_ACTIVE]


def _distance(x1, y1, z1, x2, y2, z2):
    return math.sqrt((x1 - x2) ** 2 + (y1 - y2) ** 2 + (z1 - z2) ** 2)


def _role_map(scenario):
    return {drone["id"]: drone.get("team", "neutral")
            for drone in scenario.get("drones", []) if "id" in drone}


def _false_response(tracks, frames, roles):
    """Distinct non-intruder true drones that an engaged track sat on (5 m gate)."""
    false_ids = set()
    for track_line in tracks:
        frame = _nearest_frame(frames, track_line.get("t"))
        live = _live_drones(frame)
        for track in track_line.get("tracks", []):
            if not track.get("engaged"):
                continue
            best_drone, best = None, 5.0
            tx, ty, tz = track.get("x", 0.0), track.get("y", 0.0), track.get("z", 0.0)
            for row in live:
                d = _distance(tx, ty, tz, row[2], row[3], row[4])
                if d <= best:
                    best, best_drone = d, row
            if best_drone is not None and roles.get(best_drone[0]) != "intruder":
                false_ids.add(best_drone[0])
    return false_ids


def _tracking_metrics(tracks, frames, intruder_ids):
    """MOTA by greedy nearest match within a 3 m gate, both over all live truth drones
    and over intruders only. The all-drone MOTA is diluted by defenders and traffic and
    shifts with fleet size, so mota_intruder (misses + ID switches on intruder truth
    only; ghosts/false positives are not attributable to a class) is the headline
    tracking figure for a defense run."""
    intruders = set(intruder_ids)
    gt = misses = ghosts = id_switches = 0
    gt_i = misses_i = id_switches_i = 0
    last_track_by_truth = {}
    for track_line in tracks:
        frame = _nearest_frame(frames, track_line.get("t"))
        live = _live_drones(frame)
        gt += len(live)
        step_tracks = track_line.get("tracks", [])
        assigned = set()
        for row in live:
            truth_id = row[0]
            is_intruder = truth_id in intruders
            if is_intruder:
                gt_i += 1
            best_index, best = None, 3.0
            for index, track in enumerate(step_tracks):
                if index in assigned:
                    continue
                d = _distance(track.get("x", 0.0), track.get("y", 0.0),
                              track.get("z", 0.0), row[2], row[3], row[4])
                if d <= best:
                    best, best_index = d, index
            if best_index is None:
                misses += 1
                misses_i += is_intruder
            else:
                assigned.add(best_index)
                track_id = step_tracks[best_index].get("id")
                previous = last_track_by_truth.get(truth_id)
                if previous is not None and previous != track_id:
                    id_switches += 1
                    id_switches_i += is_intruder
                last_track_by_truth[truth_id] = track_id
        ghosts += len(step_tracks) - len(assigned)
    mota = 1.0 - (misses + ghosts + id_switches) / gt if gt else None
    mota_intruder = 1.0 - (misses_i + id_switches_i) / gt_i if gt_i else None
    return misses, ghosts, id_switches, gt, mota, mota_intruder


def _first_detection_times(intruder_ids, detections):
    """The first true-detection time of each intruder that was ever detected."""
    first = {}
    wanted = set(intruder_ids)
    for d in detections:
        if d.get("false"):
            continue
        drone = d.get("drone")
        if drone not in wanted:
            continue
        t = d.get("t")
        if drone not in first or t < first[drone]:
            first[drone] = t
    return [first[i] for i in intruder_ids if i in first]


def _friendly_collisions(events, roles, intruder_ids):
    """collision events where a defender is involved and no intruder is."""
    intruders = set(intruder_ids)
    count = 0
    for e in events:
        if e.get("type") != "collision":
            continue
        parties = [p for p in (e.get("drone"), e.get("other")) if p is not None]
        if (any(roles.get(p) == "defender" for p in parties)
                and not any(p in intruders for p in parties)):
            count += 1
    return count


def _mean(values):
    values = [v for v in values if v is not None]
    return sum(values) / len(values) if values else None


def defense_metrics(run_folder) -> dict:
    """The metric bundle for one recorded defense run. Values are float/int/bool, or
    None where a thing never happened (no intruders, never tagged, no tracked steps)."""
    run_folder = Path(run_folder)
    scenario = _read_json(run_folder / "scenario.json")
    roles = _role_map(scenario)
    metrics = _read_json(run_folder / "metrics.json")
    defense = metrics.get("hooks", {}).get("defense", {})
    detections = _read_jsonl(run_folder / "detections.jsonl")
    tracks = _read_jsonl(run_folder / "tracks.jsonl")
    frames = _sort_by_time(_read_jsonl(run_folder / "frames.jsonl"))
    events = _read_jsonl(run_folder / "events.jsonl")

    intruder_ids = list(defense.get("intruders", []))
    n = len(intruder_ids)
    leaked = len(defense.get("got_through", []))
    tags = defense.get("tags", [])

    false_ids = _false_response(tracks, frames, roles)
    misses, ghosts, id_switches, gt, mota, mota_intruder = _tracking_metrics(
        tracks, frames, intruder_ids)
    responders_used = len({tag["by"] for tag in tags if "by" in tag})

    return {
        "intruders": n,
        "leaked": leaked,
        "leak_rate": leaked / n if n else None,
        "any_leak": leaked > 0,
        "tags": len(tags),
        "tagged_rate": len(defense.get("tagged", [])) / n if n else None,
        "false_engaged": len(false_ids),
        "any_false_response": bool(false_ids),
        "time_to_first_detection": _mean(
            _first_detection_times(intruder_ids, detections)),
        # Conditional: the mean over intruders that WERE tagged (untagged ones are
        # censored, not counted), so it is only meaningful read next to tagged_rate --
        # a defender that tags 10% of intruders quickly must not look better than one
        # that tags 90% slowly (review 2, docs/review-2-response.md C4).
        "time_to_tag": _mean([tag["t"] for tag in tags if "t" in tag]),
        "misses": misses,
        "ghosts": ghosts,
        "id_switches": id_switches,
        "mota": mota,
        "mota_intruder": mota_intruder,
        "responders_used": responders_used,
        "responders_per_tag": responders_used / len(tags) if tags else None,
        "friendly_collisions": _friendly_collisions(events, roles, intruder_ids),
    }


def aggregate(runs_by_seed) -> dict:
    """{seed: metrics_dict} -> {metric: summary}. Booleans get a rate_summary, numeric
    metrics a mean_summary; every metric stays in the bundle (P47)."""
    runs = list(runs_by_seed.values())
    out = {m: rate_summary([r.get(m) for r in runs]) for m in _BOOL_METRICS}
    out.update({m: mean_summary([r.get(m) for r in runs]) for m in _NUMERIC_METRICS})
    return out


def compare(a_by_seed, b_by_seed, metrics=None) -> dict:
    """Paired A/B for each numeric metric (defender vs defender, clean vs jammed).

    Bounded [0, 1] rates (leak_rate, tagged_rate) use paired_rate -- a bootstrap
    interval clipped to [-1, 1] plus an exact McNemar p -- because a Student-t interval
    on a bounded difference can report an impossible bound outside [-1, 1]. Every other
    metric uses the Student-t paired_summary."""
    metrics = _NUMERIC_METRICS if metrics is None else metrics
    out = {}
    for metric in metrics:
        a = {seed: run.get(metric) for seed, run in a_by_seed.items()}
        b = {seed: run.get(metric) for seed, run in b_by_seed.items()}
        out[metric] = (paired_rate(a, b) if metric in _RATE_METRICS
                       else paired_summary(a, b))
    return out


def reference_check(summaries, bounds) -> dict:
    """Flag any metric whose aggregate mean has drifted outside its stored acceptance
    bound -- a regression guard for the frozen benchmark.

    The scenario hashes guard the benchmark against *change* (any engine edit breaks
    them), but not against a behaviour getting *worse* within an unchanged scene; this
    does (review 2, docs/review-2-response.md C8). summaries: {metric: mean_summary}
    from aggregate(). bounds: {metric: {"min": lo, "max": hi}} (either key optional).
    Returns {metric: {"mean", "min", "max", "ok"}} for each bounded metric; ok is False
    when the mean is missing or outside [min, max]."""
    out = {}
    for metric, bound in bounds.items():
        summary = summaries.get(metric) or {}
        mean = summary.get("mean")
        lo, hi = bound.get("min"), bound.get("max")
        ok = (mean is not None
              and (lo is None or mean >= lo) and (hi is None or mean <= hi))
        out[metric] = {"mean": mean, "min": lo, "max": hi, "ok": ok}
    return out
