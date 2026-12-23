"""Paired bootstrap over seeds, and the few numbers the campaign compares.

The seed is the unit: a resample draws seeds, and both arms take the same draw.
The generator is seeded with a constant, so the intervals come out the same every
time.
"""

import math
import random
import statistics
from functools import lru_cache

RESAMPLES = 10000
BOOTSTRAP_SEED = "aeroweave-rules-bootstrap"


@lru_cache(maxsize=4)
def _draws(seeds, resamples=RESAMPLES):
    rng = random.Random(BOOTSTRAP_SEED)
    population = range(seeds)
    return tuple(rng.choices(population, k=seeds) for _ in range(resamples))


def quantile(ordered, q):
    """Linear interpolation between the two nearest of a sorted list."""
    place = q * (len(ordered) - 1)
    low = math.floor(place)
    high = min(low + 1, len(ordered) - 1)
    return ordered[low] + (ordered[high] - ordered[low]) * (place - low)


def interval(values):
    ordered = sorted(values)
    return [quantile(ordered, 0.025), quantile(ordered, 0.975)]


def compare_counts(base, arm, resamples=RESAMPLES):
    """base, arm: one count per seed, same seeds in the same order.

    fewer: mean per seed of base minus arm. reduction: the share by which the
    arm's total is below the base's (None if the base has none). Each with its
    95 % interval.
    """
    if len(base) != len(arm) or not base:
        raise ValueError("the two arms need the same seeds")
    draws = _draws(len(base), resamples)
    fewer, reduction = [], []
    for draw in draws:
        b = sum(map(base.__getitem__, draw))
        a = sum(map(arm.__getitem__, draw))
        fewer.append((b - a) / len(base))
        if b:
            reduction.append(1.0 - a / b)
    total = sum(base)
    return {
        "base": total,
        "arm": sum(arm),
        "fewer_per_seed": (total - sum(arm)) / len(base),
        "fewer_per_seed_interval": interval(fewer),
        "reduction": 1.0 - sum(arm) / total if total else None,
        "reduction_interval": interval(reduction) if reduction else None,
    }


def trip_times(base, arm):
    """Median trip time of the drones that arrive in both arms, and their ratio.

    base, arm: per seed, the list of arrival times by drone id (None: it did not).
    """
    pairs = [(b, a) for bs, ars in zip(base, arm) for b, a in zip(bs, ars)
             if b is not None and a is not None]
    if not pairs:
        return {"both_arrived": 0, "base_median": None, "arm_median": None, "ratio": None}
    base_median = statistics.median(b for b, _ in pairs)
    arm_median = statistics.median(a for _, a in pairs)
    return {"both_arrived": len(pairs), "base_median": base_median,
            "arm_median": arm_median, "ratio": arm_median / base_median}
