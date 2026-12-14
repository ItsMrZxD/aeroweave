"""95% intervals and tests for experiments (docs/m5-spec.md sections 4 and 9).

Means use Student's t (skewed ones a percentile bootstrap too), rates the Wilson
score interval, and two controllers are compared run by run on the seeds they
share (common random numbers), with Holm and Benjamini-Hochberg corrections.
"""

import math
import random
import statistics

Z95 = 1.96
RESAMPLES = 2000             # bootstrap
WILCOXON_EXACT = 25          # up to this many differences the p-value is exact
_MOST_SEEDS = 10 ** 9

# t(0.975, degrees of freedom)
_T = {
    1: 12.706, 2: 4.303, 3: 3.182, 4: 2.776, 5: 2.571, 6: 2.447, 7: 2.365,
    8: 2.306, 9: 2.262, 10: 2.228, 11: 2.201, 12: 2.179, 13: 2.160, 14: 2.145,
    15: 2.131, 16: 2.120, 17: 2.110, 18: 2.101, 19: 2.093, 20: 2.086, 21: 2.080,
    22: 2.074, 23: 2.069, 24: 2.064, 25: 2.060, 26: 2.056, 27: 2.052, 28: 2.048,
    29: 2.045, 30: 2.042, 40: 2.021, 60: 2.000, 120: 1.980,
}


def t_value(df):
    """t(0.975, df): from the table, linear in between, 1.96 above df 120."""
    if df < 1:
        raise ValueError(f"degrees of freedom must be at least 1, got {df}")
    if df in _T:
        return _T[df]
    if df > 120:
        return Z95
    low = max(k for k in _T if k < df)
    high = min(k for k in _T if k > df)
    return _T[low] + (_T[high] - _T[low]) * (df - low) / (high - low)


def mean_summary(values):
    """{mean, std, ci_low, ci_high, min, max, n} of the values that are not None.

    std is the sample standard deviation. One value has no std and no interval.
    """
    used = [v for v in values if v is not None]
    n = len(used)
    result = dict.fromkeys(("mean", "std", "ci_low", "ci_high", "min", "max"))
    result["n"] = n
    if n:
        result.update(mean=statistics.fmean(used), min=min(used), max=max(used))
    if n > 1:
        std = statistics.stdev(used)
        half = t_value(n - 1) * std / math.sqrt(n)
        result.update(std=std, ci_low=result["mean"] - half,
                      ci_high=result["mean"] + half)
    return result


def wilson(successes, n, z=Z95):
    """Wilson score interval (low, high) of a rate, or (None, None) if n is 0."""
    if not n:
        return None, None
    p = successes / n
    scale = 1 + z * z / n
    middle = (p + z * z / (2 * n)) / scale
    half = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / scale
    # At 0 and n the interval touches the end exactly; do not let rounding show.
    return (0.0 if successes == 0 else max(0.0, middle - half),
            1.0 if successes == n else min(1.0, middle + half))


def rate_summary(values):
    """{rate, ci_low, ci_high, n} of the booleans that are not None."""
    used = [bool(v) for v in values if v is not None]
    n = len(used)
    low, high = wilson(sum(used), n)
    return {"rate": sum(used) / n if n else None, "ci_low": low, "ci_high": high,
            "n": n}


def paired_summary(a, b):
    """Mean of a - b over the seeds both have, with its interval and tests.

    a, b: {seed: value or None}. Returns {mean, ci_low, ci_high, n, significant,
    p, p_wilcoxon, r}. significant: the interval does not contain 0 (not corrected
    for the number of comparisons). p: the two-sided paired t-test. p_wilcoxon:
    the Wilcoxon signed-rank test. r: the correlation of a and b over the seeds,
    which says how well sharing the seed paired them.
    """
    seeds = [seed for seed in sorted(a.keys() & b.keys())
             if a[seed] is not None and b[seed] is not None]
    differences = [a[seed] - b[seed] for seed in seeds]
    summary = mean_summary(differences)
    low, high = summary["ci_low"], summary["ci_high"]
    return {"mean": summary["mean"], "ci_low": low, "ci_high": high, "n": summary["n"],
            "significant": low is not None and (low > 0 or high < 0),
            "p": t_test(summary), "p_wilcoxon": wilcoxon(differences),
            "r": pearson([a[s] for s in seeds], [b[s] for s in seeds])}


def paired_rate(a, b, seed="paired-rate", resamples=RESAMPLES):
    """Like paired_summary, but for a bounded [0, 1] rate (leakage, a tagged rate).

    a, b: {seed: value in [0, 1] or None}. The difference of two rates lives in
    [-1, 1], so a Student-t interval (paired_summary) can report an impossible bound
    outside that range; here the interval is a percentile bootstrap of the paired
    difference, clipped to [-1, 1]. When every paired value is 0 or 1 (a single
    intruder leaks or does not), the paired comparison is a 2x2 table and p_mcnemar is
    the exact McNemar test; otherwise p_mcnemar is None.

    Returns {mean, ci_low, ci_high, n, significant, p, p_mcnemar, r}. significant: the
    bootstrap interval does not contain 0 (not corrected for the number of comparisons).
    """
    seeds = [s for s in sorted(a.keys() & b.keys())
             if a[s] is not None and b[s] is not None]
    va, vb = [a[s] for s in seeds], [b[s] for s in seeds]
    differences = [x - y for x, y in zip(va, vb)]
    n = len(differences)
    low, high = bootstrap_interval(differences, seed, resamples)
    if low is not None:
        low, high = max(-1.0, low), min(1.0, high)
    p_mcnemar = None
    if n and all(v in (0, 1) for v in va + vb):
        only_a = sum(1 for x, y in zip(va, vb) if x and not y)
        only_b = sum(1 for x, y in zip(va, vb) if y and not x)
        p_mcnemar = mcnemar_exact(only_a, only_b)
    return {"mean": sum(differences) / n if n else None, "ci_low": low, "ci_high": high,
            "n": n, "significant": low is not None and (low > 0 or high < 0),
            "p": t_test(mean_summary(differences)), "p_mcnemar": p_mcnemar,
            "r": pearson(va, vb)}


# --- tests --------------------------------------------------------------------

def mcnemar_exact(only_a, only_b):
    """Two-sided exact McNemar test for paired binary outcomes: a binomial sign test
    on the discordant pairs (only_a changed one way, only_b the other). 1.0 if none
    differ. The right test for a before/after leak count (9/10 -> 0/10 gives ~0.004)."""
    n = only_a + only_b
    if not n:
        return 1.0
    tail = sum(math.comb(n, k) for k in range(min(only_a, only_b) + 1))
    return min(1.0, 2 * tail / 2 ** n)


def fisher_greater(a, n_a, b, n_b):
    """One-sided exact Fisher test for two independent samples: the p-value that the
    rate a / n_a is above b / n_b only by chance (P(X >= a), hypergeometric)."""
    if not (0 <= a <= n_a and 0 <= b <= n_b):
        raise ValueError(f"not counts: {a} of {n_a}, {b} of {n_b}")
    total = a + b
    ways = sum(math.comb(n_a, k) * math.comb(n_b, total - k)
               for k in range(a, min(n_a, total) + 1))
    return ways / math.comb(n_a + n_b, total)


def newcombe_paired(both, only_a, only_b, neither, z=Z95):
    """95% interval (low, high) of p_a - p_b for paired binary outcomes, from how many
    were true in both, only in a, only in b and in neither. Newcombe 1998, method 10:
    the Wilson intervals of the two shares joined by their correlation (continuity
    corrected). Always within [-1, 1]. Another z gives the interval of that level."""
    n = both + only_a + only_b + neither
    if not n:
        return None, None
    a_true, b_true = both + only_a, both + only_b
    p_a, p_b = a_true / n, b_true / n
    a_low, a_high = wilson(a_true, n, z)
    b_low, b_high = wilson(b_true, n, z)
    margins = a_true * (n - a_true) * b_true * (n - b_true)
    phi = 0.0
    if margins:
        top = both * neither - only_a * only_b
        if top > 0:
            top = max(top - n / 2, 0.0)
        phi = top / math.sqrt(margins)

    def reach(x, y):
        return math.sqrt(max(0.0, x * x - 2 * phi * x * y + y * y))

    effect = (only_a - only_b) / n
    return (max(-1.0, effect - reach(p_a - a_low, b_high - p_b)),
            min(1.0, effect + reach(a_high - p_a, p_b - b_low)))

def _beta_fraction(a, b, x):
    """The continued fraction of the incomplete beta function (Lentz)."""
    def away_from_0(v):
        return v if abs(v) > 1e-300 else 1e-300

    c = 1.0
    d = 1 / away_from_0(1 - (a + b) * x / (a + 1))
    result = d
    for m in range(1, 1000):
        for top in (m * (b - m) * x / ((a + 2 * m - 1) * (a + 2 * m)),
                    -(a + m) * (a + b + m) * x / ((a + 2 * m) * (a + 2 * m + 1))):
            d = 1 / away_from_0(1 + top * d)
            c = away_from_0(1 + top / c)
            result *= d * c
        if abs(d * c - 1) < 1e-15:
            break
    return result


def _incomplete_beta(a, b, x):
    """The regularised incomplete beta function I_x(a, b)."""
    if x <= 0:
        return 0.0
    if x >= 1:
        return 1.0
    front = math.exp(math.lgamma(a + b) - math.lgamma(a) - math.lgamma(b)
                     + a * math.log(x) + b * math.log1p(-x))
    if x < (a + 1) / (a + b + 2):
        return front * _beta_fraction(a, b, x) / a
    return 1 - front * _beta_fraction(b, a, 1 - x) / b


def t_tail(t, df):
    """P(T > t) for Student's t with df degrees of freedom."""
    half = 0.5 * _incomplete_beta(df / 2, 0.5, df / (df + t * t))
    return half if t >= 0 else 1 - half


def t_test(summary, value=0.0, side=0):
    """p-value of a one-sample t-test of a mean_summary against value, or None
    with fewer than two values.

    side: 0 = two-sided; 1 = is the mean above value; -1 = is it below. Values
    that are all the same give 0 or 1.
    """
    n, std = summary["n"], summary.get("std")
    if n < 2 or std is None:
        return None
    away = summary["mean"] - value
    if std:
        t = away / (std / math.sqrt(n))
    elif away:
        t = math.copysign(math.inf, away)
    else:
        return 1.0
    if side:
        return t_tail(side * t, n - 1)
    return min(1.0, 2 * t_tail(abs(t), n - 1))


def binomial_tail(k, n, p):
    """P(X >= k), X the number of successes in n tries with chance p each."""
    if k <= 0 or p >= 1:
        return 1.0
    if k > n or p <= 0:
        return 0.0
    log_p, log_q, top = math.log(p), math.log1p(-p), math.lgamma(n + 1)
    return min(1.0, math.fsum(
        math.exp(top - math.lgamma(i + 1) - math.lgamma(n - i + 1)
                 + i * log_p + (n - i) * log_q) for i in range(k, n + 1)))


def wilcoxon(differences):
    """Two-sided p-value of the Wilcoxon signed-rank test, or None without values.

    Zero differences are dropped and tied sizes share their mean rank. Up to
    WILCOXON_EXACT differences the distribution of the rank sum is counted
    exactly (ties included); above that, the normal approximation with
    continuity and tie corrections.
    """
    used = [d for d in differences if d is not None]
    if not used:
        return None
    used = sorted((d for d in used if d), key=abs)
    n = len(used)
    if not n:
        return 1.0
    ranks, ties, start = [], [], 0          # ranks are doubled: whole numbers
    while start < n:
        end = start + 1
        while end < n and abs(used[end]) == abs(used[start]):
            end += 1
        ranks += [start + end + 1] * (end - start)
        ties.append(end - start)
        start = end
    positive = sum(rank for rank, d in zip(ranks, used) if d > 0)
    if n <= WILCOXON_EXACT:
        ways = [1] + [0] * sum(ranks)       # ways to reach each sum of ranks
        reached = 0
        for rank in ranks:
            reached += rank
            for total in range(reached, rank - 1, -1):
                ways[total] += ways[total - rank]
        tail = min(sum(ways[:positive + 1]), sum(ways[positive:]))
        return min(1.0, 2 * tail / 2 ** n)
    mean = n * (n + 1) / 4
    variance = (n * (n + 1) * (2 * n + 1) / 24
                - sum(size ** 3 - size for size in ties) / 48)
    z = max(0.0, abs(positive / 2 - mean) - 0.5) / math.sqrt(variance)
    return math.erfc(z / math.sqrt(2))


def _adjusted(p_values, adjust):
    """adjust(the p-values that are not None, smallest first), put back."""
    order = sorted((i for i, p in enumerate(p_values) if p is not None),
                   key=lambda i: p_values[i])
    result = [None] * len(p_values)
    for i, value in zip(order, adjust([p_values[i] for i in order])):
        result[i] = value
    return result


def holm(p_values):
    """Holm-adjusted p-values (family-wise error), in the order given.

    None stays None and does not count as a comparison.
    """
    def adjust(ordered):
        most, out = 0.0, []
        for rank, p in enumerate(ordered):
            most = max(most, min(1.0, (len(ordered) - rank) * p))
            out.append(most)
        return out

    return _adjusted(p_values, adjust)


def benjamini_hochberg(p_values):
    """Benjamini-Hochberg q-values (false discovery rate), in the order given.

    None stays None and does not count as a comparison.
    """
    def adjust(ordered):
        least, out = 1.0, [0.0] * len(ordered)
        for rank in range(len(ordered), 0, -1):
            least = min(least, ordered[rank - 1] * len(ordered) / rank)
            out[rank - 1] = least
        return out

    return _adjusted(p_values, adjust)


# --- shape, bootstrap, correlation ---------------------------------------------

def skewness(values):
    """The sample skewness (adjusted Fisher-Pearson) of the values that are not
    None; None with fewer than three of them or without any spread."""
    used = [v for v in values if v is not None]
    n = len(used)
    if n < 3 or min(used) == max(used):
        return None
    mean = statistics.fmean(used)
    second = math.fsum((v - mean) ** 2 for v in used) / n
    if not second:
        return None
    third = math.fsum((v - mean) ** 3 for v in used) / n
    return third / second ** 1.5 * math.sqrt(n * (n - 1)) / (n - 2)


def bootstrap_interval(values, seed, resamples=RESAMPLES):
    """Percentile bootstrap 95% interval (low, high) of the mean of the values
    that are not None, or (None, None) with fewer than two.

    seed: a whole number or text; the same seed gives the same interval.
    """
    used = [v for v in values if v is not None]
    n = len(used)
    if n < 2:
        return None, None
    chance = random.Random(seed)
    means = sorted(math.fsum(chance.choices(used, k=n)) / n for _ in range(resamples))

    def quantile(q):
        at = q * (resamples - 1)
        low = math.floor(at)
        high = min(low + 1, resamples - 1)
        return means[low] + (means[high] - means[low]) * (at - low)

    return quantile(0.025), quantile(0.975)


def pearson(a, b):
    """The correlation of two equally long lists, or None with fewer than three
    pairs or without spread in one of them."""
    if len(a) < 3 or min(a) == max(a) or min(b) == max(b):
        return None
    mean_a, mean_b = statistics.fmean(a), statistics.fmean(b)
    da = [v - mean_a for v in a]
    db = [v - mean_b for v in b]
    scale = math.sqrt(math.fsum(v * v for v in da)) * math.sqrt(
        math.fsum(v * v for v in db))
    if not scale:
        return None
    return max(-1.0, min(1.0, math.fsum(x * y for x, y in zip(da, db)) / scale))


# --- planning -----------------------------------------------------------------

def seeds_needed(target_lower, assumed_rate=1.0, conf=0.95):
    """The fewest seeds with which the lower end of the Wilson interval reaches
    target_lower, if a share assumed_rate of them succeeds (1.0: no failure).
    None if no number of seeds does.

    conf: of the two-sided interval; at 0.95 it is the one the reports show.
    """
    if not 0 <= assumed_rate <= 1:
        raise ValueError(f"assumed_rate must be from 0 to 1, got {assumed_rate!r}")
    if not 0 < conf < 1:
        raise ValueError(f"conf must be between 0 and 1, got {conf!r}")
    z = Z95 if conf == 0.95 else statistics.NormalDist().inv_cdf((1 + conf) / 2)

    def enough(n):
        return wilson(assumed_rate * n, n, z)[0] >= target_lower

    if target_lower >= 1:
        return None
    high = 1
    while not enough(high):
        if high >= _MOST_SEEDS:
            return None
        high *= 2
    low = high // 2                 # not enough, or 0
    while high - low > 1:
        middle = (low + high) // 2
        low, high = (low, middle) if enough(middle) else (middle, high)
    return high
