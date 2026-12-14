"""Evidence bundle, claim ledger and assurance report (docs/p5-spec.md, P5e).

A bundle is a folder:

    manifest.json   a hash chain over everything below
    claims.json     the claim ledger
    runs/           recorded runs (the files that do not hold clock readings)
    regression/     regression reports, with their differential failures
    repro/          minimal reproducers
    report.md, report.html   made from the bundle, for a reader

    builder = EvidenceBuilder("courier-gate")
    builder.add_sut("B", Candidate)
    builder.add_specs(specs)
    builder.add_profile(profile)
    for claim in claims_from_regression(report, specs, profile):
        builder.add_claim(claim)
    head = builder.write("runs/assurance/bundle")
    verify_bundle("runs/assurance/bundle", head=head).ok

A bundle says where its numbers came from and under what conditions they were
measured. It does not say that anything is safe, and it is no statement about any
standard. Every claim carries what it does not cover and what could defeat it.

The chain is not a signature. Changing a file breaks it, but somebody who can
change the manifest too can build a new chain that fits. Keep the head hash that
write() returns somewhere else, and pass it to verify_bundle().

Checking a bundle and rendering its report need the standard library only, and
this file works on its own:

    python evidence.py BUNDLE [--head HASH]
"""

import sys

# Run as a file: the package folder must not be searched, it has a types.py that
# would hide the standard library's.
if __name__ == "__main__" and sys.path \
        and sys.path[0].replace("\\", "/").rstrip("/").endswith("/aeroweave"):
    del sys.path[0]

import hashlib
import html
import json
import math
import re
from dataclasses import asdict, dataclass
from pathlib import Path, PurePosixPath

BUNDLE_FORMAT = 1
KIND = "aeroweave-evidence"
_ZERO = "0" * 64
_LINK = 16                      # hex characters kept per line of a file's chain
MANIFEST = "manifest.json"
REPORTS = ("report.md", "report.html")
# Copied as they are. meta.json and metrics.json are copied without clock readings.
RUN_FILES = ("scenario.json", "frames.jsonl", "events.jsonl", "detections.jsonl",
             "tracks.jsonl", "robustness.jsonl", "fault_spans.json", "diff.json")
_LABEL = re.compile(r"[A-Za-z0-9][A-Za-z0-9._-]{0,79}")
_STATUSES = ("open", "mitigated", "accepted")
# Words a statement or estimator may not use: a ledger records provenance.
_OVERCLAIMS = ("certif", "complian", "complies", "guarantee", "proven safe", "is safe",
               "airworth")

NOT_COVERED = (
    "real vehicles, sensors, radios or weather: nothing here is validated against "
    "flight logs",
    "scenarios, fault timings and seeds other than the ones recorded",
    "other engine models, engine builds, compilers, processors or Python versions",
    "other versions of the system under test than the hashed sources",
)
DEFEATERS = (
    {"id": "model-error", "status": "open",
     "text": "Any interval shown is about sampling only. The simulator may differ from "
             "the world in a way that changes the result."},
    {"id": "chain-unsigned", "status": "open",
     "text": "The hash chain shows changes but is not a signature. It only protects "
             "against a rebuilt bundle if the head hash is kept elsewhere."},
    {"id": "source-hash-scope", "status": "open",
     "text": "The system under test is identified by the source files of its classes; "
             "what they import or read at run time is not hashed."},
)


class EvidenceError(ValueError):
    """A bundle cannot be built or read."""


def _canonical(value):
    return json.dumps(value, sort_keys=True, separators=(",", ":"), allow_nan=False)


def _sha(data):
    if isinstance(data, str):
        data = data.encode("utf-8")
    return hashlib.sha256(data).hexdigest()


def _links(data):
    """A running hash per line, shortened and joined: it finds the first line that
    was changed."""
    state, out = b"", []
    for line in data.splitlines(keepends=True):
        state = hashlib.sha256(state + line).digest()
        out.append(state.hex()[:_LINK])
    return "".join(out)


def _text(value):
    return json.dumps(value, indent=1, sort_keys=True) + "\n"


def code_hash(folder=None):
    """{"sha256", "files"} over the package's Python sources (line ends ignored)."""
    folder = Path(folder) if folder else Path(__file__).resolve().parent
    files = {p.name: _sha(p.read_bytes().replace(b"\r\n", b"\n"))
             for p in sorted(folder.glob("*.py"))}
    return {"sha256": _sha(_canonical(files)), "files": files}


def sut_identity(controller, **parameters):
    """Who was tested: the class (or factory) and the hashes of the source files it
    is made of. parameters: settings that the sources do not show."""
    import inspect

    if isinstance(controller, type) or inspect.isfunction(controller):
        kind = controller
    else:
        kind = type(controller)
    sources = {}
    for base in getattr(kind, "__mro__", (kind,)):
        module = base.__module__ or ""
        if module == "builtins" or module.split(".")[0] in ("aeroweave", "abc"):
            continue                    # the package is covered by code_hash()
        try:
            path = Path(inspect.getsourcefile(base))
        except (TypeError, OSError):
            continue
        sources[path.name] = _sha(path.read_bytes().replace(b"\r\n", b"\n"))
    return {"name": kind.__qualname__, "sources": sources, "parameters": parameters}


def spec_hash(spec):
    return _sha(_canonical(spec.to_dict()))


# --- claims ----------------------------------------------------------------------

@dataclass(frozen=True)
class Claim:
    """One entry of the ledger. It cannot be made without a validity domain (model,
    profile, does_not_cover) and at least one recorded defeater."""

    id: str
    requirement: str
    spec: str
    spec_sha256: str
    statement: str
    estimator: str
    value: float | None
    interval: tuple | None          # (low, high)
    level: float | None             # of the interval, e.g. 0.95
    counts: dict
    domain: dict
    defeaters: tuple                # of {"id", "text", "status"}

    def __post_init__(self):
        check_claim(asdict(self))

    def to_dict(self):
        return json.loads(_canonical(asdict(self)))


def check_claim(claim):
    """Raise EvidenceError unless the claim (a dict) states what it must."""
    name = claim.get("id")
    for key in ("id", "requirement", "spec", "spec_sha256", "statement", "estimator"):
        if not isinstance(claim.get(key), str) or not claim[key]:
            raise EvidenceError(f'claim {name!r}: needs a text "{key}"')
    domain = claim.get("domain")
    if not isinstance(domain, dict):
        raise EvidenceError(f"claim {name!r}: needs a validity domain")
    for key in ("model", "profile", "does_not_cover"):
        if not domain.get(key):
            raise EvidenceError(f'claim {name!r}: the validity domain needs "{key}"')
    defeaters = claim.get("defeaters")
    if not defeaters:
        raise EvidenceError(f"claim {name!r}: needs at least one defeater")
    for d in defeaters:
        if not (isinstance(d, dict) and d.get("id") and d.get("text")
                and d.get("status") in _STATUSES):
            raise EvidenceError(f"claim {name!r}: a defeater is {{id, text, status "
                                f"({', '.join(_STATUSES)})}}")
    said = f"{claim['statement']} {claim['estimator']}".lower()
    for word in _OVERCLAIMS:
        if word in said:
            raise EvidenceError(f"claim {name!r}: {word!r} claims more than a "
                                "measurement can")


def domain_of(scenarios, *, profile, seeds, profile_sha256=None, strata=None,
              does_not_cover=()):
    """A claim's validity domain. scenarios: the scenario dicts that were flown.
    profile: its name, or what stands for one. seeds: any description of them."""
    scenarios = list(scenarios)
    return {"model": sorted({s.get("model", 2) for s in scenarios}),
            "profile": profile, "profile_sha256": profile_sha256,
            "strata": list(strata or []), "seeds": seeds,
            "does_not_cover": [*NOT_COVERED, *does_not_cover]}


def _defeaters(extra=()):
    return tuple(dict(d) for d in (*DEFEATERS, *extra))


def _difference(row, paired):
    """(value, (low, high)) of failure rate B minus A, from a judge() "rate" row."""
    from .stats import newcombe_paired, wilson

    n_a, n_b, a, b = row["n_a"], row["n_b"], row["fail_a"], row["fail_b"]
    value = b / n_b - a / n_a
    if paired:
        both = a - row["only_a"]
        low, high = newcombe_paired(both, row["only_b"], row["only_a"],
                                    n_a - both - row["only_a"] - row["only_b"])
    else:
        (a_low, a_high), (b_low, b_high) = wilson(a, n_a), wilson(b, n_b)
        low = max(-1.0, value - math.hypot(b / n_b - b_low, a_high - a / n_a))
        high = min(1.0, value + math.hypot(b_high - b / n_b, a / n_a - a_low))
    return value, (low, high)


def claims_from_regression(report, specs, profile, *, prefix="regression",
                           does_not_cover=()):
    """One claim per spec from a regression.Report. Held-out seeds are used if the
    gate flew them, else its last look."""
    if report.profile_sha256 != profile.hash:
        raise EvidenceError("the report was made with another profile")
    if report.specs_sha256 != _sha(_canonical([s.to_dict() for s in specs])):
        raise EvidenceError("the report was made with other specs")
    held = report.held_out
    source = held or report.looks[-1]
    extra = []
    if held:
        extra.append({"id": "repeated-looks", "status": "mitigated",
                      "text": "The gate looks more than once. These counts are from "
                              "held-out seeds that no look used."})
    else:
        extra.append({"id": "repeated-looks", "status": "open",
                      "text": "The gate looks more than once and no held-out seeds "
                              "were flown; the interval is not corrected for that."})
    if report.paired:
        extra.append({"id": "determinism-sample", "status": "open",
                      "text": "Pairing rests on a determinism class measured on one "
                              "case per stratum."})
    else:
        extra.append({"id": "unpaired", "status": "accepted",
                      "text": "The versions did not share their noise: the tests are "
                              "unpaired and weaker."})
    if report.verdict == "inconclusive":
        extra.append({"id": "no-verdict", "status": "open",
                      "text": "The gate reached no verdict: " + report.reason})
    seeds = {"first": profile.seed,
             "calibration_per_stratum": report.settings["calibration"],
             "largest_look_per_stratum": report.settings["looks"][-1],
             "held_out_per_stratum": report.settings["held_out"]}
    domain = domain_of((s for s, _ in profile.strata.values()), profile=profile.name
                       or "unnamed", profile_sha256=profile.hash,
                       strata=profile.strata, seeds=seeds,
                       does_not_cover=("single strata: the estimate is of the pooled "
                                       "mix of the profile", *does_not_cover))
    claims = []
    for spec in specs:
        row = next(r for r in source["harm"] if r["spec"] == spec.id
                   and r["group"] == "all" and r["test"] == "rate")
        value, interval = _difference(row, report.paired)
        counts = {k: row[k] for k in ("n_a", "n_b", "fail_a", "fail_b", "only_a",
                                      "only_b") if k in row}
        counts["determinism"] = (f"A {report.determinism['a']} "
                                 f"B {report.determinism['b']}")
        claims.append(Claim(
            f"{prefix}-{spec.id}", spec.requirement, spec.id, spec_hash(spec),
            f"Version B failed {spec.id} in {row['fail_b']} of {row['n_b']} flights and "
            f"version A in {row['fail_a']} of {row['n_a']}. The gate's verdict on the "
            f"whole comparison is '{report.verdict}'.",
            "failure rate of B minus that of A, "
            + ("paired Newcombe interval (method 10)" if report.paired
               else "unpaired Newcombe interval"),
            value, interval, 0.95, counts, domain, _defeaters(extra)))
    return claims


def claim_from_rate(claim_id, spec, rate, domain, *, subject="the system under test",
                    defeaters=()):
    """A claim from falsify.violation_rate()'s dict."""
    return Claim(
        claim_id, spec.requirement, spec.id, spec_hash(spec),
        f"{subject} violated {spec.id} in {rate['violations']} of {rate['n']} flights.",
        "share of flights that violate the spec, Wilson score interval",
        rate["rate"], (rate["ci_low"], rate["ci_high"]), 0.95,
        {"n": rate["n"], "violations": rate["violations"], "errors": rate["errors"],
         "min_robustness": rate["min_robustness"]},
        domain, _defeaters((
            {"id": "incomplete-is-pass", "status": "accepted",
             "text": "A flight too short to settle the requirement counts as a pass."},
            *defeaters)))


def claim_from_minimised(claim_id, minimised, *, subject="the system under test",
                         does_not_cover=()):
    """A claim that a violating case exists, from a falsify.Minimised."""
    spec = minimised.spec
    domain = domain_of([minimised.scenario], profile="one minimal scenario",
                       seeds=[minimised.seed],
                       does_not_cover=("how often this happens: one case shows that it "
                                       "can, not how likely it is", *does_not_cover))
    return Claim(
        claim_id, spec.requirement, spec.id, spec_hash(spec),
        f"There is a case in which {subject} violates {spec.id} "
        f"(robustness {minimised.robustness:+.3f}).",
        "one recorded reproducer: existence only, no rate",
        minimised.robustness, None, None,
        {"elements_before": sum(minimised.before.values()),
         "elements_after": sum(minimised.after.values()), "seed": minimised.seed,
         "byte_identical": minimised.byte_identical,
         "determinism": minimised.level},
        domain, _defeaters((
            {"id": "not-smallest", "status": "accepted",
             "text": "The reproducer is 1-minimal per element for one seed, not the "
                     "smallest possible."},)))


# --- viewer files -----------------------------------------------------------------

def _rows(path):
    with open(path, encoding="utf-8") as f:
        return [json.loads(line) for line in f if line.strip()]


def _read(path):
    return json.loads(Path(path).read_text(encoding="utf-8"))


def _write(path, data):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(data.encode("utf-8") if isinstance(data, str) else data)


def write_fault_spans(run_folder):
    """fault_spans.json in a run folder, for the viewer: when each injected fault or
    disturbance was on. Drone faults come from the run's events; wind and jamming
    zones, which make no events, last the whole run."""
    run_folder = Path(run_folder)
    scenario = _read(run_folder / "scenario.json")
    end = _rows(run_folder / "frames.jsonl")[-1]["t"]
    spans, on = [], {}
    for e in _rows(run_folder / "events.jsonl"):
        if e["type"] not in ("fault", "fault_end"):
            continue
        key = (e["drone"], e.get("fault", "unknown"))
        if e["type"] == "fault":
            on.setdefault(key, e["t"])
        elif key in on:
            spans.append({"name": key[1], "drone": key[0], "start": on.pop(key),
                          "end": e["t"]})
    spans += [{"name": name, "drone": drone, "start": start, "end": end}
              for (drone, name), start in on.items()]
    wind = scenario.get("wind", {})
    if any(wind.get(k) not in (None, 0, [0, 0], [0, 0, 0])
           for k in ("steady", "gust_strength")) or wind.get("zones"):
        spans.append({"name": "wind", "drone": None, "start": 0.0, "end": end})
    spans += [{"name": f"jamming zone {k + 1}", "drone": None, "start": 0.0, "end": end}
              for k in range(len(scenario.get("radio_zones", [])))]
    spans.sort(key=lambda s: (s["start"], s["name"], -1 if s["drone"] is None
                              else s["drone"]))
    applied = scenario.get("_fault_schedule", {})
    _write(run_folder / "fault_spans.json",
           _canonical({"format": 1, "schedule_sha256": applied.get("sha256"),
                       "spans": spans}) + "\n")
    return spans


def write_diff(run_a, run_b, spec=None):
    """diff.json in run B's folder, for the viewer: where version A flew in the
    same case, and (with a spec) the times at which only B was beyond the limit."""
    run_a, run_b = Path(run_a), Path(run_b)
    meta_a, meta_b = _read(run_a / "meta.json"), _read(run_b / "meta.json")
    for key in ("scenario_sha256", "seed"):
        if meta_a.get(key) != meta_b.get(key):
            raise EvidenceError(f"the two runs are not of the same case ({key} differs)")
    paths = {}
    for frame in _rows(run_a / "frames.jsonl"):
        for row in frame["truth"]:
            paths.setdefault(str(row[0]), []).append([frame["t"], row[2], row[3]])
    spans = []
    if spec is not None:
        from .oracle import Trace, check_spec

        a, b = (check_spec(spec, Trace.from_run(p)) for p in (run_a, run_b))
        below_a = {round(t, 6) for t, v in zip(a.times, a.margin) if v < 0}
        start = last = None
        for t, v in zip(b.times, b.margin):
            if v < 0 and round(t, 6) not in below_a:
                start = t if start is None else start
                last = t
            elif start is not None:
                spans.append({"start": start, "end": last})
                start = None
        if start is not None:
            spans.append({"start": start, "end": last})
    _write(run_b / "diff.json",
           _canonical({"format": 1, "baseline": meta_a.get("controller"),
                       "candidate": meta_b.get("controller"),
                       "spec": spec.id if spec else None, "paths": paths,
                       "spans": spans}) + "\n")
    return spans


# --- building ---------------------------------------------------------------------

def _label(label):
    if not isinstance(label, str) or not _LABEL.fullmatch(label):
        raise EvidenceError(f"a label is letters, digits, . _ -, got {label!r}")
    return label


class EvidenceBuilder:
    """Collects a campaign and writes it as a bundle."""

    def __init__(self, name, *, engine=None):
        self.engine = engine
        self.campaign = {"name": str(name), "sut": {}, "specs": {}, "profiles": {},
                         "schedules": {}, "seeds": {}, "runs": {}}
        self.files = {}
        self.claims = []

    def _add(self, path, data):
        if path in self.files:
            raise EvidenceError(f"the bundle already has {path}")
        self.files[path] = data.encode("utf-8") if isinstance(data, str) else data

    def add_sut(self, role, controller, **parameters):
        self.campaign["sut"][_label(role)] = sut_identity(controller, **parameters)

    def add_specs(self, specs):
        for s in specs:
            self.campaign["specs"][s.id] = {"requirement": s.requirement,
                                            "sha256": spec_hash(s)}

    def add_profile(self, profile):
        from .scenario import scenario_hash

        strata = {name: {"scenario_sha256": scenario_hash(s),
                         "schedule_sha256": f.hash if f else None}
                  for name, (s, f) in profile.strata.items()}
        self.campaign["profiles"][_label(profile.name or "profile")] = {
            "sha256": profile.hash, "first_seed": profile.seed, "strata": strata}
        for name, (_, schedule) in profile.strata.items():
            if schedule:
                self.campaign["schedules"][name] = schedule.hash

    def add_schedule(self, name, schedule):
        self.campaign["schedules"][_label(name)] = schedule.hash

    def add_seeds(self, label, seeds):
        self.campaign["seeds"][_label(label)] = [int(s) for s in seeds]

    def add_run(self, label, run_folder):
        """Copy a recorded run's files, leaving out the clock readings."""
        from .determinism import CLOCK_METRICS

        run_folder, label = Path(run_folder), _label(label)
        if not (run_folder / "frames.jsonl").is_file():
            raise EvidenceError(f"run {label}: there is no frames.jsonl")
        meta = _read(run_folder / "meta.json")
        meta.pop("start_time", None)
        self._add(f"runs/{label}/meta.json", _text(meta))
        if (run_folder / "metrics.json").is_file():
            metrics = _read(run_folder / "metrics.json")
            for key in CLOCK_METRICS:
                metrics.pop(key, None)
            self._add(f"runs/{label}/metrics.json", _text(metrics))
        for name in RUN_FILES:
            if (run_folder / name).is_file():
                self._add(f"runs/{label}/{name}", (run_folder / name).read_bytes())
        self.campaign["runs"][label] = {
            "seed": meta.get("seed"), "controller": meta.get("controller"),
            "model": meta.get("model"), "scenario_sha256": meta.get("scenario_sha256")}

    def add_regression(self, label, report):
        self._add(f"regression/{_label(label)}.json", _text(report.to_dict()))

    def add_repro(self, label, minimised):
        """A falsify.Minimised and its reproducer run."""
        self._add(f"repro/{_label(label)}.json", _text(minimised.to_dict()))
        self.add_run(f"repro-{label}", minimised.path)

    def add_claim(self, claim):
        if any(c.id == claim.id for c in self.claims):
            raise EvidenceError(f"two claims are called {claim.id!r}")
        self.claims.append(claim)

    def provenance(self):
        from ._capi import AW_API_VERSION
        from .determinism import toolchain_fingerprint
        from .runner import _git_commit

        return {"api_version": AW_API_VERSION,
                "toolchain": toolchain_fingerprint(self.engine),
                "package_revision": _git_commit() or "unrecorded",
                "analysis_code": code_hash()}

    def write(self, folder):
        """Write the bundle into a new or empty folder; returns the head hash."""
        if not self.claims:
            raise EvidenceError("a bundle needs at least one claim")
        folder = Path(folder)
        if folder.exists() and any(folder.iterdir()):
            raise EvidenceError(f"{folder} is not empty")
        files = {**self.files,
                 "claims.json": _text({"format": BUNDLE_FORMAT,
                                       "claims": [c.to_dict() for c in self.claims]}
                                      ).encode("utf-8")}
        contents = [("provenance", self.provenance()), ("campaign", self.campaign)]
        contents += [("file", {"path": path, "bytes": len(data), "sha256": _sha(data),
                               "links": _links(data)})
                     for path, data in sorted(files.items())]
        entries, head = [], _ZERO
        for n, (kind, content) in enumerate(contents):
            entry = {"n": n, "type": kind, "content": json.loads(_canonical(content))}
            head = _sha(head + _canonical(entry))
            entries.append({**entry, "hash": head})
        for path, data in files.items():
            _write(folder / path, data)
        _write(folder / MANIFEST, _text({"format": BUNDLE_FORMAT, "kind": KIND,
                                         "entries": entries, "head": head}))
        write_report(folder)
        return head


# --- checking (standard library only) ----------------------------------------------

@dataclass(frozen=True)
class Verification:
    ok: bool
    problem: str | None             # the first break found
    head: str | None
    files: int = 0                  # files checked


def _safe(path):
    pure = PurePosixPath(path)
    if not isinstance(path, str) or pure.is_absolute() or ".." in pure.parts \
            or "\\" in path or ":" in path:
        raise EvidenceError(f"the manifest names a path outside the bundle: {path!r}")
    return path


def _first_break(entry, data):
    """Where the file parts from what the manifest recorded."""
    old, new = entry["links"], _links(data)
    for k in range(0, min(len(old), len(new)), _LINK):
        if old[k:k + _LINK] != new[k:k + _LINK]:
            return f"line {k // _LINK + 1} was changed"
    if len(old) != len(new):
        return (f"it has {len(new) // _LINK} lines, {len(old) // _LINK} were recorded "
                f"(first difference at line {min(len(old), len(new)) // _LINK + 1})")
    return "its content differs"


def _open_bundle(folder, head=None):
    """The checked content of a bundle; EvidenceError at the first break."""
    folder = Path(folder)
    try:
        manifest = _read(folder / MANIFEST)
    except (OSError, ValueError) as e:
        raise EvidenceError(f"manifest.json cannot be read ({type(e).__name__})") from None
    if set(manifest) != {"format", "kind", "entries", "head"} \
            or manifest["format"] != BUNDLE_FORMAT or manifest["kind"] != KIND:
        raise EvidenceError("manifest.json is not an evidence manifest of format "
                            f"{BUNDLE_FORMAT}")
    previous, entries = _ZERO, manifest["entries"]
    for n, entry in enumerate(entries):
        what = f"entry {n}"
        if set(entry) != {"n", "type", "content", "hash"} or entry["n"] != n:
            raise EvidenceError(f"{what} is missing, moved or malformed")
        if entry["type"] == "file":
            what += f" ({entry['content'].get('path')})"
        kind = ("provenance", "campaign")[n] if n < 2 else "file"
        body = {k: entry[k] for k in ("n", "type", "content")}
        previous = _sha(previous + _canonical(body))
        if entry["type"] != kind or entry["hash"] != previous:
            raise EvidenceError(f"the chain breaks at {what}")
    if len(entries) < 3 or manifest["head"] != previous:
        raise EvidenceError("the chain does not end at the recorded head: entries are "
                            "missing or added")
    if head is not None and head != previous:
        raise EvidenceError("the head is not the pinned one: this is another bundle")
    files = {}
    for entry in entries[2:]:
        content = entry["content"]
        path = _safe(content["path"])
        try:
            data = (folder / path).read_bytes()
        except OSError:
            raise EvidenceError(f"{path} is missing") from None
        if _sha(data) != content["sha256"]:
            raise EvidenceError(f"{path}: {_first_break(content, data)}")
        files[path] = data
    known = {MANIFEST, *REPORTS, *files}
    for found in sorted(folder.rglob("*")):
        name = found.relative_to(folder).as_posix()
        if found.is_file() and name not in known:
            raise EvidenceError(f"{name} is not in the manifest")
    if "claims.json" not in files:
        raise EvidenceError("there is no claim ledger")
    claims = json.loads(files["claims.json"])["claims"]
    for claim in claims:
        check_claim(claim)

    def group(prefix):
        return {p[len(prefix):-5]: json.loads(d) for p, d in files.items()
                if p.startswith(prefix) and p.endswith(".json")}

    return {"head": previous, "provenance": entries[0]["content"],
            "campaign": entries[1]["content"], "claims": claims,
            "files": [e["content"] for e in entries[2:]],
            "regressions": group("regression/"), "repros": group("repro/")}


def load_bundle(folder, head=None):
    """A verified bundle's content, as the report is made from. Raises
    EvidenceError at the first break."""
    return _open_bundle(folder, head)


def verify_bundle(folder, head=None):
    """Check the chain, every file, the claims and the reports. head: the pinned
    head hash, if you have it."""
    folder = Path(folder)
    try:
        data = _open_bundle(folder, head)
        for name, render in zip(REPORTS, (render_markdown, render_html)):
            path = folder / name
            if path.is_file() and path.read_bytes() != render(data).encode("utf-8"):
                raise EvidenceError(f"{name} is not what the bundle renders")
    except EvidenceError as e:
        return Verification(False, str(e), None)
    except (OSError, ValueError, KeyError, TypeError, AttributeError, IndexError) as e:
        return Verification(False, f"the bundle is malformed ({type(e).__name__}: {e})",
                            None)
    return Verification(True, None, data["head"], len(data["files"]))


# --- the report --------------------------------------------------------------------

def _number(value):
    if value is None:
        return "-"
    return f"{value:+.3f}" if isinstance(value, float) else str(value)


def _blocks(data):
    """The report as [(kind, content)], so both formats say the same."""
    p, c = data["provenance"], data["campaign"]
    t = p["toolchain"]
    out = [
        ("h1", f"Assurance report: {c['name']}"),
        ("p", "This report records what was flown and measured, and under which "
              "conditions. It states where the numbers come from. It does not say "
              "that anything is safe, and it is no statement about any standard."),
        ("p", f"Head hash of the evidence bundle: {data['head']}"),
        ("h2", "Provenance"),
        ("ul", [
            f"engine {t['engine']} {t['engine_version']}, API {p['api_version']}, "
            f"binary sha256 {t['engine_binary_sha256']}",
            f"engine build: {t['build_info']}",
            f"Python {t['python']} ({t['python_implementation']}), {t['system']} "
            f"{t['release']}, {t['machine']}",
            f"package revision {p['package_revision']}",
            f"analysis code sha256 {p['analysis_code']['sha256']}"]),
        ("h2", "Campaign"),
    ]
    items = []
    for role, sut in sorted(c["sut"].items()):
        sources = ", ".join(f"{k} {v[:12]}" for k, v in sorted(sut["sources"].items()))
        items.append(f"system under test {role}: {sut['name']} ({sources or 'package'})")
    for name, spec in sorted(c["specs"].items()):
        items.append(f"spec {name} ({spec['requirement']}), sha256 {spec['sha256']}")
    for name, profile in sorted(c["profiles"].items()):
        items.append(f"profile {name}, sha256 {profile['sha256']}, strata "
                     f"{', '.join(sorted(profile['strata']))}, first seed "
                     f"{profile['first_seed']}")
    for name, digest in sorted(c["schedules"].items()):
        items.append(f"fault schedule {name}, sha256 {digest}")
    for name, seeds in sorted(c["seeds"].items()):
        items.append(f"seeds {name}: {', '.join(map(str, seeds))}")
    for name, run in sorted(c["runs"].items()):
        items.append(f"recorded run {name}: {run['controller']}, seed {run['seed']}, "
                     f"model {run['model']}")
    out.append(("ul", items or ["nothing recorded"]))

    out.append(("h2", "Claims"))
    for claim in data["claims"]:
        domain = claim["domain"]
        interval = ("-" if claim["interval"] is None else
                    f"{_number(claim['interval'][0])} to "
                    f"{_number(claim['interval'][1])} ({claim['level']:.0%})")
        out += [
            ("h3", f"{claim['id']} (requirement {claim['requirement']}, spec "
                   f"{claim['spec']})"),
            ("p", claim["statement"]),
            ("ul", [f"estimator: {claim['estimator']}",
                    f"value: {_number(claim['value'])}, interval: {interval}",
                    "counts: " + ", ".join(f"{k} {v}" for k, v in
                                           sorted(claim["counts"].items())),
                    f"valid for: model {', '.join(map(str, domain['model']))}; profile "
                    f"{domain['profile']}"
                    + (f" (sha256 {domain['profile_sha256']})"
                       if domain.get("profile_sha256") else "")
                    + f"; seeds {_canonical(domain['seeds'])}"]),
            ("p", "Does not cover:"),
            ("ul", domain["does_not_cover"]),
            ("p", "Defeaters:"),
            ("ul", [f"[{d['status']}] {d['id']}: {d['text']}"
                    for d in claim["defeaters"]]),
        ]

    out.append(("h2", "Differential failures"))
    if not data["regressions"]:
        out.append(("p", "No version comparison was recorded."))
    for name, report in sorted(data["regressions"].items()):
        out += [("h3", name),
                ("p", f"Verdict: {report['verdict']}. {report['reason']}. "
                      f"{report['flights']} flights, "
                      f"{'paired' if report['paired'] else 'unpaired'} tests.")]
        cases = report["differential"]
        if cases:
            out.append(("table", (
                ("spec", "stratum", "seed", "robustness A", "robustness B"),
                [(d["spec"], d["stratum"], str(d["seed"]), _number(d["robustness_a"]),
                  _number(d["robustness_b"])) for d in cases])))
        else:
            out.append(("p", "No case in which only B fails."))

    out.append(("h2", "Minimal reproducers"))
    if not data["repros"]:
        out.append(("p", "No reproducer was recorded."))
    for name, small in sorted(data["repros"].items()):
        out += [("h3", name),
                ("ul", [f"spec {small['spec']['id']}, seed {small['seed']}",
                        f"robustness {_number(small['robustness'])}, violated at "
                        f"{_number(small['violation_time'])} s",
                        f"elements {sum(small['elements_before'].values())} -> "
                        f"{sum(small['elements_after'].values())}: "
                        + ", ".join(f"{k} {v}" for k, v in
                                    sorted(small["elements_after"].items())),
                        f"scenario sha256 {small['scenario_sha256']}",
                        f"recorded run: runs/repro-{name}"])]

    out += [("h2", "Files in the chain"),
            ("table", (("file", "bytes", "sha256"),
                       [(f["path"], str(f["bytes"]), f["sha256"])
                        for f in data["files"]]))]
    return out


def _plain(text):
    return " ".join(str(text).split())


def render_markdown(data):
    """The report of load_bundle()'s content as Markdown."""
    def safe(text):
        return _plain(text).replace("\\", "\\\\").replace("|", "\\|") \
            .replace("<", "&lt;").replace("*", "\\*").replace("[", "\\[")

    out = []
    for kind, content in _blocks(data):
        if kind[0] == "h":
            out.append("#" * int(kind[1]) + " " + safe(content))
        elif kind == "p":
            out.append(safe(content))
        elif kind == "ul":
            out.append("\n".join("- " + safe(x) for x in content))
        else:
            header, rows = content
            out.append("\n".join(
                ["| " + " | ".join(header) + " |", "|" + " --- |" * len(header)]
                + ["| " + " | ".join(map(safe, row)) + " |" for row in rows]))
    return "\n\n".join(out) + "\n"


_STYLE = ("body{font:15px/1.5 system-ui,sans-serif;max-width:60rem;margin:2rem auto;"
          "padding:0 1rem}table{border-collapse:collapse;display:block;overflow-x:auto}"
          "td,th{border:1px solid #bbb;padding:2px 8px;text-align:left}"
          "li,p{overflow-wrap:anywhere}")


def render_html(data):
    """The same report as one self-contained HTML page."""
    def safe(text):
        return html.escape(_plain(text))

    def row(tag, cells):
        return "<tr>" + "".join(f"<{tag}>{safe(c)}</{tag}>" for c in cells) + "</tr>"

    body = []
    for kind, content in _blocks(data):
        if kind == "ul":
            body.append("<ul>" + "".join(f"<li>{safe(x)}</li>" for x in content) + "</ul>")
        elif kind == "table":
            header, rows = content
            body.append("<table>" + row("th", header)
                        + "".join(row("td", r) for r in rows) + "</table>")
        else:
            body.append(f"<{kind}>{safe(content)}</{kind}>")
    title = safe(f"Assurance report: {data['campaign']['name']}")
    return ('<!DOCTYPE html>\n<html lang="en">\n<head>\n<meta charset="utf-8">\n'
            '<meta name="viewport" content="width=device-width, initial-scale=1">\n'
            f"<title>{title}</title>\n<style>{_STYLE}</style>\n</head>\n<body>\n"
            + "\n".join(body) + "\n</body>\n</html>\n")


def write_report(folder):
    """(Re)write report.md and report.html from the bundle."""
    data = _open_bundle(folder)
    _write(Path(folder) / "report.md", render_markdown(data))
    _write(Path(folder) / "report.html", render_html(data))


def main(argv=None):
    args = sys.argv[1:] if argv is None else list(argv)
    head = None
    if len(args) == 3 and args[1] == "--head":
        head = args.pop()
        args.pop()
    if len(args) != 1:
        print("usage: python evidence.py BUNDLE [--head HASH]", file=sys.stderr)
        return 2
    found = verify_bundle(args[0], head)
    if found.ok:
        print(f"PASS {found.files} files, head {found.head}")
        return 0
    print(f"FAIL {found.problem}")
    return 1


if __name__ == "__main__":
    sys.exit(main())
