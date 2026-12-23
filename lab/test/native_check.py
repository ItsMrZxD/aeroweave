"""Pass mark 1, the PC's own engine: flies flight files of the lab and compares fingerprints.

    node lab/test/cases.js && python lab/test/native_check.py [flights.json]
"""

import ctypes
import hashlib
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "python"))

from aeroweave import CEngine, Command  # noqa: E402
from aeroweave import _capi  # noqa: E402


def fly(engine, flight):
    """The fingerprint after the last step."""
    world = engine.create(flight["scenario"], seed=flight["seed"])
    lib, handle = world._lib, world._h
    n = len(flight["scenario"]["drones"])
    three, four = (_capi.aw_state3 * n)(), (_capi.aw_state4 * n)()
    digest = hashlib.sha256()
    for step in range(flight["steps"]):
        for o in flight["overrides"]:
            if o["step"] == step:
                assert lib.aw_override(handle, o["kind"], -1, 1) == 0
        for f in flight["faults"]:
            if f["step"] == step:
                for i in range(flight["count"]):
                    if f["drone"] in (-1, i):
                        fault = _capi.aw_fault(kind=f["kind"], drone_id=i, strength=f["strength"])
                        assert lib.aw_inject(handle, ctypes.byref(fault)) == 0
        world.step({c[0]: Command.velocity(*c[1:]) for c in flight["commands"][step]})
        assert lib.aw_truth3(handle, three, n) == n and lib.aw_truth4(handle, four, n) == n
        digest.update(bytes(three))
        digest.update(bytes(four))
    world.close()
    return digest.hexdigest()[:12]


def main():
    path = Path(sys.argv[1]) if len(sys.argv) > 1 else ROOT / "build" / "lab" / "flights.json"
    flights = json.loads(path.read_text(encoding="utf-8"))
    flights = flights if isinstance(flights, list) else [flights]
    engine, wrong = CEngine(), 0
    for k, flight in enumerate(flights, 1):
        ours = fly(engine, flight)
        same = ours == flight["fingerprint"]
        wrong += not same
        if not same or len(flights) == 1:
            print(f"flight {k}: {'same' if same else 'DIFFERENT'}, {ours} here, "
                  f"{flight['fingerprint']} in the browser")
    print(f"{len(flights) - wrong} of {len(flights)} flights have the same fingerprint")
    return 1 if wrong else 0


if __name__ == "__main__":
    sys.exit(main())
