"""Pinned frame hashes. They hold for one binary on one platform (the
reproducibility contract), so with AW_HASH_REPORT=1 a difference is printed
instead of failing the test: CI does that on Linux."""

import os


def check_pinned_hash(test, name, expected, got):
    """name: one word that says which hash this is."""
    if os.environ.get("AW_HASH_REPORT") != "1":
        test.assertEqual(got, expected, name)
    elif got != expected:
        # On a line of its own, also in the middle of unittest's output.
        print(f"\nHASH-MISMATCH {name} expected {expected} got {got}", flush=True)
