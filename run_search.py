"""Run an AEROWEAVE failure search without setting PYTHONPATH.

    python run_search.py searches/robust-orca-crossing.json [--workers N] [--budget N] [--save] [--out DIR]

Same as `python -m aeroweave.search ...` with the `python/` folder on the path.
"""
import pathlib
import runpy
import sys

if __name__ == "__main__":  # guard: worker processes re-import this file on Windows
    sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent / "python"))
    runpy.run_module("aeroweave.search", run_name="__main__", alter_sys=True)
