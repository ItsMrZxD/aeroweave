"""Run an AEROWEAVE experiment without setting PYTHONPATH.

    python run_experiment.py experiments/crossing-naive-vs-orca.json [--workers N] [--record none|failures|all]

Same as `python -m aeroweave.experiment ...` with the `python/` folder on the path.
"""
import pathlib
import runpy
import sys

if __name__ == "__main__":  # guard: worker processes re-import this file on Windows
    sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent / "python"))
    runpy.run_module("aeroweave.experiment", run_name="__main__", alter_sys=True)
