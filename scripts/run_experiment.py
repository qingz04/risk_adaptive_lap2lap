#!/usr/bin/env python3
"""Launch one experiment arm from its config file.

    scripts/run_experiment.py configs/exp2_ra_tsa.yaml --run-dir runs/my-run
    scripts/run_experiment.py configs/exp1_ra_sf.yaml --print

A config is a flat map of launch arguments plus two keys read by this script:
``_extends`` (configs merged in order, before the file's own keys) and
``_runs`` (the archived run IDs this arm reproduces).

The incident speed ceiling defaults to ``data/monza_incident_speed_ceiling.json``,
which is the file all 23 archived runs used (byte-identical in every one, and
its ``centerline_sha256`` matches ``monza_center.csv``). A per-run
``<run-dir>/setup/incident_speed_ceiling.json`` overrides it.
"""

import argparse
import os
import shlex
import subprocess
import sys

import yaml

LAUNCH = ["ros2", "launch", "experiment_manager", "learning.launch.py"]
REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DEFAULT_CEILING = os.path.join(REPO, "data", "monza_incident_speed_ceiling.json")


def load(path, seen=None):
    """Read a config, resolving ``_extends`` depth-first, and drop meta keys."""
    path = os.path.abspath(path)
    seen = seen or []
    if path in seen:
        raise SystemExit(f"circular _extends at {path}")
    with open(path, "r", encoding="utf-8") as handle:
        raw = yaml.safe_load(handle) or {}

    merged = {}
    for parent in raw.get("_extends", []):
        merged.update(load(os.path.join(os.path.dirname(path), parent), seen + [path]))
    merged.update({k: v for k, v in raw.items() if not k.startswith("_")})
    return merged


def as_launch_value(value):
    if isinstance(value, bool):
        return "true" if value else "false"
    return str(value)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("config", help="path to configs/<arm>.yaml")
    parser.add_argument("--run-dir", default="", help="where to snapshot v_mem each lap")
    parser.add_argument("--print", action="store_true", help="print the command, do not run")
    parser.add_argument(
        "extra", nargs="*", help="further name:=value overrides, appended last"
    )
    args = parser.parse_args()

    params = load(args.config)
    ceiling = DEFAULT_CEILING
    if args.run_dir:
        run_dir = os.path.abspath(args.run_dir)
        params["run_dir"] = run_dir
        per_run = os.path.join(run_dir, "setup", "incident_speed_ceiling.json")
        if os.path.isfile(per_run):
            ceiling = per_run
    if os.path.isfile(ceiling):
        params["incident_speed_ceiling_file"] = ceiling

    command = LAUNCH + [f"{k}:={as_launch_value(v)}" for k, v in sorted(params.items())]
    command += args.extra

    if args.print:
        print(" ".join(shlex.quote(token) for token in command))
        return 0
    return subprocess.call(command)


if __name__ == "__main__":
    sys.exit(main())
