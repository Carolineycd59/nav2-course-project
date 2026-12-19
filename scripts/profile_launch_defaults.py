#!/usr/bin/env python3
"""Read the default planner/controller from one student profile."""
from __future__ import annotations

import argparse
from pathlib import Path

import yaml


PLANNERS = {"navfn_astar", "navfn_dijkstra", "smac2d", "theta_star"}
CONTROLLERS = {"rpp", "dwb"}


def read_defaults(path: str | Path) -> tuple[str, str, str]:
    profile_path = Path(path)
    if not profile_path.is_file():
        raise ValueError(f"profile not found: {profile_path}")
    data = yaml.safe_load(profile_path.read_text(encoding="utf-8")) or {}
    planners = data.get("planner_pair")
    controllers = data.get("controller_pair")
    if not isinstance(planners, list) or len(planners) < 1 or planners[0] not in PLANNERS:
        raise ValueError("profile planner_pair[0] is missing or unsupported")
    if not isinstance(controllers, list) or len(controllers) < 1 or controllers[0] not in CONTROLLERS:
        raise ValueError("profile controller_pair[0] is missing or unsupported")
    keepout = data.get("keepout_mask", "")
    if keepout and not isinstance(keepout, str):
        raise ValueError("profile keepout_mask must be a path string")
    return planners[0], controllers[0], keepout


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("profile")
    args = parser.parse_args()
    planner, controller, keepout = read_defaults(args.profile)
    print(f"{planner}\t{controller}\t{keepout}")


if __name__ == "__main__":
    main()
