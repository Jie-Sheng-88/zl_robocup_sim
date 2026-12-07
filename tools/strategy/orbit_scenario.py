#!/usr/bin/env python3
"""Placement scenarios for the striker's orbit around the ball (Adjust / Chase circle_back).

A thin wrapper: scenario.py run on the built-in scenarios/goal_side_orbit.yaml, same options as before.

  python3 tools/strategy/orbit_scenario.py --list
  python3 tools/strategy/orbit_scenario.py all --robot robot_05 --brain-ws /path/to/brain_ws
  docker/sim.sh exec "cd /ws/zl_robocup_sim && python3 tools/strategy/orbit_scenario.py all"
  ... --record DIR [--label NAME]     also record the sim's 3D view of every run

See scenario.py and docs/strategy-testing.md (Placement scenarios) for what is measured and recorded. Default JSONL:
results/orbit/<timestamp>.jsonl.
"""
from __future__ import annotations

import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import scenario  # noqa: E402

SCENARIO_FILE = HERE / "scenarios" / "goal_side_orbit.yaml"


def main() -> int:
    argv = sys.argv[1:]
    if "--events-helper" not in argv:
        if not any(a == "--out" or a.startswith("--out=") for a in argv):
            argv += ["--out", str(scenario.ROOT / "results/orbit" / (time.strftime("%Y%m%d_%H%M%S") + ".jsonl"))]
        argv = [str(SCENARIO_FILE)] + argv
    return scenario.main(argv)


if __name__ == "__main__":
    sys.exit(main())
