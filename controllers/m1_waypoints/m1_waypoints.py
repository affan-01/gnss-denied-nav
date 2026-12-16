"""M1 entry point: hover / waypoint flight on GPS.

Thin on purpose: all logic is in src/gdn. Pick the scenario with the GDN_SCENARIO environment
variable (scripts/run_extern.ps1 -Scenario ...). Default: configs/scenarios/m1_hover.yaml.
"""

import os
from pathlib import Path

from controller import Robot  # provided by Webots via webots-controller.exe

from gdn.common.scenario import load_scenario
from gdn.runner import fly

REPO = Path(__file__).resolve().parents[2]


def main() -> None:
    scenario_path = Path(os.environ.get("GDN_SCENARIO", REPO / "configs/scenarios/m1_hover.yaml"))
    scenario = load_scenario(scenario_path)
    print(f"scenario: {scenario.name} ({scenario_path})")
    fly(Robot(), scenario)


if __name__ == "__main__":
    main()
