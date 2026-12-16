"""M0: the package and core dependencies import cleanly (what CI checks first)."""

import importlib

import pytest

MODULES = [
    "gdn",
    "gdn.sensors",
    "gdn.control",
    "gdn.guidance",
    "gdn.vo",
    "gdn.mapmatch",
    "gdn.estimator",
    "gdn.logger",
    "gdn.common",
    "gdn.common.frames",
    "gdn.common.types",
    "gdn.common.scenario",
    "gdn.control.pid",
    "gdn.control.mixer",
    "gdn.control.loops",
    "gdn.control.params",
    "gdn.control.flight_controller",
    "gdn.control.actuators",
    "gdn.guidance.waypoints",
    "gdn.sensors.webots_sensors",
    "gdn.runner",
    "numpy",
    "scipy",
    "cv2",
    "pandas",
    "matplotlib",
    "yaml",
]


@pytest.mark.parametrize("name", MODULES)
def test_imports(name: str) -> None:
    importlib.import_module(name)
