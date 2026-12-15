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
