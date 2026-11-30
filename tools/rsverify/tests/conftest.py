from __future__ import annotations

import os
from pathlib import Path

import pytest

from rsverify.metrics import Metrics

HERE = Path(__file__).resolve().parent
DATA = HERE / "data"
REPO = HERE.parents[2]
SPECS = HERE.parent / "specs"


@pytest.fixture
def tiny_metrics() -> Metrics:
    return Metrics.load(DATA / "metrics_tiny.json")


@pytest.fixture
def roadsense_bin() -> Path:
    """The C++ CLI from the release build; tests that need it skip when it is not built."""
    path = Path(os.environ.get("RS_ROADSENSE", REPO / "build/release/apps/roadsense"))
    if not path.is_file():
        pytest.skip(f"roadsense CLI not built ({path}); set RS_ROADSENSE")
    return path


@pytest.fixture
def tiny_extract() -> Path:
    return REPO / "tests/fixtures/synth_tiny/2030_01_01/2030_01_01_drive_0001_extract"
