from __future__ import annotations

import json
from pathlib import Path

import pytest

from rsverify.metrics import MetricNotFoundError, Metrics, RoadsenseError, run_roadsense


def test_dotted_paths(tiny_metrics: Metrics) -> None:
    assert tiny_metrics.drive == "2030_01_01_drive_0001"
    assert tiny_metrics.get("validation.extract.ok") is True
    assert tiny_metrics.get("sync.official.identical_frames") == 4


def test_list_index_and_selector(tiny_metrics: Metrics) -> None:
    assert tiny_metrics.get("rectification.cameras.0.cam") == 0
    by_cam = tiny_metrics.get("rectification.cameras[cam=2].mae")
    assert by_cam == pytest.approx(7.5346, abs=1e-3)
    oxts = tiny_metrics.get("sync.streams[name=oxts].matched")
    assert oxts == 4


@pytest.mark.parametrize(
    ("path", "reason"),
    [
        ("sync.nope", "missing key 'nope'"),
        ("rectification.cameras[cam=9].mae", "no element with cam=9"),
        ("rectification.cameras.7", "index 7 out of range"),
        ("sync.max_abs_residual_ms.deeper", "cannot resolve 'deeper'"),
    ],
)
def test_missing_paths_explain_why(tiny_metrics: Metrics, path: str, reason: str) -> None:
    with pytest.raises(MetricNotFoundError) as e:
        tiny_metrics.get(path)
    assert reason in str(e.value)


def test_failed_stage_and_null_are_reported() -> None:
    m = Metrics({"schema": 1, "deskew": {"error": "boom", "code": "kMissing"}, "x": None})
    with pytest.raises(MetricNotFoundError, match="stage failed: boom"):
        m.get("deskew.raw_median_m")
    with pytest.raises(MetricNotFoundError, match="null"):
        m.get("x")


def test_rejects_other_documents() -> None:
    with pytest.raises(ValueError, match="schema 1"):
        Metrics.from_text(json.dumps({"schema": 2}))
    with pytest.raises(ValueError, match="schema 1"):
        Metrics.from_text("[]")


def test_missing_binary_is_a_clear_error(tmp_path: Path) -> None:
    with pytest.raises(RoadsenseError, match="not found"):
        run_roadsense(tmp_path / "no-such-binary", tmp_path, tmp_path / "m.json")


def test_failing_binary_reports_exit_code(tmp_path: Path) -> None:
    script = tmp_path / "fake"
    script.write_text("#!/bin/sh\necho 'drive is corrupt' >&2\nexit 1\n")
    script.chmod(0o755)
    with pytest.raises(RoadsenseError, match="exited with 1: drive is corrupt"):
        run_roadsense(script, tmp_path, tmp_path / "m.json")


def test_real_cli_on_synthetic_fixture(
    roadsense_bin: Path, tiny_extract: Path, tmp_path: Path
) -> None:
    m = run_roadsense(roadsense_bin, tiny_extract, tmp_path / "m.json", stride=1)
    assert m.get("sync.official.all_identical") is True
    assert m.get("player.frames") == 6
