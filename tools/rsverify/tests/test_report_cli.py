from __future__ import annotations

import json
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

from rsverify.checks import CheckResult, Severity, Status
from rsverify.cli import main
from rsverify.report import Report

from .conftest import DATA, SPECS


def _result(cid: str, status: Status, severity: Severity = Severity.ERROR) -> CheckResult:
    return CheckResult(cid, "geometry/deskew", severity, status, 1.5, "x < 1", "msg <&>")


def test_report_verdict_and_counts() -> None:
    r = Report("d", "s", [_result("a", Status.PASS), _result("b", Status.FAIL, Severity.WARNING)])
    assert r.passed
    assert "PASSED" in r.summary()
    r.results.append(_result("c", Status.ERROR))
    assert not r.passed
    assert [x.check_id for x in r.blocking] == ["c"]


def test_junit_xml_is_valid_and_typed() -> None:
    r = Report(
        "d",
        "s",
        [
            _result("a", Status.PASS),
            _result("b", Status.FAIL),
            _result("c", Status.ERROR, Severity.WARNING),
        ],
    )
    root = ET.fromstring(r.to_junit())
    suite = root.find("testsuite")
    assert suite is not None
    assert suite.get("tests") == "3"
    assert suite.get("failures") == "1"
    assert suite.get("errors") == "1"
    cases = {c.get("name"): c for c in suite.iter("testcase")}
    assert cases["a"].find("failure") is None
    fail = cases["b"].find("failure")
    assert fail is not None
    assert fail.get("type") == "error"
    assert fail.get("message") == "msg <&>"
    err = cases["c"].find("error")
    assert err is not None
    assert err.get("type") == "warning"
    assert cases["b"].get("classname") == "geometry/deskew"


def test_html_escapes_and_shows_verdict() -> None:
    page = Report("d<x>", "s", [_result("b", Status.FAIL)]).to_html()
    assert "d&lt;x&gt;" in page
    assert "<x>" not in page
    assert "verdict failed" in page


def test_check_command_end_to_end(tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
    code = main(
        [
            "check",
            "--metrics",
            str(DATA / "metrics_tiny.json"),
            "--spec",
            str(SPECS / "synthetic_tiny.toml"),
            "--out",
            str(tmp_path),
        ]
    )
    assert code == 0
    out = capsys.readouterr().out
    assert "rsverify PASSED" in out
    report = json.loads((tmp_path / "rsverify.json").read_text())
    assert report["passed"] is True
    assert (tmp_path / "rsverify.junit.xml").is_file()
    assert (tmp_path / "rsverify.html").is_file()


def test_regression_fails_the_run(tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
    doc = json.loads((DATA / "metrics_tiny.json").read_text())
    doc["sync"]["official"]["all_identical"] = False  # a broken sync change
    bad = tmp_path / "bad.json"
    bad.write_text(json.dumps(doc))
    code = main(
        [
            "check",
            "--metrics",
            str(bad),
            "--spec",
            str(SPECS / "synthetic_tiny.toml"),
            "--out",
            str(tmp_path / "r"),
        ]
    )
    assert code == 1
    out = capsys.readouterr().out
    assert "BLOCK sync.matches_official [preprocess/sync]" in out


def test_bad_inputs_exit_2(tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
    spec = tmp_path / "s.toml"
    spec.write_text("[[check]]\n")
    code = main(
        [
            "check",
            "--metrics",
            str(DATA / "metrics_tiny.json"),
            "--spec",
            str(spec),
            "--out",
            str(tmp_path),
        ]
    )
    assert code == 2
    assert "missing key" in capsys.readouterr().err


def test_benchmarks_in_report(tmp_path: Path) -> None:
    base = tmp_path / "base.json"
    assert (
        main(["baseline", "--bench-json", str(DATA / "bench_small.json"), "--out", str(base)]) == 0
    )
    code = main(
        [
            "check",
            "--metrics",
            str(DATA / "metrics_tiny.json"),
            "--spec",
            str(SPECS / "synthetic_tiny.toml"),
            "--out",
            str(tmp_path / "r"),
            "--bench-json",
            str(DATA / "bench_small.json"),
            "--bench-baseline",
            str(base),
        ]
    )
    assert code == 0
    report = json.loads((tmp_path / "r" / "rsverify.json").read_text())
    # spec includes BM_Deskew* and BM_ProjectPoints; BM_TrajectoryAt is filtered out
    assert [b["name"] for b in report["benchmarks"]] == ["BM_Deskew/64", "BM_ProjectPoints"]
    assert "Benchmarks (CPU ms)" in (tmp_path / "r" / "rsverify.html").read_text()


def test_run_command_with_real_cli(roadsense_bin: Path, tiny_extract: Path, tmp_path: Path) -> None:
    code = main(
        [
            "run",
            "--roadsense",
            str(roadsense_bin),
            "--drive",
            str(tiny_extract),
            "--stride",
            "1",
            "--spec",
            str(SPECS / "synthetic_tiny.toml"),
            "--out",
            str(tmp_path),
        ]
    )
    assert code == 0
    assert (tmp_path / "metrics.json").is_file()
