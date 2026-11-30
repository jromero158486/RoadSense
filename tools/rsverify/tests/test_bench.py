from __future__ import annotations

import json
from pathlib import Path

import pytest

from rsverify.bench import (
    BenchmarkPolicy,
    Timing,
    compare_benchmarks,
    load_baseline,
    load_google_benchmark,
    write_baseline,
)
from rsverify.checks import Severity, Status

from .conftest import DATA


def test_loads_iterations_and_median_aggregates() -> None:
    t = load_google_benchmark(DATA / "bench_small.json")
    assert t["BM_Deskew/64"].cpu_ms == pytest.approx(8.0)  # median of 8.0, 8.4, 7.8
    assert t["BM_ProjectPoints"].cpu_ms == pytest.approx(0.455)  # median aggregate, not mean
    assert t["BM_TrajectoryAt"].cpu_ms == pytest.approx(118e-6)


def test_rejects_non_benchmark_json(tmp_path: Path) -> None:
    p = tmp_path / "x.json"
    p.write_text(json.dumps({"tests": []}))
    with pytest.raises(ValueError, match="not Google Benchmark JSON"):
        load_google_benchmark(p)


def test_baseline_round_trip_has_no_host_details(tmp_path: Path) -> None:
    p = tmp_path / "base.json"
    write_baseline(load_google_benchmark(DATA / "bench_small.json"), p, note="vm")
    text = p.read_text()
    assert "num_cpus" not in text
    assert load_baseline(p)["BM_Deskew/64"] == pytest.approx(8.0)
    p.write_text("{}")
    with pytest.raises(ValueError, match="not an rsverify"):
        load_baseline(p)


def test_regressions_beyond_tolerance_fail() -> None:
    current = {
        "BM_Fast": Timing("BM_Fast", 9.0, 9.0),
        "BM_Slow": Timing("BM_Slow", 14.0, 14.0),
    }
    baseline = {"BM_Fast": 10.0, "BM_Slow": 10.0, "BM_Gone": 1.0, "BM_Other": 5.0}
    policy = BenchmarkPolicy(
        tolerance=0.25, severity=Severity.ERROR, include=("BM_Fast", "BM_Slow", "BM_Gone")
    )
    deltas, results = compare_benchmarks(current, baseline, policy)
    by_id = {r.check_id: r for r in results}
    assert set(by_id) == {"bench.BM_Fast", "bench.BM_Slow", "bench.BM_Gone"}
    assert by_id["bench.BM_Fast"].status is Status.PASS
    assert by_id["bench.BM_Slow"].status is Status.FAIL
    assert "+40%" in by_id["bench.BM_Slow"].message
    assert by_id["bench.BM_Gone"].status is Status.ERROR
    assert by_id["bench.BM_Slow"].blocking
    change = {d.name: d.change for d in deltas}
    assert change["BM_Fast"] == pytest.approx(-0.1)
    assert change["BM_Gone"] is None
