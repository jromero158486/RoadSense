"""Google Benchmark results: loading, a compact baseline format, and regression checks."""

from __future__ import annotations

import json
import statistics
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from rsverify.checks import CheckResult, Severity, Status

_TO_MS = {"ns": 1e-6, "us": 1e-3, "ms": 1.0, "s": 1e3}


@dataclass(frozen=True)
class Timing:
    name: str
    cpu_ms: float
    real_ms: float


def load_google_benchmark(path: Path) -> dict[str, Timing]:
    """Reads `--benchmark_format=json` output. With repetitions, the median aggregate is used;
    otherwise the median over the iteration entries of each benchmark."""
    doc = json.loads(path.read_text(encoding="utf-8"))
    entries = doc.get("benchmarks")
    if not isinstance(entries, list):
        raise ValueError(f"{path}: no 'benchmarks' list (not Google Benchmark JSON)")
    medians: dict[str, Timing] = {}
    runs: dict[str, list[Timing]] = {}
    for e in entries:
        unit = _TO_MS.get(e.get("time_unit", "ns"))
        if unit is None:
            raise ValueError(f"{path}: unknown time_unit {e.get('time_unit')!r}")
        name = str(e.get("run_name", e["name"]))
        t = Timing(name, float(e["cpu_time"]) * unit, float(e["real_time"]) * unit)
        if e.get("run_type") == "aggregate":
            if e.get("aggregate_name") == "median":
                medians[name] = t
        else:
            runs.setdefault(name, []).append(t)
    out = dict(medians)
    for name, ts in runs.items():
        if name not in out:
            out[name] = Timing(
                name,
                statistics.median(t.cpu_ms for t in ts),
                statistics.median(t.real_ms for t in ts),
            )
    return out


def write_baseline(timings: dict[str, Timing], path: Path, note: str = "") -> None:
    """Compact, host-independent baseline: name -> cpu_ms (no machine details)."""
    doc: dict[str, Any] = {
        "format": "rsverify-bench-baseline/1",
        "note": note,
        "cpu_ms": {name: round(t.cpu_ms, 6) for name, t in sorted(timings.items())},
    }
    path.write_text(json.dumps(doc, indent=2) + "\n", encoding="utf-8")


def load_baseline(path: Path) -> dict[str, float]:
    doc = json.loads(path.read_text(encoding="utf-8"))
    if doc.get("format") != "rsverify-bench-baseline/1":
        raise ValueError(f"{path}: not an rsverify benchmark baseline")
    return {str(k): float(v) for k, v in doc["cpu_ms"].items()}


@dataclass(frozen=True)
class BenchmarkPolicy:
    tolerance: float = 0.25  # allowed relative slow-down before a regression is reported
    severity: Severity = Severity.WARNING
    include: tuple[str, ...] = ()  # name prefixes; empty = every benchmark in the baseline

    def selected(self, name: str) -> bool:
        return not self.include or any(name.startswith(p) for p in self.include)


@dataclass(frozen=True)
class BenchmarkDelta:
    name: str
    baseline_ms: float
    current_ms: float | None

    @property
    def change(self) -> float | None:
        if self.current_ms is None or self.baseline_ms <= 0.0:
            return None
        return self.current_ms / self.baseline_ms - 1.0


def compare_benchmarks(
    current: dict[str, Timing], baseline: dict[str, float], policy: BenchmarkPolicy
) -> tuple[list[BenchmarkDelta], list[CheckResult]]:
    deltas: list[BenchmarkDelta] = []
    results: list[CheckResult] = []
    for name, base_ms in sorted(baseline.items()):
        if not policy.selected(name):
            continue
        cur = current.get(name)
        delta = BenchmarkDelta(name, base_ms, None if cur is None else cur.cpu_ms)
        deltas.append(delta)
        limit = base_ms * (1.0 + policy.tolerance)
        expected = f"cpu <= {limit:.4g} ms (baseline {base_ms:.4g} ms + {policy.tolerance:.0%})"
        if delta.current_ms is None:
            status, message = Status.ERROR, "benchmark missing from the current run"
        elif delta.current_ms <= limit:
            status, message = Status.PASS, "ok"
        else:
            status = Status.FAIL
            message = f"{delta.current_ms:.4g} ms is {delta.change:+.0%} vs baseline"
        results.append(
            CheckResult(
                check_id=f"bench.{name}",
                component=f"benchmark/{name.split('/')[0]}",
                severity=policy.severity,
                status=status,
                measured=None if delta.current_ms is None else round(delta.current_ms, 6),
                expected=expected,
                message=message,
                description="CPU time regression against the stored baseline",
            )
        )
    return deltas, results
