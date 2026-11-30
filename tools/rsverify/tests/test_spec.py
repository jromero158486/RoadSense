from __future__ import annotations

from pathlib import Path

import pytest

from rsverify.checks import RangeCheck, RelativeCheck, Severity, Status, ThresholdCheck
from rsverify.metrics import Metrics
from rsverify.spec import SpecError, load_spec, parse_spec

from .conftest import SPECS

BASE = """
[[check]]
id = "a"
component = "c"
metric = "x"
"""


def test_check_kinds_are_inferred() -> None:
    spec = parse_spec(
        """
name = "demo"
[[check]]
id = "t"
component = "c"
metric = "m"
op = "<"
value = 1
[[check]]
id = "r"
component = "c"
metric = "m"
between = [0, 2]
severity = "warning"
[[check]]
id = "rel"
component = "c"
metric = "m"
op = "<"
ref = "n"
factor = 0.5
"""
    )
    assert spec.name == "demo"
    kinds = [type(c) for c in spec.checks]
    assert kinds == [ThresholdCheck, RangeCheck, RelativeCheck]
    assert spec.checks[1].severity is Severity.WARNING
    assert spec.benchmarks is None


@pytest.mark.parametrize(
    ("body", "message"),
    [
        ("", "no \\[\\[check\\]\\] entries"),
        (BASE + 'op = "<"\n', "check 'a': missing key 'value'"),
        (BASE + 'op = "<>"\nvalue = 1\n', "unknown operator"),
        (BASE + 'op = "<"\nvalue = 1\nseverity = "fatal"\n', "severity must be"),
        (BASE + 'op = "<"\nvalue = 1\n' + BASE + 'op = "<"\nvalue = 2\n', "duplicate check ids: a"),
        ("[[check]\n", "invalid TOML"),
        ('[[check]]\ncomponent = "c"\n', "check #1: missing key 'id'"),
        (BASE + 'op = "<"\nvalue = 1\n[benchmarks]\ntolerance = -1\n', "tolerance must be"),
    ],
)
def test_malformed_specs_name_the_problem(body: str, message: str) -> None:
    with pytest.raises(SpecError, match=message):
        parse_spec(body)


def test_benchmark_policy() -> None:
    spec = parse_spec(
        BASE + 'op = "<"\nvalue = 1\n[benchmarks]\ntolerance = 0.1\ninclude = ["BM_D"]\n'
    )
    assert spec.benchmarks is not None
    assert spec.benchmarks.tolerance == pytest.approx(0.1)
    assert spec.benchmarks.selected("BM_Deskew/64")
    assert not spec.benchmarks.selected("BM_Voxel")


@pytest.mark.parametrize("path", sorted(SPECS.glob("*.toml")), ids=lambda p: p.stem)
def test_shipped_specs_load(path: Path) -> None:
    spec = load_spec(path)
    assert spec.name == path.stem
    assert all(c.component for c in spec.checks)


def test_synthetic_spec_passes_on_fixture_metrics(tiny_metrics: Metrics) -> None:
    spec = load_spec(SPECS / "synthetic_tiny.toml")
    results = [c.evaluate(tiny_metrics) for c in spec.checks]
    bad = [r for r in results if r.status is not Status.PASS]
    assert not bad, bad
