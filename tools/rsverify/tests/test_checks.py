from __future__ import annotations

import pytest

from rsverify.checks import RangeCheck, RelativeCheck, Severity, Status, ThresholdCheck
from rsverify.metrics import Metrics

M = Metrics(
    {
        "schema": 1,
        "a": {"ok": True, "n": 4, "x": 0.25, "name": "oxts"},
        "deskew": {"raw": 0.063, "fixed": 0.061},
    }
)


@pytest.mark.parametrize(
    ("op", "value", "status"),
    [
        ("<", 0.3, Status.PASS),
        ("<", 0.25, Status.FAIL),
        ("<=", 0.25, Status.PASS),
        (">", 0.1, Status.PASS),
        (">=", 0.26, Status.FAIL),
        ("==", 0.25 + 1e-15, Status.PASS),
        ("!=", 0.25, Status.FAIL),
    ],
)
def test_threshold_operators(op: str, value: float, status: Status) -> None:
    assert ThresholdCheck("t", "c", "a.x", op, value).evaluate(M).status is status


def test_equality_on_bool_and_int_is_exact() -> None:
    assert ThresholdCheck("t", "c", "a.ok", "==", True).evaluate(M).status is Status.PASS
    assert ThresholdCheck("t", "c", "a.n", "==", 5).evaluate(M).status is Status.FAIL


def test_ordering_on_non_number_is_an_error_not_a_crash() -> None:
    r = ThresholdCheck("t", "c", "a.name", "<", 3).evaluate(M)
    assert r.status is Status.ERROR
    assert "expected a number" in r.message


def test_missing_metric_is_error_status() -> None:
    r = ThresholdCheck("t", "io/x", "a.missing", "<", 1).evaluate(M)
    assert r.status is Status.ERROR
    assert r.blocking
    assert r.component == "io/x"


def test_range_check() -> None:
    assert RangeCheck("r", "c", "a.x", 0.2, 0.3).evaluate(M).status is Status.PASS
    r = RangeCheck("r", "c", "a.x", 0.3, 0.4).evaluate(M)
    assert r.status is Status.FAIL
    assert "measured 0.25" in r.message
    with pytest.raises(ValueError, match="empty"):
        RangeCheck("r", "c", "a.x", 1.0, 0.0)


def test_relative_check_with_factor() -> None:
    better = RelativeCheck("d", "geometry/deskew", "deskew.fixed", "<", "deskew.raw")
    assert better.evaluate(M).status is Status.PASS
    much_better = RelativeCheck("d", "c", "deskew.fixed", "<", "deskew.raw", factor=0.5)
    r = much_better.evaluate(M)
    assert r.status is Status.FAIL
    assert "0.5 * deskew.raw" in r.expected


def test_warning_failures_do_not_block() -> None:
    r = ThresholdCheck("t", "c", "a.x", ">", 1.0, severity=Severity.WARNING).evaluate(M)
    assert r.status is Status.FAIL
    assert not r.blocking


def test_constructor_validation() -> None:
    with pytest.raises(ValueError, match="unknown operator"):
        ThresholdCheck("t", "c", "a.x", "=~", 1)
    with pytest.raises(ValueError, match="empty"):
        ThresholdCheck("", "c", "a.x", "<", 1)
