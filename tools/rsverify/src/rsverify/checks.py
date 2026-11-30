"""Checks: one expectation about the pipeline output each, with an owning component."""

from __future__ import annotations

import math
import operator
from abc import ABC, abstractmethod
from collections.abc import Callable
from dataclasses import dataclass
from enum import StrEnum
from typing import Any

from rsverify.metrics import MetricNotFoundError, Metrics


class Severity(StrEnum):
    ERROR = "error"  # fails the run
    WARNING = "warning"  # reported, does not fail the run


class Status(StrEnum):
    PASS = "pass"
    FAIL = "fail"
    ERROR = "error"  # the check could not be evaluated (missing metric, bad type)


@dataclass(frozen=True)
class CheckResult:
    check_id: str
    component: str
    severity: Severity
    status: Status
    measured: Any
    expected: str
    message: str
    description: str = ""

    @property
    def blocking(self) -> bool:
        """True when this result must fail the run."""
        return self.status is not Status.PASS and self.severity is Severity.ERROR


def _close(a: Any, b: Any) -> bool:
    if isinstance(a, bool) or isinstance(b, bool):
        return bool(a == b)
    if isinstance(a, int | float) and isinstance(b, int | float):
        return math.isclose(a, b, rel_tol=1e-9, abs_tol=1e-12)
    return bool(a == b)


OPERATORS: dict[str, Callable[[Any, Any], bool]] = {
    "==": _close,
    "!=": lambda a, b: not _close(a, b),
    "<": operator.lt,
    "<=": operator.le,
    ">": operator.gt,
    ">=": operator.ge,
}


def _number(value: Any, what: str) -> float:
    if isinstance(value, bool) or not isinstance(value, int | float):
        raise TypeError(f"{what} is {value!r}, expected a number")
    return float(value)


class Check(ABC):
    """Base class: identity, ownership and severity; subclasses define the comparison."""

    def __init__(
        self,
        check_id: str,
        component: str,
        severity: Severity = Severity.ERROR,
        description: str = "",
    ) -> None:
        if not check_id:
            raise ValueError("check id must not be empty")
        self.check_id = check_id
        self.component = component
        self.severity = severity
        self.description = description

    def evaluate(self, metrics: Metrics) -> CheckResult:
        try:
            ok, measured, expected = self._compare(metrics)
        except MetricNotFoundError as e:
            return self._result(Status.ERROR, None, self.expectation(), str(e))
        except TypeError as e:
            return self._result(Status.ERROR, None, self.expectation(), str(e))
        status = Status.PASS if ok else Status.FAIL
        message = "ok" if ok else f"measured {measured!r}, expected {expected}"
        return self._result(status, measured, expected, message)

    @abstractmethod
    def expectation(self) -> str:
        """Human-readable expected condition."""

    @abstractmethod
    def _compare(self, metrics: Metrics) -> tuple[bool, Any, str]:
        """Returns (passed, measured value, expected condition)."""

    def _result(self, status: Status, measured: Any, expected: str, message: str) -> CheckResult:
        return CheckResult(
            check_id=self.check_id,
            component=self.component,
            severity=self.severity,
            status=status,
            measured=measured,
            expected=expected,
            message=message,
            description=self.description,
        )


class ThresholdCheck(Check):
    """`metric <op> value`, e.g. `sync.max_abs_residual_ms <= 50`."""

    def __init__(
        self, check_id: str, component: str, metric: str, op: str, value: Any, **kwargs: Any
    ) -> None:
        super().__init__(check_id, component, **kwargs)
        if op not in OPERATORS:
            raise ValueError(f"{check_id}: unknown operator '{op}'")
        self.metric = metric
        self.op = op
        self.value = value

    def expectation(self) -> str:
        return f"{self.metric} {self.op} {self.value!r}"

    def _compare(self, metrics: Metrics) -> tuple[bool, Any, str]:
        measured = metrics.get(self.metric)
        if self.op not in ("==", "!="):
            _number(measured, self.metric)
        return OPERATORS[self.op](measured, self.value), measured, self.expectation()


class RangeCheck(Check):
    """`low <= metric <= high`."""

    def __init__(
        self, check_id: str, component: str, metric: str, low: float, high: float, **kwargs: Any
    ) -> None:
        super().__init__(check_id, component, **kwargs)
        if low > high:
            raise ValueError(f"{check_id}: range [{low}, {high}] is empty")
        self.metric = metric
        self.low = low
        self.high = high

    def expectation(self) -> str:
        return f"{self.low} <= {self.metric} <= {self.high}"

    def _compare(self, metrics: Metrics) -> tuple[bool, Any, str]:
        measured = _number(metrics.get(self.metric), self.metric)
        return self.low <= measured <= self.high, measured, self.expectation()


class RelativeCheck(Check):
    """`metric <op> factor * ref`, e.g. deskewed residual < raw residual."""

    def __init__(
        self,
        check_id: str,
        component: str,
        metric: str,
        op: str,
        ref: str,
        factor: float = 1.0,
        **kwargs: Any,
    ) -> None:
        super().__init__(check_id, component, **kwargs)
        if op not in OPERATORS:
            raise ValueError(f"{check_id}: unknown operator '{op}'")
        self.metric = metric
        self.op = op
        self.ref = ref
        self.factor = factor

    def expectation(self) -> str:
        scale = "" if self.factor == 1.0 else f"{self.factor} * "
        return f"{self.metric} {self.op} {scale}{self.ref}"

    def _compare(self, metrics: Metrics) -> tuple[bool, Any, str]:
        measured = _number(metrics.get(self.metric), self.metric)
        bound = self.factor * _number(metrics.get(self.ref), self.ref)
        expected = f"{self.expectation()} (= {bound:.6g})"
        return OPERATORS[self.op](measured, bound), measured, expected
