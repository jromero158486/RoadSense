"""TOML verification specs: which checks to run on a drive and how strict to be."""

from __future__ import annotations

import tomllib
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

from rsverify.bench import BenchmarkPolicy
from rsverify.checks import Check, RangeCheck, RelativeCheck, Severity, ThresholdCheck


class SpecError(ValueError):
    """The spec file is malformed; the message names the offending check."""


@dataclass(frozen=True)
class Spec:
    name: str
    checks: list[Check]
    benchmarks: BenchmarkPolicy | None = None
    source: Path | None = field(default=None, compare=False)


def _severity(raw: Any, where: str) -> Severity:
    try:
        return Severity(raw)
    except ValueError as e:
        raise SpecError(f"{where}: severity must be 'error' or 'warning', got {raw!r}") from e


def check_from_table(table: dict[str, Any], index: int) -> Check:
    where = f"check #{index + 1}"
    try:
        check_id = str(table["id"])
        where = f"check '{check_id}'"
        common: dict[str, Any] = {
            "severity": _severity(table.get("severity", "error"), where),
            "description": str(table.get("description", "")),
        }
        component = str(table["component"])
        metric = str(table["metric"])
        if "between" in table:
            low, high = table["between"]
            return RangeCheck(check_id, component, metric, float(low), float(high), **common)
        if "ref" in table:
            return RelativeCheck(
                check_id,
                component,
                metric,
                str(table["op"]),
                str(table["ref"]),
                float(table.get("factor", 1.0)),
                **common,
            )
        return ThresholdCheck(
            check_id, component, metric, str(table["op"]), table["value"], **common
        )
    except KeyError as e:
        raise SpecError(f"{where}: missing key {e}") from e
    except (TypeError, ValueError) as e:
        if isinstance(e, SpecError):
            raise
        raise SpecError(f"{where}: {e}") from e


def parse_spec(text: str, source: Path | None = None) -> Spec:
    try:
        doc = tomllib.loads(text)
    except tomllib.TOMLDecodeError as e:
        raise SpecError(f"invalid TOML: {e}") from e
    tables = doc.get("check", [])
    if not isinstance(tables, list) or not tables:
        raise SpecError("spec has no [[check]] entries")
    checks = [check_from_table(t, i) for i, t in enumerate(tables)]
    ids = [c.check_id for c in checks]
    dupes = sorted({i for i in ids if ids.count(i) > 1})
    if dupes:
        raise SpecError(f"duplicate check ids: {', '.join(dupes)}")
    policy = None
    if "benchmarks" in doc:
        b = doc["benchmarks"]
        tolerance = float(b.get("tolerance", 0.25))
        if tolerance < 0.0:
            raise SpecError("benchmarks.tolerance must be >= 0")
        policy = BenchmarkPolicy(
            tolerance=tolerance,
            severity=_severity(b.get("severity", "warning"), "benchmarks"),
            include=tuple(str(p) for p in b.get("include", [])),
        )
    return Spec(str(doc.get("name", source.stem if source else "spec")), checks, policy, source)


def load_spec(path: Path) -> Spec:
    return parse_spec(path.read_text(encoding="utf-8"), path)
