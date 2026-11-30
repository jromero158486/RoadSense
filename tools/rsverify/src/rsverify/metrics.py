"""Loading `roadsense metrics` documents and addressing values inside them."""

from __future__ import annotations

import json
import re
import subprocess
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

_TOKEN = re.compile(
    r"^(?P<key>[A-Za-z_][A-Za-z0-9_]*)(?:\[(?P<sel_key>\w+)=(?P<sel_val>[^\]]+)\])?$"
)


class MetricNotFoundError(KeyError):
    """A metric path does not exist in the document (or points into an error entry)."""

    def __init__(self, path: str, reason: str) -> None:
        super().__init__(path)
        self.path = path
        self.reason = reason

    def __str__(self) -> str:
        return f"{self.path}: {self.reason}"


class RoadsenseError(RuntimeError):
    """The C++ CLI failed or produced no metrics."""


def _select(items: list[Any], key: str, value: str, path: str) -> Any:
    for item in items:
        if isinstance(item, dict) and str(item.get(key)) == value:
            return item
    raise MetricNotFoundError(path, f"no element with {key}={value}")


@dataclass(frozen=True)
class Metrics:
    """A parsed metrics document.

    Paths are dotted keys; list elements are addressed by index (`cameras.0`) or by a field
    value (`cameras[cam=2].mae`, `streams[name=oxts].max_abs_residual_ms`).
    """

    data: dict[str, Any]
    source: Path | None = field(default=None, compare=False)

    @classmethod
    def from_text(cls, text: str, source: Path | None = None) -> Metrics:
        data = json.loads(text)
        if not isinstance(data, dict) or data.get("schema") != 1:
            raise ValueError("not a roadsense metrics document (schema 1)")
        return cls(data, source)

    @classmethod
    def load(cls, path: Path) -> Metrics:
        return cls.from_text(path.read_text(encoding="utf-8"), path)

    @property
    def drive(self) -> str:
        return str(self.data.get("drive", "unknown"))

    def get(self, path: str) -> Any:
        node: Any = self.data
        for token in path.split("."):
            if isinstance(node, dict) and "error" in node and len(node) <= 3:
                raise MetricNotFoundError(path, f"stage failed: {node['error']}")
            m = _TOKEN.match(token)
            if isinstance(node, list) and token.isdigit():
                index = int(token)
                if index >= len(node):
                    raise MetricNotFoundError(path, f"index {index} out of range")
                node = node[index]
                continue
            if m is None or not isinstance(node, dict):
                raise MetricNotFoundError(path, f"cannot resolve '{token}'")
            if m["key"] not in node:
                raise MetricNotFoundError(path, f"missing key '{m['key']}'")
            node = node[m["key"]]
            if m["sel_key"] is not None:
                if not isinstance(node, list):
                    raise MetricNotFoundError(path, f"'{m['key']}' is not a list")
                node = _select(node, m["sel_key"], m["sel_val"], path)
        if node is None:
            raise MetricNotFoundError(path, "value is null (stage not run)")
        return node


def run_roadsense(
    binary: Path, drive: Path, out: Path, *, stride: int = 10, timeout_s: float = 900.0
) -> Metrics:
    """Runs `roadsense metrics` and loads its output."""
    cmd = [str(binary), "metrics", str(drive), "--out", str(out), "--stride", str(stride)]
    try:
        proc = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout_s, check=False)
    except FileNotFoundError as e:
        raise RoadsenseError(f"roadsense binary not found: {binary}") from e
    except subprocess.TimeoutExpired as e:
        raise RoadsenseError(f"roadsense metrics timed out after {timeout_s:.0f} s") from e
    if proc.returncode != 0 or not out.exists():
        raise RoadsenseError(
            f"roadsense metrics exited with {proc.returncode}: {proc.stderr.strip()[-2000:]}"
        )
    return Metrics.load(out)
