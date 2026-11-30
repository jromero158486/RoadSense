"""Run report: JSON (machine), JUnit XML (CI / rs-triage) and a standalone HTML page."""

from __future__ import annotations

import html
import json
import xml.etree.ElementTree as ET
from dataclasses import asdict, dataclass, field
from datetime import UTC, datetime
from pathlib import Path
from typing import Any

from rsverify.bench import BenchmarkDelta
from rsverify.checks import CheckResult, Status


@dataclass
class Report:
    drive: str
    spec: str
    results: list[CheckResult]
    benchmarks: list[BenchmarkDelta] = field(default_factory=list)
    created: str = field(default_factory=lambda: datetime.now(UTC).isoformat(timespec="seconds"))

    def count(self, status: Status) -> int:
        return sum(1 for r in self.results if r.status is status)

    @property
    def blocking(self) -> list[CheckResult]:
        return [r for r in self.results if r.blocking]

    @property
    def passed(self) -> bool:
        return not self.blocking

    def summary(self) -> str:
        warn = sum(1 for r in self.results if r.status is not Status.PASS and not r.blocking)
        verdict = "PASSED" if self.passed else "FAILED"
        return (
            f"rsverify {verdict}: {self.drive} / {self.spec}: {self.count(Status.PASS)} passed, "
            f"{len(self.blocking)} blocking, {warn} warnings ({len(self.results)} checks)"
        )

    def to_dict(self) -> dict[str, Any]:
        return {
            "format": "rsverify-report/1",
            "drive": self.drive,
            "spec": self.spec,
            "created": self.created,
            "passed": self.passed,
            "results": [
                {**asdict(r), "severity": str(r.severity), "status": str(r.status)}
                for r in self.results
            ],
            "benchmarks": [{**asdict(b), "change": b.change} for b in self.benchmarks],
        }

    # One testcase per check; classname identifies the owning component.
    def to_junit(self) -> str:
        failures = sum(1 for r in self.results if r.status is Status.FAIL)
        errors = self.count(Status.ERROR)
        suites = ET.Element("testsuites")
        suite = ET.SubElement(
            suites,
            "testsuite",
            name=f"rsverify.{self.spec}",
            tests=str(len(self.results)),
            failures=str(failures),
            errors=str(errors),
            timestamp=self.created,
        )
        ET.SubElement(
            ET.SubElement(suite, "properties"), "property", name="drive", value=self.drive
        )
        for r in self.results:
            case = ET.SubElement(
                suite, "testcase", classname=r.component, name=r.check_id, time="0"
            )
            if r.status is Status.PASS:
                continue
            tag = "failure" if r.status is Status.FAIL else "error"
            node = ET.SubElement(case, tag, type=str(r.severity), message=r.message)
            node.text = f"expected: {r.expected}\nmeasured: {r.measured!r}\n{r.description}"
        ET.indent(suites)
        return '<?xml version="1.0" encoding="UTF-8"?>\n' + ET.tostring(suites, "unicode") + "\n"

    def to_html(self) -> str:
        e = html.escape
        rows = []
        for r in sorted(self.results, key=lambda r: (r.status is Status.PASS, r.component)):
            cls = "pass" if r.status is Status.PASS else ("block" if r.blocking else "warn")
            rows.append(
                f'<tr class="{cls}"><td><span class="dot"></span></td>'
                f'<td><code>{e(r.check_id)}</code><div class="desc">{e(r.description)}</div></td>'
                f'<td>{e(r.component)}</td><td class="num">{e(_fmt(r.measured))}</td>'
                f"<td><code>{e(r.expected)}</code></td></tr>"
            )
        bench_rows = []
        for b in self.benchmarks:
            change = b.change
            width = 0 if change is None else min(abs(change) * 200, 100)
            side = "slower" if (change or 0) > 0 else "faster"
            bench_rows.append(
                f'<tr><td><code>{e(b.name)}</code></td><td class="num">{b.baseline_ms:.3f}</td>'
                f'<td class="num">{_fmt(b.current_ms)}</td>'
                f'<td class="num">{"—" if change is None else f"{change:+.0%}"}</td>'
                f'<td><div class="bar {side}" style="width:{width:.0f}%"></div></td></tr>'
            )
        bench = ""
        if bench_rows:
            bench = (
                "<h2>Benchmarks (CPU ms)</h2><table><tr><th>benchmark</th><th>baseline</th>"
                "<th>current</th><th>change</th><th></th></tr>" + "".join(bench_rows) + "</table>"
            )
        verdict = "passed" if self.passed else "failed"
        return _PAGE.format(
            title=e(f"rsverify · {self.drive}"),
            verdict=verdict,
            summary=e(self.summary()),
            drive=e(self.drive),
            spec=e(self.spec),
            created=e(self.created),
            rows="".join(rows),
            bench=bench,
        )

    def write(self, out_dir: Path) -> dict[str, Path]:
        out_dir.mkdir(parents=True, exist_ok=True)
        paths = {
            "json": out_dir / "rsverify.json",
            "junit": out_dir / "rsverify.junit.xml",
            "html": out_dir / "rsverify.html",
        }
        paths["json"].write_text(json.dumps(self.to_dict(), indent=2) + "\n", encoding="utf-8")
        paths["junit"].write_text(self.to_junit(), encoding="utf-8")
        paths["html"].write_text(self.to_html(), encoding="utf-8")
        return paths


def _fmt(v: Any) -> str:
    if v is None:
        return "—"
    if isinstance(v, float):
        return f"{v:.4g}"
    return str(v)


_PAGE = """<!doctype html>
<html lang="en"><head><meta charset="utf-8"><title>{title}</title>
<style>
body {{ background:#F3EEE3; color:#1F1D1A; font:15px/1.45 "DejaVu Sans",system-ui,sans-serif;
       margin:0 auto; max-width:1100px; padding:32px 24px; }}
h1 {{ font-family:"DejaVu Serif",Georgia,serif; font-size:34px; margin:0 0 4px; }}
h2 {{ font-family:"DejaVu Serif",Georgia,serif; margin-top:36px; }}
.meta, .desc {{ color:#8A847A; font-family:"DejaVu Sans Mono",monospace; font-size:12px; }}
.verdict {{ display:inline-block; padding:6px 14px; border-radius:8px; color:#fff;
           font-weight:bold; margin:14px 0; }}
.verdict.passed {{ background:#76B041; }} .verdict.failed {{ background:#E4572E; }}
table {{ border-collapse:collapse; width:100%; }}
th {{ text-align:left; font-family:"DejaVu Sans Mono",monospace; font-size:12px;
      color:#8A847A; border-bottom:2px solid #1F1D1A; padding:6px 8px; }}
td {{ border-bottom:1px solid #DDD4C4; padding:7px 8px; vertical-align:top; }}
td.num {{ text-align:right; font-family:"DejaVu Sans Mono",monospace; }}
.dot {{ display:inline-block; width:12px; height:12px; border-radius:6px; }}
tr.pass .dot {{ background:#76B041; }} tr.warn .dot {{ background:#F4A259; }}
tr.block .dot {{ background:#E4572E; }} tr.block td {{ background:#F8E1D8; }}
.bar {{ height:10px; border-radius:5px; }} .bar.slower {{ background:#E4572E; }}
.bar.faster {{ background:#2E86AB; }}
</style></head><body>
<h1>rsverify</h1>
<div class="meta">drive {drive} · spec {spec} · {created}</div>
<div class="verdict {verdict}">{summary}</div>
<table><tr><th></th><th>check</th><th>component</th><th>measured</th><th>expected</th></tr>
{rows}</table>
{bench}
</body></html>
"""
