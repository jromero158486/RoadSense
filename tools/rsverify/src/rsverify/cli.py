"""Command line: `rsverify run | check | baseline`."""

from __future__ import annotations

import argparse
import sys
from collections.abc import Sequence
from pathlib import Path

from rsverify.bench import (
    BenchmarkDelta,
    compare_benchmarks,
    load_baseline,
    load_google_benchmark,
    write_baseline,
)
from rsverify.metrics import Metrics, RoadsenseError, run_roadsense
from rsverify.report import Report
from rsverify.spec import Spec, SpecError, load_spec


def evaluate(
    metrics: Metrics, spec: Spec, bench_json: Path | None = None, baseline: Path | None = None
) -> Report:
    results = [c.evaluate(metrics) for c in spec.checks]
    deltas: list[BenchmarkDelta] = []
    if bench_json is not None and baseline is not None and spec.benchmarks is not None:
        deltas, bench_results = compare_benchmarks(
            load_google_benchmark(bench_json), load_baseline(baseline), spec.benchmarks
        )
        results.extend(bench_results)
    return Report(drive=metrics.drive, spec=spec.name, results=results, benchmarks=deltas)


def _add_common(p: argparse.ArgumentParser) -> None:
    p.add_argument("--spec", type=Path, required=True, help="TOML verification spec")
    p.add_argument("--out", type=Path, required=True, help="report directory")
    p.add_argument("--bench-json", type=Path, help="Google Benchmark JSON of this build")
    p.add_argument("--bench-baseline", type=Path, help="rsverify benchmark baseline")


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(prog="rsverify", description=__doc__)
    sub = parser.add_subparsers(dest="command", required=True)
    run = sub.add_parser("run", help="run `roadsense metrics` on a drive, then check it")
    run.add_argument("--roadsense", type=Path, required=True, help="path to the roadsense CLI")
    run.add_argument("--drive", type=Path, required=True, help="*_extract drive folder")
    run.add_argument("--stride", type=int, default=10)
    _add_common(run)
    check = sub.add_parser("check", help="check an existing metrics JSON")
    check.add_argument("--metrics", type=Path, required=True)
    _add_common(check)
    base = sub.add_parser("baseline", help="store a Google Benchmark run as the new baseline")
    base.add_argument("--bench-json", type=Path, required=True)
    base.add_argument("--out", type=Path, required=True)
    base.add_argument("--note", default="")
    return parser


def main(argv: Sequence[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    try:
        if args.command == "baseline":
            write_baseline(load_google_benchmark(args.bench_json), args.out, args.note)
            print(f"wrote {args.out}")
            return 0
        spec = load_spec(args.spec)
        if args.command == "run":
            args.out.mkdir(parents=True, exist_ok=True)
            metrics = run_roadsense(
                args.roadsense, args.drive, args.out / "metrics.json", stride=args.stride
            )
        else:
            metrics = Metrics.load(args.metrics)
        report = evaluate(metrics, spec, args.bench_json, args.bench_baseline)
    except (SpecError, RoadsenseError, ValueError, OSError) as e:
        print(f"rsverify: error: {e}", file=sys.stderr)
        return 2
    paths = report.write(args.out)
    print(report.summary())
    for r in report.results:
        if r.status.value != "pass":
            tag = "BLOCK" if r.blocking else "warn "
            print(f"  {tag} {r.check_id} [{r.component}]: {r.message}")
    print(f"report: {paths['html']}")
    return 0 if report.passed else 1
