#!/usr/bin/env python3
"""Smoke-test the shared Python and TypeScript planner benchmark fixtures."""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import subprocess
import sys
from typing import Any

ROOT = Path(__file__).resolve().parents[1]
PYTHON_BENCHMARK = ROOT / "scripts" / "benchmark_planner.py"
TYPESCRIPT_RUNNER = ROOT / "ui" / "node_modules" / ".bin" / "tsx"


def _run(command: list[str], cwd: Path) -> dict[str, Any]:
    completed = subprocess.run(
        command,
        cwd=cwd,
        check=True,
        capture_output=True,
        text=True,
        timeout=120,
    )
    try:
        return json.loads(completed.stdout)
    except json.JSONDecodeError as error:
        raise RuntimeError(
            f"Benchmark runner did not emit JSON: {completed.stdout!r}"
        ) from error


def _validate_result(
    result: dict[str, Any], implementation: str, warmups: int, iterations: int
) -> dict[str, dict[str, Any]]:
    if result.get("benchmarkVersion") != 1:
        raise AssertionError(f"{implementation} emitted an unsupported benchmark version")
    if result.get("implementation") != implementation:
        raise AssertionError(f"Expected {implementation} benchmark output")
    if result.get("warmups") != warmups or result.get("iterations") != iterations:
        raise AssertionError(f"{implementation} did not honor the requested sample counts")

    cases = result.get("cases")
    if not isinstance(cases, list) or not cases:
        raise AssertionError(f"{implementation} emitted no benchmark cases")
    indexed = {}
    for case in cases:
        case_id = case.get("id")
        if not isinstance(case_id, str) or case_id in indexed:
            raise AssertionError(f"{implementation} emitted an invalid or duplicate case id")
        if case.get("pathLength", 0) <= 0 or case.get("expandedNodes", 0) <= 0:
            raise AssertionError(f"{implementation} case {case_id} did not plan a route")
        p50_ms = case.get("p50Ms")
        p95_ms = case.get("p95Ms")
        if (
            not isinstance(p50_ms, (int, float))
            or not isinstance(p95_ms, (int, float))
            or not math.isfinite(p50_ms)
            or not math.isfinite(p95_ms)
            or p50_ms <= 0
            or p95_ms < p50_ms
        ):
            raise AssertionError(f"{implementation} case {case_id} emitted invalid timings")
        grid = case.get("grid")
        if not isinstance(grid, dict) or grid.get("width", 0) <= 0 or grid.get("height", 0) <= 0:
            raise AssertionError(f"{implementation} case {case_id} emitted invalid grid dimensions")
        indexed[case_id] = case
    return indexed


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--warmups", type=int, default=1)
    parser.add_argument("--iterations", type=int, default=3)
    args = parser.parse_args()
    if args.warmups < 0 or args.iterations < 1:
        parser.error("--warmups must be non-negative and --iterations must be positive")

    options = ["--warmups", str(args.warmups), "--iterations", str(args.iterations)]
    python_result = _run([sys.executable, str(PYTHON_BENCHMARK), *options], ROOT)
    if not TYPESCRIPT_RUNNER.is_file():
        raise RuntimeError("TypeScript benchmark dependencies are missing; run npm ci in ui/")
    typescript_result = _run(
        [str(TYPESCRIPT_RUNNER), "run_planner_benchmark.ts", *options],
        ROOT / "ui",
    )

    python_cases = _validate_result(python_result, "python", args.warmups, args.iterations)
    typescript_cases = _validate_result(
        typescript_result, "typescript", args.warmups, args.iterations
    )
    if python_cases.keys() != typescript_cases.keys():
        raise AssertionError("Python and TypeScript benchmark case lists differ")

    for case_id, python_case in python_cases.items():
        typescript_case = typescript_cases[case_id]
        for field in ("grid", "pathLength"):
            if python_case[field] != typescript_case[field]:
                raise AssertionError(
                    f"Benchmark case {case_id} differs across planners for {field}"
                )

    summaries = "; ".join(
        f"{case_id}: path={python_cases[case_id]['pathLength']}, "
        f"Python p50/p95={python_cases[case_id]['p50Ms']:.3f}/"
        f"{python_cases[case_id]['p95Ms']:.3f} ms, "
        f"TypeScript p50/p95={typescript_cases[case_id]['p50Ms']:.3f}/"
        f"{typescript_cases[case_id]['p95Ms']:.3f} ms"
        for case_id in python_cases
    )
    print(f"Benchmark smoke passed; timings are informational only. {summaries}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
