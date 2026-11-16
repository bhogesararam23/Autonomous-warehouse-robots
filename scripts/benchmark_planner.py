#!/usr/bin/env python3
"""Measure deterministic Python planner latency for shared benchmark fixtures."""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import sys
import time
from typing import Any

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from warehouse_astar_sim import (
    GOAL,
    GRID_HEIGHT,
    GRID_WIDTH,
    MAX_PLANNING_TIME,
    START,
    MovingObstacle,
    PlannerFailure,
    PlannerSuccess,
    build_obstacles,
    get_scenario,
    plan_warehouse,
)

DEFAULT_FIXTURES = ROOT / "tests" / "planner_benchmark_cases.json"


def _point(raw: dict[str, int]) -> tuple[int, int]:
    return raw["x"], raw["y"]


def _resolve_case(raw: dict[str, Any]) -> dict[str, Any]:
    kind = raw.get("kind")
    if kind == "catalogScenario":
        scenario = get_scenario(raw["scenarioId"])
        return {
            "id": raw["id"],
            "gridWidth": GRID_WIDTH,
            "gridHeight": GRID_HEIGHT,
            "maxPlanningTime": MAX_PLANNING_TIME,
            "start": START,
            "goal": GOAL,
            "obstacles": build_obstacles(),
            "movingObstacles": scenario.moving_obstacles,
        }
    if kind != "customGrid":
        raise ValueError(f"Unsupported benchmark case kind: {kind!r}")

    grid_width = raw["gridWidth"]
    grid_height = raw["gridHeight"]
    obstacles = {
        (wall["x"], y)
        for wall in raw["staticWalls"]
        for y in range(grid_height)
        if y != wall["openingY"]
    }
    movers = [
        MovingObstacle(
            name=mover["name"],
            route=tuple(_point(point) for point in mover["route"]),
        )
        for mover in raw.get("movingObstacles", [])
    ]
    return {
        "id": raw["id"],
        "gridWidth": grid_width,
        "gridHeight": grid_height,
        "maxPlanningTime": raw["maxPlanningTime"],
        "start": _point(raw["start"]),
        "goal": _point(raw["goal"]),
        "obstacles": obstacles,
        "movingObstacles": movers,
    }


def _plan(case: dict[str, Any]) -> PlannerSuccess:
    outcome = plan_warehouse(
        case["start"],
        case["goal"],
        case["obstacles"],
        case["movingObstacles"],
        grid_width=case["gridWidth"],
        grid_height=case["gridHeight"],
        max_planning_time=case["maxPlanningTime"],
    )
    if isinstance(outcome, PlannerFailure):
        raise RuntimeError(f"Benchmark case {case['id']} failed: {outcome.code}: {outcome.message}")
    return outcome


def _percentile_nearest_rank(samples: list[float], percentile: float) -> float:
    ordered = sorted(samples)
    index = max(0, math.ceil(percentile * len(ordered)) - 1)
    return ordered[index]


def run_benchmarks(fixtures_path: Path, warmups: int, iterations: int) -> dict[str, Any]:
    fixtures = json.loads(fixtures_path.read_text(encoding="utf-8"))
    if fixtures.get("benchmarkVersion") != 1:
        raise ValueError("Unsupported planner benchmark manifest version")

    cases = []
    for raw_case in fixtures["cases"]:
        case = _resolve_case(raw_case)
        expected = _plan(case)
        expected_result = (len(expected.path) - 1, expected.expanded_nodes)

        for _ in range(warmups):
            observed = _plan(case)
            if (len(observed.path) - 1, observed.expanded_nodes) != expected_result:
                raise RuntimeError(f"Benchmark case {case['id']} is not deterministic")

        samples_ms = []
        for _ in range(iterations):
            started = time.perf_counter_ns()
            observed = _plan(case)
            elapsed_ms = (time.perf_counter_ns() - started) / 1_000_000
            if (len(observed.path) - 1, observed.expanded_nodes) != expected_result:
                raise RuntimeError(f"Benchmark case {case['id']} is not deterministic")
            samples_ms.append(elapsed_ms)

        cases.append(
            {
                "id": case["id"],
                "grid": {"width": case["gridWidth"], "height": case["gridHeight"]},
                "p50Ms": _percentile_nearest_rank(samples_ms, 0.50),
                "p95Ms": _percentile_nearest_rank(samples_ms, 0.95),
                "pathLength": expected_result[0],
                "expandedNodes": expected_result[1],
            }
        )

    return {
        "benchmarkVersion": 1,
        "implementation": "python",
        "warmups": warmups,
        "iterations": iterations,
        "cases": cases,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--fixtures", type=Path, default=DEFAULT_FIXTURES)
    parser.add_argument("--warmups", type=int, default=5)
    parser.add_argument("--iterations", type=int, default=30)
    args = parser.parse_args()
    if args.warmups < 0 or args.iterations < 1:
        parser.error("--warmups must be non-negative and --iterations must be positive")

    result = run_benchmarks(args.fixtures, args.warmups, args.iterations)
    print(json.dumps(result, sort_keys=True))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
