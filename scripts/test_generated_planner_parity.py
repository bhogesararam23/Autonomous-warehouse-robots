#!/usr/bin/env python3
"""Check both planners against deterministic generated worlds and a BFS oracle."""

from __future__ import annotations

import json
from pathlib import Path
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from test_planner_properties import (  # noqa: E402
    _generated_world,
    _reference_shortest_length,
)


SEED_START = 20261116
WORLD_COUNT = 128


def build_cases() -> list[dict[str, object]]:
    cases = []
    for case_index in range(WORLD_COUNT):
        seed = SEED_START + case_index
        width, height, start, goal, obstacles, movers, horizon = _generated_world(seed)
        expected_length = _reference_shortest_length(
            start,
            goal,
            obstacles,
            movers,
            width,
            height,
            horizon,
        )
        expected = (
            {"status": "failure", "code": "no-safe-path"}
            if expected_length is None
            else {"status": "success", "pathLength": expected_length}
        )
        cases.append(
            {
                "id": f"generated-seed-{seed}",
                "gridWidth": width,
                "gridHeight": height,
                "maxPlanningTime": horizon,
                "start": {"x": start[0], "y": start[1]},
                "goal": {"x": goal[0], "y": goal[1]},
                "staticObstacles": [
                    {"x": x, "y": y} for x, y in sorted(obstacles, key=lambda point: (point[1], point[0]))
                ],
                "movingObstacles": [
                    {
                        "name": mover.name,
                        "route": [
                            {"x": point[0], "y": point[1]}
                            for point in mover.route
                        ],
                    }
                    for mover in movers
                ],
                "expected": expected,
            }
        )
    return cases


def main() -> int:
    cases = build_cases()
    with tempfile.TemporaryDirectory(prefix="generated-planner-cases-") as directory:
        fixtures_path = Path(directory) / "generated-cases.json"
        fixtures_path.write_text(
            json.dumps({"cases": cases}, sort_keys=True), encoding="utf-8"
        )
        command = [
            sys.executable,
            str(ROOT / "scripts" / "test_planner_parity.py"),
            "--fixtures",
            str(fixtures_path),
        ]
        try:
            subprocess.run(
                command,
                cwd=ROOT,
                check=True,
                capture_output=True,
                text=True,
                timeout=120,
            )
        except subprocess.CalledProcessError as error:
            raise RuntimeError(
                "Generated cross-language planner checks failed.\n"
                f"stdout:\n{error.stdout}\nstderr:\n{error.stderr}"
            ) from error

    print(
        f"PASS: {WORLD_COUNT} fixed-seed generated worlds matched the independent "
        "BFS outcomes and safe-path checks in both planners"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
