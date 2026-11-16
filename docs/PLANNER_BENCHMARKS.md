# Planner benchmark baselines

These repeatable measurements track the Python and TypeScript grid planners on the same two fixtures. They are performance observations for software simulation only—not Nav2, Gazebo, Open-RMF, robot hardware, or safety-performance measurements.

## Recorded baseline

Measured on **2026-11-16**, with 10 warm-up calls and 100 timed calls per fixture. Each sample times one planner call after fixture loading and obstacle construction. Percentiles use the nearest-rank method. The benchmark runners also verify that every call returns the same path length and expanded-node count.

| Fixture | Grid | Python p50 / p95 | TypeScript p50 / p95 | Path length | Expanded nodes |
| --- | ---: | ---: | ---: | ---: | ---: |
| `standard` | 24 × 14 | 8.552 / 12.084 ms | 2.932 / 4.870 ms | 42 | 1,104 |
| `large-64x40` | 64 × 40 | 11.483 / 15.916 ms | 5.140 / 9.543 ms | 102 | 1,555 |

The standard fixture uses the checked-in warehouse map and moving obstacles. The larger fixture uses three full-height static aisle barriers with alternating single-cell openings. Both are defined once in [`planner_benchmark_cases.json`](../tests/planner_benchmark_cases.json) and resolved against the same scenario catalog by each runner.

The baseline was recorded in the project sandbox on Ubuntu 24.04.4 LTS with Linux kernel 6.18.38+, an Intel Xeon processor reported at 2.50 GHz (8 visible CPUs), Python 3.12.3, and Node.js 24.22.1. Shared-container load and runtime versions affect latency; compare future measurements on a similarly provisioned, otherwise idle host. These values are a baseline, not an agreed latency budget.

## Re-run the measurements

From the repository root:

```bash
python3 scripts/benchmark_planner.py --warmups 10 --iterations 100
```

From `ui/`:

```bash
npm run benchmark -- --warmups 10 --iterations 100
```

The cross-language smoke check runs both implementations on the same inputs, confirms matching grid and path-length results, and validates timing output without imposing a speed threshold:

```bash
python3 scripts/test_planner_benchmarks.py
```

CI also runs the benchmark smoke check. Timing values are deliberately non-gating until the project owner chooses a latency budget based on an agreed target environment. A successful benchmark establishes only repeatable timing and route-level results for these discrete planning fixtures; it does not validate physical robot geometry, motion, localization, braking, Nav2 performance, fleet coordination, or safe operation around people. The whole project remains simulation-only and non-safety-rated.
