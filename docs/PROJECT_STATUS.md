# Project status

**Snapshot: 23 December 2026, at commit `e81e58c`.** This records what exists, what has been shown to work, and what to know before building further. For how the system works, see [`PROJECT_OVERVIEW.md`](PROJECT_OVERVIEW.md).

## Summary

- The grid simulation is complete for its current scope and well tested.
- Single-robot navigation, two-robot fleet dispatch, and all five fault scenarios have passed in headless Gazebo on GitHub Actions.
- A failed Nav2 goal is no longer reported to Open-RMF as finished. RMF replans and the robot completes its task.
- The live fault suite is not fully reliable. On slow runners, `blocked-aisle` and `nav2-unavailable` can fail.

## How the project got here

| Date (2026) | Milestone |
| --- | --- |
| 18 Sep | First version: Python A* simulator and React UI |
| 22–23 Oct | Goal must stay safe after arrival; first tests (PR #1) |
| 6 Nov | Shared scenarios, peak-traffic scenario, playback controls, CI |
| 7 Nov | C++ Nav2 planner, A300 simulation, two-robot Open-RMF fleet, manual simulation workflow |
| 8 Nov | Blocked-aisle, stale-status, and stale-transform faults; task-intake gate |
| 10 Nov | Nav2-readiness gate, versioned scenario contract, structured failures, seeded episodes |
| 16 Nov | Generated-world tests against BFS, and planner benchmarks |
| 23 Dec | Failed navigation triggers an RMF replan; live test for it; SLAM startup recovery in the fleet test runner (PR #2) |
| 23 Dec | Blocked-aisle reliability: controller odometry, startup recovery, stuck-command limits, and goals in one-cell map gaps (PR #3) |

## What has been verified

### Local checks and CI

The Python unit tests and C++ planner core were last run on 23 December. The other checks were run on 22 December, and the grid simulation has not changed since. All ran locally on Python 3.13 and Node.js 22.24.

| Check | Result |
| --- | --- |
| Python unit tests | 77 passed |
| C++ planner core | 10 passed |
| TypeScript tests, ESLint, production build | Passed |
| Planner parity fixtures | 6 of 6 |
| Generated worlds against BFS | 128 of 128 in both languages |
| Seeded episode fixtures | 6 of 6 |
| Browser UI in Chromium | Both scenarios load, playback reaches the goal, no console errors |

CI passed on `e81e58c`, including the ROS workspace build, its 31 adapter tests, and RMF asset validation.

### Live Gazebo runs on GitHub Actions

These values come from the logs of the runs on 23 December 2026. Commit `ddc05a1` is `main` before the failed-navigation fix, `3ffc420` adds the fix, and `e81e58c` also adds the SLAM startup recovery in the test runner.

| Simulation | Latest pass | Commit | Measured result |
| --- | --- | --- | --- |
| Single A300 | [51205319174](https://github.com/bhogesararam23/autonomous-warehouse-robots/actions/runs/51205319174) | `3ffc420` | 0.050 m and 0.007 rad final error; no contact |
| Two-A300 fleet | Same run | `3ffc420` | 0.047 m and 0.049 m final errors; both robots held the mutex; 2.42 m minimum scheduled separation; no contact |
| Blocked aisle | [51213552743](https://github.com/bhogesararam23/autonomous-warehouse-robots/actions/runs/51213552743), second attempt | `e81e58c` | Plan deviated 1.44 m; 0.314 m and 0.248 rad final error; no contact |
| Stale status | Same attempt | `e81e58c` | Detected at 15.0 s |
| Stale transform | Same attempt | `e81e58c` | Intake disabled and restored; the other robot finished its task |
| Nav2 unavailable | Same attempt | `e81e58c` | Same behavior as the stale transform |
| Nav2 goal failure | Same attempt | `e81e58c` | Canceled with 0.85 m left; RMF replanned; 0.050 m final error; no contact |

Every run on 23 December:

| Run | Commit | Suite | Result |
| --- | --- | --- | --- |
| [51204728425](https://github.com/bhogesararam23/autonomous-warehouse-robots/actions/runs/51204728425) | `ddc05a1` | both | Passed |
| [51204731466](https://github.com/bhogesararam23/autonomous-warehouse-robots/actions/runs/51204731466) | `ddc05a1` | fault-injection | Passed; first live run of `nav2-unavailable` |
| [51205200007](https://github.com/bhogesararam23/autonomous-warehouse-robots/actions/runs/51205200007) | `ba12e72` | nav2-goal-failure | Failed as intended on the unfixed adapter: RMF ended the task 0.846 m from the goal |
| [51205319174](https://github.com/bhogesararam23/autonomous-warehouse-robots/actions/runs/51205319174) | `3ffc420` | both | Passed |
| [51205323754](https://github.com/bhogesararam23/autonomous-warehouse-robots/actions/runs/51205323754) | `3ffc420` | fault-injection | Four of five passed; `nav2-goal-failure` never started because one SLAM node was not activated |
| [51213557192](https://github.com/bhogesararam23/autonomous-warehouse-robots/actions/runs/51213557192) | `e81e58c` | nav2-goal-failure | Passed |
| [51213552743](https://github.com/bhogesararam23/autonomous-warehouse-robots/actions/runs/51213552743), first attempt | `e81e58c` | fault-injection | Three of five passed; `blocked-aisle` and `nav2-unavailable` failed on a slow runner (items 1 and 2) |
| Same run, second attempt | `e81e58c` | fault-injection | Passed |

**November runs.** There were 18: 6 passed and 12 failed. One early failure was a ROS setup error. The other 11 came while the blocked-aisle test was being developed:

| Cause of failure | Runs | Fix |
| --- | ---: | --- |
| No free route long enough in the SLAM map | 2 | Shorter minimum route, then a warm-up drive |
| Waited for the box to appear in the SLAM map | 1 | Check lidar instead |
| Lidar did not see the box | 2 | Pass the spawn position explicitly |
| Robot did not finish in 180, 420, or 600 s | 5 | Longer timeout, then a wider goal tolerance |
| Test script was not executable | 1 | Run it through `bash` |

In one of the 600 s timeouts (run 42451411738), the stale-status test also failed because the second robot's map never appeared. It passed in every later run.

## Known issues

Ordered by how much they matter for further work.

### Fleet and Nav2

1. **The blocked-aisle test has almost no margin.** Its limits are 0.35 m and 0.35 rad, and Nav2 stops at the same 0.35 m. Across eight passing runs, position error was 0.283–0.350 m. In the failed first attempt of run 51213552743 the robot was within 0.319 m but 0.62 rad off its heading, and it timed out after 600 s. The detour itself works; settling at the goal afterwards does not work reliably.
2. **Slow runners make the transform gate flap.** Some hosted runners are much slower than others. In the first attempt of run 51213552743, robot poses repeatedly stopped advancing for more than 1 second, so the gate closed 30 times, counting both robots, in the `nav2-unavailable` test. Both robots were never available together within the test's 20 s setup limit, so the fault was never injected. The second attempt passed with 53 such dropouts, so a pass there is partly luck. On `main`, a faster runner had none.
3. **Failed navigation retries without limit.** A goal that can never be reached keeps its RMF task open, retrying every 30 s, until an operator cancels it. The live test covers one goal that fails once. Separately, `execute_action` still reports unsupported RMF actions as finished; no such actions are configured today.
4. **The fleet scenario is easy.** Each robot drives 1 m to the nearest goal, and they never need to pass each other. One mutex covers the whole graph, and the recorded run had no RMF negotiation. Conflict resolution and deadlock are untested.
5. **Fixed assumptions.** The adapter requires exactly two robots and always reports 95% battery. Its map name is hard-coded to `L1`.

### Grid simulation

6. **`peak-traffic` gives the same plan as `standard`.** The path and the 1,104 expanded nodes are identical, because the pallet cart never affects the route. The route is also 42 steps with no obstacles at all, so neither scenario shows the robot waiting. The behavior does work: in 800 seeded episodes, 108 included a wait.
7. **Python and TypeScript are not always identical.** Of those 800 episodes (seeds 0–399 in both scenarios), one differed: seed 230 in `standard` expands 106 nodes in Python and 105 in TypeScript. The path is the same. Python breaks ties by time step before insertion order; TypeScript uses only insertion order. A replay trace from one language can therefore be rejected by the other.
8. **There is only one planned robot.** Other traffic is scripted, so the grid side has no multi-robot planning.

### Repository

9. **No license file.** Both ROS packages declare Apache-2.0, but there is no `LICENSE`, and the repository is public.
10. **No root `.gitignore`.** Running the Python tests leaves untracked `__pycache__` directories.
11. **Leftover template files.** `ui/src/App.css`, `ui/src/assets/*`, and `ui/public/icons.svg` are unused, and the browser tab title is still `ui`.

## Suggested next steps

1. Find out why the robot does not settle at the goal after a detour (item 1).
2. Make the live fault suite reliable on slow runners (item 2).
3. Decide when a task whose goal keeps failing should be given up (item 3).
4. Add a scenario where traffic forces a wait or detour (item 6), and align tie-breaking (item 7).
5. Choose the next capability. The main options are harder fleet scenarios, with crossing goals and contested aisles, or multi-robot planning in the grid simulator.

The longer-term plan is in the [roadmap](INDUSTRY_ARCHITECTURE_ROADMAP.md). Its open questions still need answers, especially which warehouse tasks to represent and what fleet size to target.
