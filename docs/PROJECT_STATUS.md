# Project status

**Snapshot: 22 December 2026, at commit `ddc05a1`.** This records what exists, what has been shown to work, and what to know before building further. For how the system works, see [`PROJECT_OVERVIEW.md`](PROJECT_OVERVIEW.md).

## Summary

- The grid simulation is complete for its current scope and well tested.
- Single-robot navigation, two-robot fleet dispatch, and three of the four fault scenarios have passed in headless Gazebo on GitHub Actions.
- The fourth fault, `nav2-unavailable`, has never been run live.
- The normal single-robot and fleet simulations have one GitHub Actions pass, from 7 November. The [fleet guide](OPEN_RMF_A300_FLEET.md) also records three earlier local passes. The fleet adapter has changed since.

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

## What has been verified

### Checked for this snapshot

Run locally on Python 3.13 and Node.js 22.24. ROS 2 and Gazebo were not available, so nothing in the ROS half was re-run.

| Check | Result |
| --- | --- |
| Python unit tests | 60 passed |
| C++ planner core | 8 passed |
| TypeScript tests, ESLint, production build | Passed |
| Planner parity fixtures | 6 of 6 |
| Generated worlds against BFS | 128 of 128 in both languages |
| Seeded episode fixtures | 6 of 6 |
| Browser UI in Chromium | Both scenarios load, playback reaches the goal, no console errors |

CI passed on `ddc05a1`, including the ROS workspace build, its 16 adapter tests, and RMF asset validation.

### Live Gazebo runs on GitHub Actions

These values come from the workflow logs. The downloadable artifacts have expired.

| Simulation | Last pass | Commit | Measured result |
| --- | --- | --- | --- |
| Single A300 | 7 Nov, [run 42404668574](https://github.com/bhogesararam23/autonomous-warehouse-robots/actions/runs/42404668574) | `710e760` | 0.050 m and 0.004 rad from a goal 1.3 m away; no contact |
| Two-A300 fleet | 7 Nov, same run | `710e760` | 0.048 m and 0.050 m final errors; both robots held the mutex; 2.38 m minimum scheduled separation; no contact |
| Blocked aisle | 8 Nov, [run 42462928121](https://github.com/bhogesararam23/autonomous-warehouse-robots/actions/runs/42462928121) | `2e0922e` | Plan deviated 1.47 m; 0.321 m final error; no contact |
| Stale status | 8 Nov, same run | `2e0922e` | Detected at 15.0 s |
| Stale transform | 8 Nov, same run | `2e0922e` | Intake disabled and restored; the other robot finished its task |
| Nav2 unavailable | **Never run** | — | Added in `fa99b3a` on 10 Nov, after the last live run |

There were 18 live runs: 6 passed and 12 failed. One early failure was a ROS setup error. The other 11 came while the blocked-aisle test was being developed:

| Cause of failure | Runs | Fix |
| --- | ---: | --- |
| No free route long enough in the SLAM map | 2 | Shorter minimum route, then a warm-up drive |
| Waited for the box to appear in the SLAM map | 1 | Check lidar instead |
| Lidar did not see the box | 2 | Pass the spawn position explicitly |
| Robot did not finish in 180, 420, or 600 s | 5 | Longer timeout, then a wider goal tolerance |
| Test script was not executable | 1 | Run it through `bash` |

In one of the 600 s timeouts (run 42451411738), the stale-status test also failed because the second robot's map never appeared. It passed in every later run.

## Known issues

Ordered by how much they matter for further work. None has been fixed as part of this documentation.

### Fleet and Nav2

1. **A failed navigation is reported to RMF as finished.** When Nav2 rejects, aborts, or errors on a goal, `fleet_adapter.py` logs the error and then calls `execution.finished()`, the same call it makes on success. RMF can therefore move on as if the robot had arrived. The fleet test would catch this through its final-pose check, but a real task flow would not.
2. **The blocked-aisle test passes with almost no margin.** Its limits are 0.35 m and 0.35 rad. Across the five passing runs, position error was 0.321–0.350 m (two runs at 0.3499 m), and one heading error was 0.3496 rad. Nav2 stops at the same 0.35 m the test allows. With tighter tolerances the robot got close but timed out. The detour itself works; settling at the goal afterwards does not work reliably.
3. **Live coverage is behind the code.** The transform and Nav2-readiness gates were added after the last recorded normal fleet pass. The stale-transform run covers the first of these, but nothing live covers the second.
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

1. Run the `both` and `fault-injection` live suites on the current commit. This closes the gap in item 3 before anything else changes.
2. Fix how failed navigation is reported to RMF (item 1).
3. Find out why the robot does not settle at the goal after a detour (item 2).
4. Add a scenario where traffic forces a wait or detour (item 6), and align tie-breaking (item 7).
5. Choose the next capability. The main options are harder fleet scenarios, with crossing goals and contested aisles, or multi-robot planning in the grid simulator.

The longer-term plan is in the [roadmap](INDUSTRY_ARCHITECTURE_ROADMAP.md). Its open questions still need answers, especially which warehouse tasks to represent and what fleet size to target.
