# Project status

**Snapshot: 25 December 2026, at commit `bd5fdfa`.** This records what exists, what has been shown to work, and what to know before building further. For how the system works, see [`PROJECT_OVERVIEW.md`](PROJECT_OVERVIEW.md).

## Summary

- The grid simulation is complete for its current scope and well tested.
- Single-robot navigation, two-robot fleet dispatch, and all five fault scenarios have passed in headless Gazebo on GitHub Actions.
- A failed Nav2 goal is no longer reported to Open-RMF as finished. RMF replans and the robot completes its task.
- The live fault suite passed three times out of three on the current code. A very slow runner can still run out of time (item 1).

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
| 23 Dec | Blocked-aisle reliability: controller odometry, startup recovery, stuck-command limits, goals in one-cell map gaps, and false pose dropouts (PR #3) |
| 23–24 Dec | Slow hosts no longer take healthy robots out of service; the live test runners finish a stuck Nav2 startup (PR #4) |

## What has been verified

### Local checks and CI

The Python unit tests were last run on 24 December, and the C++ planner core on 23 December. The other checks were run on 22 December, and the grid simulation has not changed since. All ran locally on Python 3.13 and Node.js 22.24.

| Check | Result |
| --- | --- |
| Python unit tests | 84 passed |
| C++ planner core | 10 passed |
| TypeScript tests, ESLint, production build | Passed |
| Planner parity fixtures | 6 of 6 |
| Generated worlds against BFS | 128 of 128 in both languages |
| Seeded episode fixtures | 6 of 6 |
| Browser UI in Chromium | Both scenarios load, playback reaches the goal, no console errors |

CI passed on `bd5fdfa`, including the ROS workspace build, its 35 adapter tests, and RMF asset validation.

### Live Gazebo runs on GitHub Actions

These values come from the logs of the runs on 24 December 2026, all on commit `bd5fdfa`.

| Simulation | Run | Measured result |
| --- | --- | --- |
| Single A300 | [51680242948](https://github.com/bhogesararam23/autonomous-warehouse-robots/actions/runs/51680242948) | 0.049 m and 0.006 rad final error; no contact |
| Two-A300 fleet | Same run | 0.049 m final error for both robots; no contact |
| Blocked aisle | [51680240432](https://github.com/bhogesararam23/autonomous-warehouse-robots/actions/runs/51680240432), [51680238021](https://github.com/bhogesararam23/autonomous-warehouse-robots/actions/runs/51680238021), [51680235803](https://github.com/bhogesararam23/autonomous-warehouse-robots/actions/runs/51680235803) | Plan deviated 1.47–1.56 m; 0.103–0.120 m and 0.245–0.249 rad final error; no contact |
| Stale status | Same three runs | Detected at 15.0 s |
| Stale transform | Same three runs | Intake disabled and restored; the other robot finished its task |
| Nav2 unavailable | Same three runs | Same behavior as the stale transform |
| Nav2 goal failure | Same three runs | RMF replanned; 0.050 m final error; no contact |

Every run from 23 to 24 December. Runs from `ceaa053` to `1f31bc6` belong to PR #3, and `b7228ba` and `bd5fdfa` to PR #4:

| Run | Commit | Suite | Result |
| --- | --- | --- | --- |
| [51204728425](https://github.com/bhogesararam23/autonomous-warehouse-robots/actions/runs/51204728425) | `ddc05a1` | both | Passed |
| [51204731466](https://github.com/bhogesararam23/autonomous-warehouse-robots/actions/runs/51204731466) | `ddc05a1` | fault-injection | Passed; first live run of `nav2-unavailable` |
| [51205200007](https://github.com/bhogesararam23/autonomous-warehouse-robots/actions/runs/51205200007) | `ba12e72` | nav2-goal-failure | Failed as intended on the unfixed adapter: RMF ended the task 0.846 m from the goal |
| [51205319174](https://github.com/bhogesararam23/autonomous-warehouse-robots/actions/runs/51205319174) | `3ffc420` | both | Passed |
| [51205323754](https://github.com/bhogesararam23/autonomous-warehouse-robots/actions/runs/51205323754) | `3ffc420` | fault-injection | Four of five passed; `nav2-goal-failure` never started because one SLAM node was not activated |
| [51213557192](https://github.com/bhogesararam23/autonomous-warehouse-robots/actions/runs/51213557192) | `e81e58c` | nav2-goal-failure | Passed |
| [51213552743](https://github.com/bhogesararam23/autonomous-warehouse-robots/actions/runs/51213552743), first attempt | `e81e58c` | fault-injection | Three of five passed; `blocked-aisle` and `nav2-unavailable` failed on a slow runner (since addressed, except item 1) |
| Same run, second attempt | `e81e58c` | fault-injection | Passed |
| [51252336295](https://github.com/bhogesararam23/autonomous-warehouse-robots/actions/runs/51252336295) | `ceaa053` | both | Passed |
| [51252359891](https://github.com/bhogesararam23/autonomous-warehouse-robots/actions/runs/51252359891) | `ceaa053` | fault-injection | Passed |
| [51252333569](https://github.com/bhogesararam23/autonomous-warehouse-robots/actions/runs/51252333569) | `ceaa053` | fault-injection | Four of five passed; `blocked-aisle` failed because the wheel controllers never started |
| [51296932508](https://github.com/bhogesararam23/autonomous-warehouse-robots/actions/runs/51296932508) | `c142b3d` | both | Passed |
| [51296878878](https://github.com/bhogesararam23/autonomous-warehouse-robots/actions/runs/51296878878) | `c142b3d` | fault-injection | Passed |
| [51296906039](https://github.com/bhogesararam23/autonomous-warehouse-robots/actions/runs/51296906039) | `c142b3d` | fault-injection | Four of five passed; `blocked-aisle` failed because SLAM was not activated |
| [51296852203](https://github.com/bhogesararam23/autonomous-warehouse-robots/actions/runs/51296852203) | `c142b3d` | fault-injection | Four of five passed; in `blocked-aisle` the planner rejected its goal partway |
| [51307086397](https://github.com/bhogesararam23/autonomous-warehouse-robots/actions/runs/51307086397) | `6e0c9c4` | both | Passed |
| [51307037884](https://github.com/bhogesararam23/autonomous-warehouse-robots/actions/runs/51307037884) | `6e0c9c4` | fault-injection | Passed |
| [51307061649](https://github.com/bhogesararam23/autonomous-warehouse-robots/actions/runs/51307061649) | `6e0c9c4` | fault-injection | Passed |
| [51307012208](https://github.com/bhogesararam23/autonomous-warehouse-robots/actions/runs/51307012208) | `6e0c9c4` | fault-injection | Two of five passed; a `ros2` command hung in `stale-tf`, and its leftover simulation broke the next two cases |
| [51387580681](https://github.com/bhogesararam23/autonomous-warehouse-robots/actions/runs/51387580681) | `ae03f62` | both | Passed |
| [51387570559](https://github.com/bhogesararam23/autonomous-warehouse-robots/actions/runs/51387570559) | `ae03f62` | fault-injection | Passed |
| [51387576189](https://github.com/bhogesararam23/autonomous-warehouse-robots/actions/runs/51387576189) | `ae03f62` | fault-injection | Four of five passed; in `stale-status` one SLAM node was not activated |
| [51387564412](https://github.com/bhogesararam23/autonomous-warehouse-robots/actions/runs/51387564412) | `ae03f62` | fault-injection | Four of five passed; in `nav2-unavailable` the healthy robot dropped out as the task went to bid |
| [51402221701](https://github.com/bhogesararam23/autonomous-warehouse-robots/actions/runs/51402221701) | `1f31bc6` | both | Passed |
| [51402208553](https://github.com/bhogesararam23/autonomous-warehouse-robots/actions/runs/51402208553) | `1f31bc6` | fault-injection | Passed |
| [51402213068](https://github.com/bhogesararam23/autonomous-warehouse-robots/actions/runs/51402213068) | `1f31bc6` | fault-injection | Passed |
| [51402217218](https://github.com/bhogesararam23/autonomous-warehouse-robots/actions/runs/51402217218) | `1f31bc6` | fault-injection | Passed |
| [51445753775](https://github.com/bhogesararam23/autonomous-warehouse-robots/actions/runs/51445753775) | `b7228ba` | both | Passed |
| [51445742128](https://github.com/bhogesararam23/autonomous-warehouse-robots/actions/runs/51445742128) | `b7228ba` | fault-injection | Passed |
| [51445749686](https://github.com/bhogesararam23/autonomous-warehouse-robots/actions/runs/51445749686) | `b7228ba` | fault-injection | Passed |
| [51445746019](https://github.com/bhogesararam23/autonomous-warehouse-robots/actions/runs/51445746019) | `b7228ba` | fault-injection | Four of five passed; in `nav2-unavailable` one robot's Nav2 never finished starting |
| [51680242948](https://github.com/bhogesararam23/autonomous-warehouse-robots/actions/runs/51680242948) | `bd5fdfa` | both | Passed |
| [51680235803](https://github.com/bhogesararam23/autonomous-warehouse-robots/actions/runs/51680235803) | `bd5fdfa` | fault-injection | Passed; one stuck SLAM node was recovered |
| [51680238021](https://github.com/bhogesararam23/autonomous-warehouse-robots/actions/runs/51680238021) | `bd5fdfa` | fault-injection | Passed; one stuck Nav2 startup was recovered in `stale-tf` |
| [51680240432](https://github.com/bhogesararam23/autonomous-warehouse-robots/actions/runs/51680240432) | `bd5fdfa` | fault-injection | Passed on the second attempt; the first stopped during setup because a ROS dependency download returned error 503 |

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

1. **Very slow runners can still run out of time.** RMF waits 2 simulated seconds for bids, and the test allows 90 real seconds for that. The slowest recent GitHub run took 43 s. Local runs limited to two and three CPU cores ran at about 1.5% and 3% of real speed. The first timed out waiting for the assignment, and the second timed out during the drive.

   PR #4 fixed two other causes of slow-runner failures. Healthy robots were taken out of service because a pose had to advance every real second: the four runs on `1f31bc6` logged 56 such dropouts, and the eight on `b7228ba` and `bd5fdfa` logged none, including one as slow as the earlier runs. A lost startup reply could also leave Nav2 inactive, as in run [51445746019](https://github.com/bhogesararam23/autonomous-warehouse-robots/actions/runs/51445746019); the test runners now finish a startup that gets stuck. They did so in run [51680238021](https://github.com/bhogesararam23/autonomous-warehouse-robots/actions/runs/51680238021), where Nav2's lifecycle manager gave up after one node answered too slowly.
2. **The fleet simulation gives its controllers no odometry.** `prepare_a300_fleet_profiles.py` turns off the filter that publishes `platform/odom/filtered`, so MPPI reads zero speed and both robots crawl. PR #3 fixed this for the single robot only.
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

1. Give the fleet's controllers odometry (item 2).
2. Decide when a task whose goal keeps failing should be given up (item 3).
3. Add a scenario where traffic forces a wait or detour (item 6), and align tie-breaking (item 7).
4. Choose the next capability. The main options are harder fleet scenarios, with crossing goals and contested aisles, or multi-robot planning in the grid simulator.

The longer-term plan is in the [roadmap](INDUSTRY_ARCHITECTURE_ROADMAP.md). Its open questions still need answers, especially which warehouse tasks to represent and what fleet size to target.
