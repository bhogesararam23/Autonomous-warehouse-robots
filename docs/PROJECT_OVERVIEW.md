# Project overview

This is the starting point for understanding the repository: what it contains, how each simulation works, and where to find things. For what has been verified, what has not, and known problems, see [`PROJECT_STATUS.md`](PROJECT_STATUS.md).

Everything here is simulation only. Nothing connects to a physical robot, and nothing is safety-rated.

## The two halves

The repository holds two separate systems that share a theme but no runtime connection.

| | Grid simulation | ROS 2 / Gazebo simulation |
| --- | --- | --- |
| World | 24 × 14 grid of cells, one move or wait per time step | Clearpath `warehouse` world with 3D physics |
| Robot | One point that fills one cell | One or two simulated Clearpath Husky A300s |
| Other traffic | Scripted obstacles on repeating routes | The second A300, or a box spawned as a fault |
| Planner | Time-aware A*, in Python and TypeScript | Spatial A* over a Nav2 costmap, in C++ |
| Runs on | Any machine with Python 3.10+ and Node.js | Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic |

`scenarios.json` feeds only the grid simulation. The Gazebo side does not read it, and the browser UI does not show or control the Gazebo robots.

```mermaid
flowchart TB
  subgraph Grid[Grid simulation]
    Catalog[scenarios.json] --> PyV[scenario_contract.py]
    Catalog --> TsV[scenarioContract.ts]
    PyV --> Py[Python planner and CLI]
    TsV --> Ts[TypeScript planner]
    Ts --> UI[React browser UI]
    Py <-. parity tests .-> Ts
  end
  subgraph ROS[ROS 2 / Gazebo simulation]
    RMF[Open-RMF dispatcher and traffic schedule] --> Adapter[warehouse_rmf_fleet adapter]
    Adapter --> NavA[Nav2 for a300_00000]
    Adapter --> NavB[Nav2 for a300_00001]
    Plugin[warehouse_astar_planner C++ plugin] --> NavA
    Plugin --> NavB
    NavA --> Gz[Gazebo warehouse world]
    NavB --> Gz
  end
```

## Repository map

| Path | Purpose |
| --- | --- |
| `scenarios.json`, `scenarios.schema.json` | Shared grid map and scenarios, with their JSON Schema |
| `scenario_contract.py`, `ui/src/scenarioContract.ts` | Matching runtime validators for that catalog |
| `warehouse_astar_sim.py`, `ui/src/simulation.ts` | The two time-aware planners; the Python file is also the CLI |
| `planner_episodes.py`, `ui/src/plannerEpisodes.ts` | Seeded episode generation and replay |
| `collision_demo.py`, `collision_demo_after_arrival.py` | Deliberately unsafe paths that show the collision checker working |
| `ui/src/App.tsx` | Browser visualization and playback |
| `ros2_ws/src/warehouse_astar_planner/` | C++ Nav2 global planner plugin, A300 profile, and Nav2 launch wrapper |
| `ros2_ws/src/warehouse_rmf_fleet/` | Open-RMF adapter, navigation graph, fleet configuration, and two-robot launch |
| `scripts/` | Gazebo test runners and clients, fault injection, parity checks, and benchmarks |
| `test_*.py`, `tests/` | Python unit tests and shared JSON fixtures |
| `warehouse_path.svg` | Output of the default Python CLI run |
| `.github/workflows/` | `ci.yml` on every push and pull request; `live-simulation.yml` on demand |

## Simulation 1: time-aware grid planning

![Browser UI showing the peak-traffic scenario at time step 20](images/web-ui-peak-traffic.png)

**World.** Coordinates are `(x, y)` with the origin at the top left. The robot starts at `(1, 1)` and must reach `(22, 12)`. Three 2 × 9 shelves force an S-shaped route.

**Moving obstacles.** Each follows a fixed loop of cells, so its position at time `t` is `route[t mod length]`. The planner knows these routes in advance; it does not sense or predict anything.

| Scenario | Obstacles | Joint cycle |
| --- | --- | ---: |
| `standard` | Forklift (4-step loop) and mobile robot (6-step loop) | 12 steps |
| `peak-traffic` | The same two plus a pallet cart (8-step loop) | 24 steps |

**Search.** Each state is a cell plus a time step. A step costs 1, whether it moves in a cardinal direction or waits, and the heuristic is Manhattan distance. The search:

1. Rejects a move into a cell that an obstacle will occupy at the next step.
2. Rejects a head-on swap, where the robot and an obstacle trade cells.
3. Accepts the goal only if it stays free for one full joint cycle after arrival. Because routes repeat, that means it stays free forever.
4. Stops exploring beyond the planning horizon, which is 120 steps by default.

**Results.** `plan_warehouse` (Python) and `planWarehouse` (TypeScript) return success with a path and expanded-node count, or failure with the code `invalid-input` or `no-safe-path`. The Python CLI also replays its path through `simulate_path`, a separate check for collisions and invalid steps.

**Validation.** Both languages validate the catalog at load time. They reject unknown fields, out-of-grid or overlapping geometry, obstacle routes that jump cells or collide with each other, and maps too large to search. The main limits are 65,536 cells, 1,000,000 time-expanded states, and a joint cycle of 100,000 steps.

**Seeded episodes.** A 32-bit seed picks a start and goal with an xorshift32 generator. The episode records each robot position and the outcome. Replay regenerates the episode from its seed and rejects any trace that differs.

## Simulation 2: one A300 with Nav2

`scripts/test_husky_nav2_e2e.sh` runs this without a display:

1. Generate a temporary Clearpath A300 profile and a copy of the warehouse world.
2. Add a contact sensor to each of the robot's 17 collision shapes.
3. Start Gazebo, then SLAM, then Nav2 with the C++ planner.
4. Pick a goal 1.25–3.0 m away whose surroundings and approach are known to be free in the live SLAM map.
5. Send `NavigateToPose`, then check the action result, final pose, and contacts.

**The C++ planner** works in space only, without time. It moves in eight directions, refuses to cut corners, treats inscribed and lethal cells as blocked, and blocks unknown cells by default. The one exception is a goal cell that is a one-cell-wide gap between known free cells: SLAM leaves such gaps when it redraws its map, so the planner accepts them. Goals in unmapped space, at its edge, or touching an obstacle are still rejected. Costmap cost makes a step more expensive, so paths prefer open space. It copies the costmap under a lock and searches the copy. `grid_astar.cpp` has no ROS dependency; `astar_planner.cpp` wraps it for Nav2. Clearpath's MPPI controller does the driving.

Details: [`HUSKY_A300_SIMULATION.md`](HUSKY_A300_SIMULATION.md).

## Simulation 3: two A300s with Open-RMF

`scripts/test_husky_rmf_fleet.sh` runs two namespaced robots on a straight aisle:

```text
x = 0.0 m          1.0 m            2.5 m          3.5 m
a300_00000 ───── goal_west ─────── goal_east ───── a300_00001
(faces east)                                       (faces west)
```

1. The test client asks Open-RMF for `goal_east`, then for `goal_west` once the first robot is moving.
2. The dispatcher assigns each task to a different robot.
3. `fleet_adapter.py` converts each RMF destination into that robot's own map frame and sends it to Nav2. It reports poses back every 0.2 s.
4. All three lanes share one mutex, `a300_shared_aisle`, so only one robot holds the aisle at a time.
5. The test passes only if both robots finish within 0.15 m and 0.25 rad, both held the mutex, and nothing but the floor was touched.

Each robot has its own SLAM map starting at its spawn pose, so robot 1's map is rotated by π relative to the facility. `coordinate_transform.py` handles the conversion.

**Availability gate.** The adapter stops a robot from accepting new tasks when its transform is stale (older than 1 s of simulation time, more than 0.1 s in the future, or with the simulation clock stopped for 10 real seconds) or its Nav2 action server is unavailable. It restores the previous policy on recovery. The gate does not stop a robot that is already moving.

**Failed navigation.** When Nav2 fails a goal, the adapter keeps the RMF task open and asks RMF to replan from the robot's real position, waiting longer after each consecutive failure.

**Startup.** The launch file staggers its parts to limit CPU contention; the adapter starts 170 s in.

Details: [`OPEN_RMF_A300_FLEET.md`](OPEN_RMF_A300_FLEET.md).

## Fault injection

| Fault | How to run it | What is injected | What must happen |
| --- | --- | --- | --- |
| Blocked aisle | `HUSKY_SMOKE_FAULT=blocked-aisle ./scripts/test_husky_nav2_e2e.sh` | A 0.55 × 1.20 × 1.50 m box on a route already confirmed free | Lidar sees it, the plan deviates at least 0.45 m, and the robot arrives without contact |
| Stale status | `HUSKY_RMF_FLEET_FAULT=stale-status ./scripts/test_husky_rmf_fleet.sh` | The test client drops one robot's status messages | The client notices after 15 s, before sending a task |
| Stale transform | `HUSKY_RMF_FLEET_FAULT=stale-tf ./scripts/test_husky_rmf_fleet.sh` | A test topic makes one adapter treat its transform as stale | That robot stops taking tasks, the other completes one, then the first recovers |
| Nav2 unavailable | `HUSKY_RMF_FLEET_FAULT=nav2-unavailable ./scripts/test_husky_rmf_fleet.sh` | A test topic makes one adapter treat Nav2 as unavailable | Same as above |
| Nav2 goal failure | `HUSKY_RMF_FLEET_FAULT=nav2-goal-failure ./scripts/test_husky_rmf_fleet.sh` | The test client cancels the robot's real Nav2 goal mid-route | RMF keeps the task open, replans, and the robot finishes at its goal |

The stale-status, stale-transform, and Nav2-unavailable faults exercise detection and gating logic. They do not cut the network or stop a process.

## Tests

| Check | Command, from the repository root | Needs |
| --- | --- | --- |
| Python unit tests | `python3 -m unittest discover -v` | Python 3.10+ |
| C++ planner core | `./scripts/test_cpp_core.sh` | C++17 compiler |
| TypeScript tests, lint, build | `cd ui && npm ci && npm run test:ts && npm run lint && npm run build` | Node.js 20.19+ or 22.12+ |
| Planner parity fixtures | `python3 scripts/test_planner_parity.py` | Python and installed UI packages |
| 128 generated worlds against BFS | `python3 scripts/test_generated_planner_parity.py` | Same |
| Seeded episode parity | `python3 scripts/test_episode_replay.py` | Same |
| Benchmark smoke | `python3 scripts/test_planner_benchmarks.py` | Same |
| ROS packages and RMF assets | `./scripts/test_ros2_workspace.sh` | ROS 2 Jazzy |
| Gazebo simulations | The two `test_husky_*.sh` scripts, or the [manual workflow](LIVE_SIMULATION_CI.md) | Full simulation stack |

All but the last row run in CI on every push.

## Changing things safely

- **Scenarios:** edit `scenarios.json`. Both planners pick it up. If the shape changes, update the schema and both validators.
- **Grid planner behavior:** change Python and TypeScript together, then run the parity checks.
- **RMF graph:** edit `config/warehouse_a300_fleet.building.yaml` and regenerate `nav_graphs/0.yaml`; CI compares the two. Goal and start positions are also fixed in `validate_assets.py` and `rmf_a300_fleet_smoke.py`.
- **Fleet goal tolerance:** `planner_params.yaml` and constants in `rmf_a300_fleet_smoke.py` must agree.
