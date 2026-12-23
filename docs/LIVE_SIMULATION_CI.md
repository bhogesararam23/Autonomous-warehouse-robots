# Manual live simulation workflow

## Run it on GitHub

The real headless simulator regression is intentionally separate from push and pull-request CI. In the repository's **Actions** tab, choose **Live A300 simulation regression**, select **Run workflow**, and choose one of:

- **both** (the default): run the single-A300 Nav2 end-to-end smoke and the two-A300 Open-RMF fleet smoke.
- **nav2**: run only the single-A300 `NavigateToPose` regression.
- **rmf-fleet**: run only the two-A300 Open-RMF task-dispatch and traffic-scheduling regression.
- **fault-injection**: run a Nav2 blocked-aisle detour check, an observer-side stale-status check, adapter-level stale-TF and unavailable-Nav2 task-intake/recovery checks, and a failed-Nav2-goal recovery check.
- **nav2-goal-failure**: run only the failed-Nav2-goal recovery check.

The workflow uses the ROS 2 Jazzy / Ubuntu 24.04 environment, installs the repository's ROS dependencies, builds and tests the workspace, validates the RMF assets, then runs the requested simulation test scripts. It uses software OpenGL rendering because GitHub-hosted runners do not promise a dedicated simulator GPU.

## Fault-injection option

The blocked-aisle case first selects a known-free staging goal at least 1.25 m away, verifies that direct route, and navigates there with no obstacle present. It waits for new SLAM and odometry messages, then selects and verifies the fault route from the updated pose. That route must be at least 1.8 m long; the minimum is derived from the A300's 0.495 m half-length and the box's 0.275 m half-length, leaving 0.13 m of endpoint body clearance. Only after this second known-free preflight does it spawn a separately validated static box at the route midpoint, aligned across the route. The runner passes explicit world X/Y/Z and yaw arguments because `ros_gz_sim create` otherwise submits its zero-valued pose defaults over the SDF pose. It verifies a fresh lidar return on the obstacle's expected bearing and distance, allows the Nav2 costmap to refresh, and sends the A300 to the already-known-free goal. Nav2's global obstacle layer consumes live lidar scans, so a new SLAM occupancy cell is recorded when available but is not a pass condition. The smoke requires a post-dispatch global plan whose endpoints match that request and whose points on the start-to-goal segment deviate at least 0.45 m from the direct line. It retains the route points, endpoint errors, warmup and final poses, Gazebo spawn response, lidar evidence, optional SLAM evidence, and contact-sensor data. The source Clearpath world and checked-in robot profile are not modified.

The blocked-aisle run alone enables a Nav2 simulation profile. Its XY goal tolerance is 0.35 m, matching the smoke's independent final-position limit because the base 0.25 m setting timed out with the robot 0.331 m from its goal. Its yaw tolerance remains Clearpath's stricter 0.25 rad, while the smoke independently enforces a 0.35 rad final-heading limit. The profile also extends the progress checker's movement window from 10 to 30 simulated seconds without changing its movement-radius requirement. The action must still succeed, and the smoke independently enforces final pose, a measurable detour, fresh lidar evidence, and no non-floor contact. Normal Nav2 runs are unchanged.

The stale-status case first observes both simulated robots, then the smoke-test consumer deliberately discards subsequent `FleetState` entries for one robot. It passes only if the consumer detects that robot's receipt age exceeded 15 seconds before dispatching any task. This is a deterministic observer-side data-loss injection—not a DDS/network outage or an adapter watchdog test. The age uses the local monotonic receipt clock because `FleetState` has no per-robot source timestamp. The stale-TF case enables a test-only `/<robot>/test_force_stale_tf` Bool topic to force one adapter's freshness path stale while simulated TF transport continues. It verifies the stale robot's task-intake gate turns off, the other A300 remains available and completes a goal whose route is already known-free in its live map, then clears the injected state and checks that the prior task-intake policy and FleetState updates recover. The unavailable-Nav2 case uses a separate opt-in `/<robot>/test_force_nav2_unavailable` topic to make the adapter readiness check fail while the real Nav2 action server and DDS remain available. It checks that RMF dispatches the goal only to the healthy A300, then verifies task intake and FleetState updates recover. Neither case simulates DDS loss; the readiness injection also does not stop or restart Nav2, and neither is a safety function.

The failed-Nav2-goal case cancels a robot's active goal through the real Nav2 action server while it drives an RMF task. It passes only if RMF keeps the task open, a later goal succeeds, and the robot finishes at its goal without contact.

All five fault cases run when `fault-injection` is selected. The workflow requires each expected detection and recovery assertion to pass and includes the fault metadata and result JSON in the usual downloadable artifact.

As of 22 December 2026, the unavailable-Nav2 case has not yet been run live, and the blocked-aisle case passes with very little final-pose margin. See [`PROJECT_STATUS.md`](PROJECT_STATUS.md) for recorded results.

## Results and artifacts

A run is green only when dependency installation, the workspace build/asset checks, and every requested simulation regression complete successfully. A failed or timed-out suite remains a failure; it is never reported as a pass merely because the other selected suite succeeded.

The workflow uploads a downloadable `live-a300-simulation-<run ID>-<attempt>` artifact even when setup or a simulation check fails. It contains runner CPU/memory/disk and graphics-device diagnostics, ROS logs, simulator and smoke-test logs, generated evidence, and `result.json` / `fleet_result.json` when those files were produced. Artifacts are retained for 14 days. The workflow summary lists the outcome of each stage and any result JSON files found.

Each simulator step has a 45-minute limit and the full job has a 180-minute limit. The blocked-aisle NavigateToPose goal has a 600-second wall-clock timeout by default, overridable with `HUSKY_SMOKE_ACTION_TIMEOUT`; the longer budget accommodates the measured detour execution time without weakening the required global-plan detour, action success, final-pose, or no-contact checks. Hosted CPU, memory, disk, and graphics availability can affect startup and runtime. When a run fails, use the step log and uploaded runner diagnostics to identify whether it stopped during setup, hit a test assertion, or was constrained by the hosted environment; do not infer a simulator defect or a pass from a timeout alone.

## Simulation-only boundary

These checks exercise software in Gazebo using simulated Clearpath A300s. They do not connect to physical robots and are not safety certification, physical collision testing, or proof of real-world fleet behavior. The live simulator workflow is an engineering regression and is not a required per-push CI gate.
