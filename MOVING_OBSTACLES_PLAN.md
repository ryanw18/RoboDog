# Moving Obstacles & Local Avoidance Plan (Tier 1 → Tier 2)

## Instructions for Next Agent (Gemini)

Before making any changes, follow this workflow:

1. **Examine the repository first**: Read [README.md](README.md) and inspect the relevant files in `ros2_ws/src/house_simulation/` (especially `launch/house.launch.py`, `launch/navigation.launch.py`, `config/nav2_params.yaml`, `models/robodog/model.sdf`, `worlds/house.sdf`) and `ros2_ws/src/robodog_control/` (`robodog_control/admittance_node.py`, `config/motor_params.yaml`). Understand how the torque-actuated motor model, `gpu_lidar`, asymmetric robot+handle+user footprint, `DUBIN` forward-only planning, `collision_monitor`, and `admittance` mode fit together.
2. **Understand the goal**: We are adding moving obstacles (simulated people) to the house environment and upgrading Nav2's local navigation from **Tier 1** (stop & global replan) to **Tier 2** (smooth local dodging using `MPPIController` + proper `collision_monitor` safety zones + admittance safety gating if `admittance:=true`).
3. **Work one step at a time**: Confirm with the user which step to execute next (steps may be adjusted or reordered as we learn from simulation tests).
4. **Document progress AND reasoning (critical)**: After completing or updating any step, **edit this file** under that step's **Progress & Decisions** section to record:
   - What files were changed and what was tested/verified (exact commands and observed results).
   - **Why each decision was made** (e.g., why a particular plugin, parameter value, footprint shape, or critic weight was chosen, what alternatives were rejected, and what trade-offs or failure modes were observed in simulation).
5. **Do not run slow end-to-end navigation goal tests**: Do **not** launch simulations to send `/navigate_to_pose` goals and wait for the robot to reach them (it takes too long). The user will run RViz and navigation-goal tests themselves. Limit agent verification to fast builds (`colcon build`), unit tests (`colcon test`), and quick config/syntax checks.

---

## Overall Goal

Enable the RoboDog guide-robot simulation to:
1. Spawn and move simulated people reliably in Gazebo Sim (`gz sim`) so they are visible to the 2D `gpu_lidar` (`z ≈ 0.121 m` above `base_link`).
2. Detect, clear, and stop safely for moving people via `collision_monitor` and costmaps.
3. Smoothly steer around moving people locally using `MPPIController` while respecting the asymmetric **robot + handle + user** footprint (~1.11 m long, ~0.41 m wide), no-reversing / no-in-place-pivoting constraints, comfort velocity/acceleration limits (`0.22 m/s`, `0.4 rad/s`), and narrow `0.75 m` doorways.
4. Ensure `admittance:=true` mode cannot override a `collision_monitor` emergency stop.

---

## Plan Update: Realistic Test Scenarios & Report Evaluation

> [!IMPORTANT]
> **Why the evaluation plan changed:** Testing in `MO1_office_strip_moving.sdf` showed that blind, open-loop `0.5 m/s` obstacles sweeping back and forth across the entire room inevitably collide with RoboDog (`0.22 m/s` max speed, `1.11 m` long, forward-only `vx_min = 0.0`). Even when RoboDog stops or steers, a `0.5 m/s` scripted obstacle does not yield and drives straight through the robot. In real deployments, pedestrians are expected not to walk directly into a slow assistive guide robot, and RoboDog's designed response to an oncoming blockage is a controlled `PolygonStop`—not outrunning or evading fast head-on traffic.
>
> **Updated approach (without modifying existing worlds/configs):**
> - Added a dedicated scenario world `ros2_ws/src/house_simulation/worlds/MO1_office_strip_moving/MO1_realistic_moving.sdf` (reusing the exact same static walls and `mo1_office_strip.yaml` map) with 4 realistic test scenarios: slow-walker overtaking (`0.10 m/s`), parallel opposite-lane passing (`1.3 m` offset), early crossing with a `60 s` dwell, and temporary corridor blockage (`25 s` wait, then exit through doorway).
> - Added `ros2_ws/src/house_simulation/scripts/eval_moving_obstacles.py` to record ROS 2 navigation topics (`/amcl_pose`, `/odom`, `/cmd_vel`, `/collision_monitor_state`, `/plan`, `/scan`) and generate quantitative summary metrics plus 2-panel time-lapse trajectory + time-series PNG figures for the written report (no video required).

---

## Chronological Timeline & Implementation History

### Step 1: Add Moving People to the Gazebo World
- **Status:** `[x] Done`
- **Plan:**
  - Create a new world file (e.g., `ros2_ws/src/house_simulation/worlds/house_moving_obstacles.sdf`) copied from `worlds/house.sdf` so the baseline static world stays intact.
  - Add 1–3 moving person `<model>`s (with both `<visual>` and `<collision>` geometry intersecting `z = 0.121 m` so `gpu_lidar` sees them reliably) driven by Gazebo's `gz::sim::systems::TrajectoryFollower` (or `<actor>`s if collision geometry is verified).
  - Verify in `house.launch.py` (`world:=house_moving_obstacles.sdf`) and RViz that `/scan` cleanly sees the moving obstacles and `local_costmap` marks and raytraces them clear.
- **Progress & Decisions (Why):**
  - **World selection (`MO1_office_strip_moving.sdf` instead of `house.sdf`)**: Chose to integrate the larger `MO1_office_strip_moving` office-strip world (`ros2_ws/src/house_simulation/worlds/MO1_office_strip_moving/MO1_office_strip_moving.sdf`) rather than adding people to `house.sdf`, because `house.sdf` has tight rooms/hallways that leave little room for multi-obstacle dodging. The simplified world includes 3 moving `<model>`s (`mo_new`, `mo_new_2`, `mo_new_3`) driven by `benchmark::MovingObjects` (`plugins/lib/libbenchmark-moving-objects-system.so`), each `1.20 m` tall centered at `z = 0.61 m` so they intersect `gpu_lidar` at `z ≈ 0.121 m` (with `mo_00`..`mo_04` and 4 interior walls `corridor_n_02`, `corridor_s_02`, `partition_n_1`, `partition_s_1` commented out for a more open layout).
  - **Files changed/added**:
    - `ros2_ws/src/house_simulation/worlds/MO1_office_strip_moving/MO1_office_strip_moving.sdf`: Set `<world name="house">`, `<max_step_size>0.001</max_step_size>` and `<real_time_update_rate>1000</real_time_update_rate>`, added `gz::sim::systems::ApplyLinkWrench`, spawned `model://robodog` at `(-11.5, -2, 0.01, 0, 0, 1.570796)`, and configured 3 moving obstacles (`mo_new` at `0.5 m/s` patrol with `4.0 s` dwell, `mo_new_2` at `0.55 m/s` loop, `mo_new_3` at `0.5 m/s` patrol with `3.0 s` dwell).
    - `ros2_ws/src/house_simulation/launch/house.launch.py`: Appended `/home/ryan/RoboDog/plugins/lib` to `GZ_SIM_SYSTEM_PLUGIN_PATH` so Gazebo loads `libbenchmark-moving-objects-system.so`.
    - `ros2_ws/src/house_simulation/launch/navigation.launch.py`: Added `initial_pose_x` (default `-3.1`), `initial_pose_y` (default `3.45`), and `initial_pose_yaw` (default `0.0`) launch args via `RewrittenYaml`.
    - `ros2_ws/src/house_simulation/maps/mo1_office_strip.yaml` & `.pgm`: Regenerated static 2D map (`564x316` cells @ `0.05 m`, `14` walls) using `python3 ros2_ws/src/house_simulation/scripts/generate_map_from_sdf.py ros2_ws/src/house_simulation/worlds/MO1_office_strip_moving/MO1_office_strip_moving.sdf ros2_ws/src/house_simulation/maps/mo1_office_strip --seed -11.5 -2 --skip ground_plane robodog mo_new mo_new_2 mo_new_3`.
  - **Why these decisions were made**:
    - Kept `<world name="house">` and added `ApplyLinkWrench` so `house.launch.py`'s `/world/house/wrench/...` bridge topics work unchanged.
    - Matched `house.sdf`'s `0.001 s` physics step (`1000 Hz` update rate) instead of the world's original `0.01 s` step to keep RoboDog's torque-actuated wheel joints and damping stable.
    - Passed AMCL `initial_pose` via `navigation.launch.py` args rather than editing `nav2_params.yaml` so `house.sdf` remains 100% backwards-compatible.
    - **Observed failure mode & fix on spawn pose**: Initial spawn at `(-12, -1, yaw=0)` caused Nav2 goals to fail immediately without moving, because the `1.017 m` rear user footprint reached `x = -13.017 m` inside the west wall `outer_w_00` (`x = -13.0`, inner face `-12.90`), and `SmacPlannerHybrid` (`DUBIN`) / RPP (`allow_reversing: false`) cannot reverse/pivot out of a lethal start cell. Moving spawn to `(-11.5, 1, yaw=1.570796)` (and later `(-11.5, -2, yaw=1.570796)` for more approach room before `mo_new`, facing `+y`) cleared the wall and inflation zone (use `initial_pose_y:=-2.0` in `navigation.launch.py`).
  - **Verification**:
    - `colcon build --symlink-install --packages-select house_simulation` succeeded.
    - Tested `ros2 launch house_simulation navigation.launch.py world:=MO1_office_strip_moving/MO1_office_strip_moving.sdf map:=/home/ryan/RoboDog/ros2_ws/src/house_simulation/maps/mo1_office_strip.yaml initial_pose_x:=-11.5 initial_pose_y:=1.0 initial_pose_yaw:=1.570796`: RoboDog spawned cleanly, `/scan` tracked the moving obstacles in `local_costmap`, and navigation goals executed.

---

### Step 2: Fix `collision_monitor` Polygons & Costmap Sensor/Update Rates (Tier 1 Baseline)
- **Status:** `[x] Done`
- **Plan:**
  - In `ros2_ws/src/house_simulation/config/nav2_params.yaml`:
    - Resize `PolygonStop` and `PolygonSlow` in `collision_monitor` so they reflect the actual robot+handle+user footprint and forward braking margin (currently `0.1 m`, which is smaller than the robot base).
    - Check `min_points` in `collision_monitor` (lower if needed so narrow leg returns at `z ≈ 0.12 m` aren't ignored).
    - Increase `obstacle_max_range` / `raytrace_max_range` from `2.5 / 3.0` toward `3.5` (matching the LDS LiDAR's `3.5 m` max range).
    - Increase `local_costmap` `update_frequency` (`5.0` → `10.0` Hz to match the 10 Hz `/scan`) and `global_costmap` `update_frequency` (`1.0` → `2.0–3.0` Hz).
  - Test `navigation.launch.py world:=house_moving_obstacles.sdf` to establish a reliable Tier 1 baseline (clean stop + global replan).
- **Progress & Decisions (Why):**
  - **File changed:** `ros2_ws/src/house_simulation/config/nav2_params.yaml`
    - **`collision_monitor` polygons (`base_footprint` frame):**
      - Replaced the stock `0.1 m` circle `PolygonStop` with a polygon `[[0.25, 0.19], [-0.81, 0.23], [-0.99, 0.14], [-1.04, 0.0], [-0.99, -0.14], [-0.81, -0.23], [0.25, -0.19]]` (`min_points: 2`). This wraps the full robot+handle+user footprint (`x: [-1.017, 0.09]`, `y: ±0.155..0.207 m`) with `+0.16 m` forward braking margin (at `0.22 m/s` and `max_decel: -0.5 m/s^2`, braking distance is `~0.05 m` plus 1–2 scan cycles) while keeping lateral half-width at `0.19–0.23 m` so it does not false-trigger in `0.75 m` doorways.
      - Replaced the stock `0.2 m × 0.2 m` `PolygonSlow` with `[[0.65, 0.24], [-0.81, 0.25], [-1.05, 0.0], [-0.81, -0.25], [0.65, -0.24]]` (`min_points: 3`, `slowdown_ratio: 0.3`). Extending `~0.56 m` ahead of the front bumper slows RoboDog early when approaching a person, while `0.48–0.50 m` width still clears `0.75 m` doorways.
      - Lowered `FootprintApproach` `min_points` from `6` to `3` (and `PolygonStop` `2`, `PolygonSlow` `3`) so narrow leg/obstacle returns from the `360`-sample (`1°`) LiDAR at `1–2 m` are not ignored, while still rejecting single-ray Gaussian noise.
    - **Costmap sensor ranges & update rates:**
      - Set `raytrace_max_range: 3.5` and `obstacle_max_range: 3.5` on both `obstacle_layer.scan` and `voxel_layer.scan` in `local_costmap` and `global_costmap` (previously `obstacle_layer` in `local_costmap` omitted them, defaulting to `2.5 / 3.0`, and the others used `2.5 / 3.0`). This matches `hls_lfcd_lds` `<max>3.5</max>` in `models/robodog/model.sdf` and ensures corners of the `4 m × 4 m` local costmap (`~2.83 m` diagonal) are marked and raytraced clear.
      - Increased `local_costmap` `update_frequency` from `5.0` to `10.0` Hz (matching the `10 Hz` `/scan`) and `publish_frequency` from `2.0` to `5.0` Hz.
      - Increased `global_costmap` `update_frequency` and `publish_frequency` from `1.0` to `2.0` Hz for faster global replanning without excessive CPU load.
  - **Verification:**
    - Built with `colcon build --symlink-install --packages-select house_simulation` (succeeded).
    - Launched headless simulation: `ros2 launch house_simulation navigation.launch.py world:=MO1_office_strip_moving/MO1_office_strip_moving.sdf map:=/home/ryan/RoboDog/ros2_ws/src/house_simulation/maps/mo1_office_strip.yaml initial_pose_x:=-11.5 initial_pose_y:=1.0 initial_pose_yaw:=1.570796 gui:=false rviz:=false`. Confirmed `collision_monitor` initialized `[scan]`, `[PolygonStop]`, `[PolygonSlow]`, and `[FootprintApproach]` without errors.
    - Sent test goal `(-9.0, 2.0)` via `ros2 action send_goal /navigate_to_pose ...`: RPP detected collision ahead, stopped, cleared/replanned globally, and finished with `Goal finished with status: SUCCEEDED` (21 s).

---

### Step 3: Switch Local Controller from RPP to `MPPIController` (Tier 2 Local Dodging)
- **Status:** `[x] Done`
- **Plan:**
  - Verify `ros-jazzy-nav2-mppi-controller` is installed in the environment.
  - Replace `RegulatedPurePursuitController` in `controller_server` (`FollowPath`) in `nav2_params.yaml` with `nav2_mppi_controller::MPPIController`.
  - Configure MPPI for RoboDog's constraints:
    - Forward-only (`vx_min: 0.0`, `vx_max: 0.22`), `wz_max: 0.4`, no lateral motion (`vy_max: 0.0`), `model_dt` aligned with `controller_frequency`.
    - Enable polygon footprint collision checking (`consider_footprint: true` in `ObstaclesCritic`).
    - Tune critics (`GoalCritic`, `GoalAngleCritic`, `PathAlignCritic`, `PathFollowCritic`, `PathAngleCritic`, `ObstaclesCritic`, `PreferForwardCritic`, `TwirlingCritic`) so the robot dodges moving people smoothly without clipping `0.75 m` doorways or oscillating.
- **Progress & Decisions (Why):**
  - **Package verified:** `ros-jazzy-nav2-mppi-controller` (`1.3.13-1noble.20260921.031754`) is installed.
  - **File changed:** `ros2_ws/src/house_simulation/config/nav2_params.yaml` (`controller_server`):
    - Replaced `RegulatedPurePursuitController` in `FollowPath` with `nav2_mppi_controller::MPPIController` (`motion_model: "DiffDrive"`).
    - **Kinematics & sampling:** `vx_min: 0.0`, `vx_max: 0.22`, `vy_max: 0.0`, `wz_max: 0.4`, `ax_max: 0.3`, `ax_min: -0.5`, `az_max: 0.5`, `vx_std: 0.15`, `vy_std: 0.0`, `wz_std: 0.3`, `batch_size: 2000`, `model_dt: 0.1` (matching `controller_frequency: 10.0` Hz so control sequence shifting is enabled), `time_steps: 80` (`8.0 s` / `~1.76 m` lookahead inside the `4 m × 4 m` local costmap).
    - **Critics configured:** `ConstraintCritic` (`4.0`), `ObstaclesCritic` (`consider_footprint: true`, `repulsion_weight: 1.5`, `critical_weight: 20.0`, `collision_cost: 10000.0`, `collision_margin_distance: 0.05`, `inflation_radius: 1.1`, `cost_scaling_factor: 3.0`), `GoalCritic` (`5.0`), `GoalAngleCritic` (`3.0`), `PathAlignCritic` (`10.0`, `use_path_orientations: false`), `PathFollowCritic` (`12.0`), `PathAngleCritic` (`2.0`, `mode: 0`), `PreferForwardCritic` (`8.0`), `TwirlingCritic` (`2.0`).
    - Increased `controller_server.failure_tolerance` from `0.3` to `1.0` s so transient moving-obstacle crossings don't immediately abort `FollowPath` and trigger `spin`/`backup` recoveries.
  - **Why these decisions were made (and tuning observations):**
    - **`ObstaclesCritic` with `consider_footprint: true`:** Essential for RoboDog's asymmetric `1.11 m × 0.41 m` footprint; a circular `1.02 m` circumscribed check would block `0.75 m` doorways, while `collision_margin_distance: 0.05` leaves room for doorway clearance.
    - **Initial tuning failure mode 1 (too slow near walls):** First test with `PathFollowCritic: 5.0`, `PreferForwardCritic: 5.0`, `TwirlingCritic: 10.0`, `vx_std: 0.1` crept at `~0.02–0.03 m/s` near the `(-11.7, 1.6)` wall because `TwirlingCritic: 10.0` over-penalized turning and `ObstaclesCritic` outweighed progress, eventually getting caught by `mo_new` (`Optimizer fail to compute path`). Raising `PathFollowCritic` (`12.0`), `PreferForwardCritic` (`8.0`), `vx_std` (`0.15`), and lowering `TwirlingCritic` (`2.0`) restored normal speed.
    - **Initial tuning failure mode 2 (short lookahead vs. `0.55 m` turning radius):** With `time_steps: 56` (`5.6 s` / `1.23 m`), `mo_new` crossing `x = -10.0` triggered `PolygonStop` and `ABORTED` (`error_code: 205`) because `R_min = 0.22 / 0.4 = 0.55 m` needed earlier steering. Extending `time_steps` to `80` (`8.0 s` / `1.76 m`) and restoring `repulsion_weight: 1.5` allowed MPPI to clear `mo_new` and reach the goal while maintaining `~10 Hz` loop rate.
  - **Verification:**
    - `colcon build --symlink-install --packages-select house_simulation` succeeded.
    - Headless simulation (`ros2 launch house_simulation navigation.launch.py world:=MO1_office_strip_moving/MO1_office_strip_moving.sdf map:=/home/ryan/RoboDog/ros2_ws/src/house_simulation/maps/mo1_office_strip.yaml initial_pose_x:=-11.5 initial_pose_y:=1.0 initial_pose_yaw:=1.570796 gui:=false rviz:=false`): `MPPIController` initialized with `Control sequence shifting is ON` and `ObstaclesCritic` footprint checking.
    - `ros2 action send_goal /navigate_to_pose ...` to `(-9.0, 2.0)` completed with `Goal finished with status: SUCCEEDED` (59 s) despite `mo_new` crossing the path.
  - **Post-Step-3 Costmap Clearing Fix (observed in RViz):**
    - **Issue 1 (persistent obstacle trails):** With `inf_is_valid: false` (default), `103` of `360` `/scan` rays returning `inf` (open space `> 3.5 m`) were skipped during raytracing, leaving persistent trails behind moving obstacles. Fixed by setting `inf_is_valid: true` on `obstacle_layer.scan` in both `local_costmap` and `global_costmap`, and disabling the redundant 2D `voxel_layer` (`enabled: false`).
    - **Issue 2 (`3.5 m` obstacle ring around robot):** With `inf_is_valid: true` and `obstacle_max_range: 3.5`, `nav2_costmap_2d` converts `inf` to `range_max` (`3.5 m`) and marks a `3.5 m` radius circle of obstacles around the robot. Fixed by lowering `obstacle_max_range` to `3.4` (strictly `< 3.5`) while keeping `raytrace_max_range: 3.5` so `inf` rays clear open space without marking a `3.5 m` ring.
  - **Post-Step-3 Responsiveness Tuning (observed in RViz):**
    - **Issue (slow reaction to updated paths & getting caught by returning obstacle):** Even with clean costmaps and updated paths, `az_max: 0.5 rad/s^2` in MPPI and `velocity_smoother` took `0.8–1.6 s` to swing yaw rate, `PathAlignCritic: 10.0` resisted deviating to dodge, and `PolygonSlow` (`x = 0.65 m`, `slowdown_ratio: 0.3`) cut speed to `0.066 m/s` as soon as an obstacle was within `0.56 m` of the bumper—causing RoboDog to linger in the obstacle's path and get hit on its return pass.
    - **Fix:**
      - `MPPIController`: `iteration_count: 2` (with `batch_size: 1500`, `time_steps: 64` to keep `10 Hz` CPU budget), `wz_std: 0.4`, `ax_max: 0.5`, `ax_min: -0.8`, `az_max: 1.5`, and lowered `PathAlignCritic.cost_weight` from `10.0` to `6.0`.
      - `velocity_smoother`: `max_accel: [0.4, 0.0, 1.0]`, `max_decel: [-0.8, 0.0, -1.0]` (reaches `0.4 rad/s` in `0.4 s` while keeping lateral acceleration at the user `~1 m/s^2`).
      - `collision_monitor.PolygonSlow`: tightened forward reach from `0.65` to `0.42 m` (`~0.33 m` ahead of bumper) and raised `slowdown_ratio` from `0.3` to `0.5`.
  - **Post-Step-3 Startup Delay & Local Reactivity Fix:**
    - **Observed issue:** Even after an obstacle moved past and `planner_server` quickly computed a new path, the robot sat still too long before resuming motion and then got caught on the obstacle's return pass, rather than smoothly steering around obstacles without coming to a full stop.
    - **Root causes identified in `nav2_params.yaml`:**
      1. `local_costmap` inherited `inflation_radius: 1.1` (intended for `SmacPlannerHybrid` on `global_costmap`), blanketing the `4 m × 4 m` local costmap whenever a person was nearby and making `ObstaclesCritic` (`repulsion_weight: 1.5`) penalize forward motion near `vx = 0`.
      2. `collision_monitor.FootprintApproach` (`time_before_collision: 2.0`) projected the `1.11 m` footprint 2 s ahead and throttled `cmd_vel` on top of MPPI's own footprint collision checking, while `PolygonSlow` extended all the way behind the user (`x: -1.05 m`), cutting speed in half even when an obstacle had already passed beside/behind the robot.
      3. `PathAlignCritic` (`6.0`) and `TwirlingCritic` (`2.0`) resisted deviating/turning off the global path to dodge, while `PathFollowCritic` (`12.0`) and `vx_std: 0.15` / `ax_max: 0.5` were too weak to break away from `vx = 0` immediately.
      4. `failure_tolerance: 1.0` could abort `FollowPath` into `bt_navigator`'s `Spin` / `Wait 5.0s` recoveries during brief obstacle crossings.
    - **Fixes applied in `ros2_ws/src/house_simulation/config/nav2_params.yaml`:**
      - `local_costmap.inflation_layer`, `global_costmap.inflation_layer`, & `ObstaclesCritic`: reduced `inflation_radius` from `1.1` to `0.55`, raised `cost_scaling_factor` from `3.0` to `5.0`, and lowered `ObstaclesCritic.repulsion_weight` from `1.5` to `0.8` (retaining `critical_weight: 20.0`, `collision_cost: 10000.0`, and `consider_footprint: true`).
      - `MPPIController`: `time_steps: 50`, `batch_size: 2000`, `iteration_count: 1` (halves per-cycle compute), `vx_std: 0.20`, `wz_std: 0.5`, `ax_max: 0.8`, `ax_min: -1.0`, `PathFollowCritic.cost_weight: 20.0`, `PathAlignCritic.cost_weight: 3.0`, `TwirlingCritic.cost_weight: 0.5`.
      - `controller_server`: raised `failure_tolerance` (`1.0` → `3.0`) and `progress_checker.movement_time_allowance` (`10.0` → `15.0`) so brief obstacle crossings don't trigger `Wait 5.0s` recovery.
      - `collision_monitor`: disabled `FootprintApproach` (`enabled: false`) so MPPI handles lookahead dodging without double-throttling; trimmed `PolygonSlow` to `x: [-0.20, 0.35], y: ±0.22` so passing/behind obstacles do not halve forward escape speed.
      - `velocity_smoother`: raised `max_accel: [0.6, 0.0, 1.5]` and `max_decel: [-1.0, 0.0, -1.5]`.

---

### Step 4: Tune & Stress-Test Edge Cases in Simulation
- **Status:** `[ ] Pending`
- **Plan:**
  - Test realistic scenarios in `MO1_office_strip_moving/MO1_office_strip_moving.sdf` (`map:=.../mo1_office_strip.yaml initial_pose_x:=-11.5 initial_pose_y:=-2.0 initial_pose_yaw:=1.570796`):
    - **Perpendicular / angled crossings** (`mo_new`, `mo_new_2`, `mo_new_3`): verify smooth local dodging without the earlier startup delay or return-pass collisions.
    - **Head-on encounters (safe-stop scope):** verify RoboDog comes to a controlled stop via `PolygonStop` without reversing into the user (not expected to dynamically dodge fast head-on walkers).
    - **Doorway / temporary blockage:** verify `PolygonStop` does not false-trigger in `0.75 m` doorways and `bt_navigator` waits/recovers safely without getting stuck or reversing into the user.
  - Check AMCL localization stability when a person passes close to the LiDAR (`laser_max_range: 3.5`).
  - Run live `admittance:=true` check (from Step 5) to confirm a forward handle push cannot override `collision_monitor` `STOP`.
  - Adjust MPPI/costmap/BT parameters as needed and record any trade-offs.
- **Progress & Decisions (Why):**
  - **Scope decision on head-on obstacles:** Agreed to treat direct head-on encounters as **safe stop & wait** rather than dynamic dodging. `MPPIController` plans against the instantaneous `local_costmap` without obstacle velocity prediction, and RoboDog is forward-only (`vx_min: 0.0`) with comfort limits (`0.22 m/s`, `0.4 rad/s`, `0.55 m` minimum turning radius), so swerving around a fast head-on walker is neither kinematically reliable nor comfortable for the user behind the handle.
  - *(Simulation test results to be filled in as this step is completed.)*

---

### Step 5: Admittance Safety Guard (`admittance:=true` Compatibility)
- **Status:** `[x] Done`
- **Plan:**
  - Inspect `ros2_ws/src/robodog_control/robodog_control/admittance_node.py` and `collision_monitor_state` output from Nav2.
  - Add a safety guard so that when `collision_monitor` triggers a stop (e.g., person right in front of the robot), a forward handle pull cannot override the stop and drive the robot into the obstacle.
  - Add/update unit tests in `ros2_ws/src/robodog_control/test/` and verify with `navigation.launch.py world:=house_moving_obstacles.sdf admittance:=true`.
- **Progress & Decisions (Why):**
  - **Files changed:**
    - `ros2_ws/src/robodog_control/robodog_control/admittance.py`: Added `stop_active: bool = False` to `Admittance.update(...)`. When `stop_active=True`, it forces `v_nav = 0.0`, `w_nav = 0.0`, and clamps `f_hat = min(f_hat, 0.0)` before the backup check and admittance step.
    - `ros2_ws/src/robodog_control/robodog_control/admittance_node.py`: Added `collision_state_topic` parameter (default `/collision_monitor_state`, matching `collision_monitor.state_topic: "collision_monitor_state"` in `nav2_params.yaml`), subscribed to `nav2_msgs/msg/CollisionMonitorState`, tracked `self.collision_stop = (msg.action_type == CollisionMonitorState.STOP)`, and passed `stop_active=self.collision_stop` to `self.ctrl.update(...)`.
    - `ros2_ws/src/robodog_control/package.xml`: Added `<exec_depend>nav2_msgs</exec_depend>`.
    - `ros2_ws/src/robodog_control/test/test_dob_admittance.py`: Added 3 unit tests (`test_collision_stop_blocks_forward_push_when_stopped`, `test_collision_stop_halts_moving_robot_despite_forward_push`, `test_collision_stop_allows_backward_pull_without_reversing`).
  - **Why these decisions were made:**
    - **Clamping `f_hat <= 0.0` + rate-limited `a_stop` instead of instant zeroing:** When `collision_monitor` triggers `STOP` (`action_type == 1`), `v_nav` drops to `0` and `f_hat > 0` is blocked so a forward handle push cannot drive RoboDog into an obstacle or keep `v` elevated during deceleration, while keeping `a_stop = 0.75 m/s^2` prevents the motor speed loop from overshooting into a backward roll (`v < 0`) and still allows a backward handle pull (`f_hat < 0`) to brake even faster. Once `v` reaches `0`, `v_ceiling == 0` keeps `v == 0` regardless of forward push.
    - **Zeroing `v_nav, w_nav` inside `stop_active`:** Protects against 1-tick ordering differences between `/collision_monitor_state` and `/cmd_vel_nav_safe`, straight-line test mode (`v_nav_const >= 0`), or active Nav2 back-up commands if `PolygonStop` triggers.
    - **No timeout expiry on `self.collision_stop`:** Avoids clearing a `STOP` latch if `collision_monitor` only publishes on state changes; `self.collision_stop` clears when `collision_monitor` publishes a non-`STOP` state (e.g. `DO_NOTHING` or `SLOWDOWN`).
  - **Verification:**
    - `python3 -m py_compile ros2_ws/src/robodog_control/robodog_control/admittance_node.py` passed.
    - `colcon build --symlink-install --packages-select robodog_control` succeeded (`1.78s`).
    - `colcon test --packages-select robodog_control && colcon test-result --verbose` passed (`40 tests, 0 errors, 0 failures, 0 skipped`).
    - *(Live simulation verification with `admittance:=true` in RViz/Gazebo is left for the user alongside Step 4.)*

---

### Step 6: Realistic Scenario SDF & Report Evaluation Tooling
- **Status:** `[x] Done`
- **Plan:**
  - Create a dedicated scenario world (`MO1_realistic_moving.sdf`) alongside `MO1_office_strip_moving.sdf` (reusing the same static walls and `mo1_office_strip.yaml` map) so existing worlds and configs remain untouched.
  - Add a ROS 2 recording & plotting script (`eval_moving_obstacles.py`) to collect quantitative metrics (`duration_s`, `path_length_m`, `min_clearance_m`, `stop_activations`, `stop_time_s`, `slowdown_time_s`, `peak_v_mps`, `peak_w_rps`) and render static time-lapse + time-series report figures.
- **Progress & Decisions (Why):**
  - **Files added/changed:**
    - `ros2_ws/src/house_simulation/worlds/MO1_office_strip_moving/MO1_realistic_moving.sdf`: Copied static structure, physics (`0.001 s`), plugins, and `robodog` spawn `(-11.5, -2, 0.01, 0, 0, 1.570796)` from `MO1_office_strip_moving.sdf`, replacing the blind `0.5 m/s` sweepers with 4 realistic `0.25 m`-radius cylinder obstacles (`z = 0.61 m`) within `benchmark::MovingObjects`'s parameter bounds (`speed ∈ [0.3, 1.0] m/s`, `dwell ∈ [0, 30] s`):
      1. `mo_overtake` (`0.30 m/s`, stop-and-go walker `(-7.5, 0.0) [15 s] -> (-5.0, 0.0) [15 s] -> (-5.0, 2.5) [30 s]`) — tests smooth MPPI overtaking.
      2. `mo_parallel` (`0.40 m/s`, offset parallel lane `(1.0, 1.3) <-> (-8.0, 1.3)`) — tests non-panicking opposite-lane passing.
      3. `mo_crossing` (`0.30 m/s`, `(0.5, -3.0) -> (0.5, 3.0)` with `30 s` dwell) — tests early crossing avoidance without immediate return-pass ramming.
      4. `mo_blockage` (`0.35 m/s`, dwells `25 s` at `(5.2, 0.0)` then exits through the `1.2 m` north doorway to `(5.2, 3.2)` with `30 s` dwell) — tests `PolygonStop` wait-then-resume behavior.
    - `ros2_ws/src/house_simulation/scripts/eval_moving_obstacles.py`: Added `record` (subscribes to `/amcl_pose`, `/odom`, `/cmd_vel`, `/collision_monitor_state`, `/plan`, `/scan` and masks static walls using `--map`) and `plot` (computes summary metrics and renders a 2-panel PNG with time-stamped `1.11 m x 0.41 m` footprint snapshots and synchronized `v(t)`, `w(t)`, `d_min(t)`, and `STOP`/`SLOWDOWN` bands).
    - `ros2_ws/src/house_simulation/CMakeLists.txt`: Added `scripts/eval_moving_obstacles.py` to `install(PROGRAMS ...)`.
  - **Why these decisions were made:**
    - Reused `SC4_structure` and `robodog` spawn from `MO1_office_strip_moving.sdf` so `mo1_office_strip.yaml` and `navigation.launch.py` args work unchanged without regenerating maps or touching `nav2_params.yaml`.
    - Masked static walls in `eval_moving_obstacles.py` via `mo1_office_strip.yaml` rather than requiring a new `ros_gz_bridge` entry for `/benchmark/moving_objects/pose`, keeping `house.launch.py` untouched.
  - **Post-Step-6 Trial 1 Over-Adjustment Tuning:**
    - **Observed issue:** In `MO1_trial1_overtake.sdf` (`trial1_hallway.yaml`), RoboDog swung wider toward the opposite hallway wall than necessary when overtaking `mo_overtake`.
    - **Fix in `ros2_ws/src/house_simulation/config/nav2_params.yaml` (moderate adjustment to avoid overtightening):** Raised `PathAlignCritic.cost_weight` (`3.0` → `7.0`), `TwirlingCritic.cost_weight` (`0.5` → `2.5`), and lowered `wz_std` (`0.5` → `0.35`) so MPPI stays closer to the global path and takes tighter passing arcs without slowing down near walls (`TwirlingCritic: 10.0` was previously too stiff).
  - **Post-Step-6 Smoothness Rollback (undoing aggressive post-Step-3 reactivity bumps):**
    - **Observed issue:** RoboDog still felt overly reactive, swinging the rear user box back and forth during path adjustments.
    - **Root cause:** The post-Step-3 responsiveness/reactivity tuning (`az_max: 1.5`, `velocity_smoother` angular accel `1.5 rad/s^2`, `time_steps: 50`, `ax_max: 0.8`) had been tuned to dodge the old `0.5 m/s` ramming obstacles, causing jerky, last-second yaw reversals in realistic scenarios.
    - **Fix in `ros2_ws/src/house_simulation/config/nav2_params.yaml`:** Rolled back `velocity_smoother` to `max_accel: [0.3, 0.0, 0.5]`, `max_decel: [-0.6, 0.0, -0.5]` (matching its `0.5 rad/s^2` comfort comment), and smoothed `MPPIController` (`time_steps: 50 -> 70`, `az_max: 1.5 -> 0.5`, `ax_max: 0.8 -> 0.4`, `ax_min: -1.0 -> -0.6`, `wz_std: 0.35 -> 0.25`, `vx_std: 0.20 -> 0.15`, `PathFollowCritic: 20.0 -> 14.0`, `PathAlignCritic: 7.0 -> 8.0`, `TwirlingCritic: 2.5 -> 3.0`).
  - **Post-Step-6 Clearance Margin Adjustment:**
    - **Observed issue:** Smoothness was good, but RoboDog passed slightly too close to `mo_overtake`.
    - **Fix in `ros2_ws/src/house_simulation/config/nav2_params.yaml` (`ObstaclesCritic` & `local_costmap.inflation_layer`):** Increased `repulsion_weight` (`0.8` → `3.0`), `collision_margin_distance` (`0.05` → `0.15` m), `inflation_radius` (`0.55` → `0.75` m), and softened `cost_scaling_factor` (`5.0` → `2.5`) on both `ObstaclesCritic` and `local_costmap.inflation_layer` so the inflated costmap gradient pushes RoboDog out earlier while keeping all smoothness settings intact.
  - **Standalone Trial 1 Hallway World & `global_costmap` Fix:**
    - **Files added:** `ros2_ws/src/house_simulation/worlds/MO1_office_strip_moving/MO1_trial1_overtake.sdf` (clean `16.0 m × 3.0 m` hallway, `0.20 m` thick / `2.0 m` tall walls, `robodog` at `(-6.0, 0.0, yaw=0.0)`, `mo_overtake` at `y = -0.5` → `-1.0` closer to the south wall) and matching map `ros2_ws/src/house_simulation/maps/trial1_hallway.yaml`/`.pgm` (`368x108` cells @ `0.05 m`, `4` walls). Splitting into per-scenario `.sdf` files avoids staging and isolates each test case.
    - **`global_costmap.inflation_layer` fix:** Restored `global_costmap.inflation_layer` to `inflation_radius: 1.1`, `cost_scaling_factor: 3.0` (`SmacPlannerHybrid` requires `>= 1.02 m` circumscribed radius for optimized non-circular collision checking) while keeping `local_costmap` at `0.75` / `2.5`.
    - **Verification:** Tested `MO1_trial1_overtake.sdf` (`trial1_hallway.yaml`) in Gazebo + RViz; user confirmed the hallway overtaking test looks good (smooth path adjustments with comfortable obstacle clearance).
  - **Next Standalone Scenarios to Build (Remaining):**
    - [ ] **`MO1_trial2_parallel.sdf`** (standalone `16.0 m × 3.0 m` hallway, can reuse `trial1_hallway.yaml`): `robodog` in south lane (`(-6.0, -0.5, yaw=0.0)`), goal `(6.0, -0.5)`; `mo_parallel` (`0.40 m/s`, `dwell = 5.0 s`) walking opposite in north lane `y = +0.9` (`(6.0, 0.9) <-> (-6.0, 0.9)`).
    - [ ] **`MO1_trial3_crossing.sdf`** (standalone open room, e.g., `16.0 m × 10.0 m`, + generated `.yaml`/`.pgm` map): `robodog` at `(-6.0, 0.0, yaw=0.0)`, goal `(5.0, 0.0)`; `mo_crossing` (`0.30 m/s`) crossing `x = -1.5, y = -3.5 -> +3.5` (`dwell = 30.0 s`).
    - [ ] **`MO1_trial4_blockage.sdf`** (standalone `16.0 m × 3.0 m` hallway with a `1.2 m` north doorway + side alcove + generated `.yaml`/`.pgm` map): `robodog` at `(-6.0, 0.0, yaw=0.0)`, goal `(6.0, 0.0)`; `mo_blockage` (`0.35 m/s`) dwelling `25 s` at `(0.0, 0.0)` in the hallway then exiting through the doorway to `(0.0, 3.0)` (`dwell = 30.0 s`).
