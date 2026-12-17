# Moving Obstacles & Local Avoidance Plan (Tier 1 → Tier 2)

## Instructions for Next Agent (Gemini)

Before making any changes, follow this workflow:

1. **Examine the repository first**: Read [README.md](README.md) and inspect the relevant files in `ros2_ws/src/house_simulation/` (especially `launch/house.launch.py`, `launch/navigation.launch.py`, `config/nav2_params.yaml`, `models/robodog/model.sdf`, `worlds/house.sdf`) and `ros2_ws/src/robodog_control/` (`robodog_control/admittance_node.py`, `config/motor_params.yaml`). Understand how the torque-actuated motor model, `gpu_lidar`, asymmetric robot+handle+user footprint, `DUBIN` forward-only planning, `collision_monitor`, and `admittance` mode fit together.
2. **Understand the goal**: We are adding moving obstacles (simulated people) to the house environment and upgrading Nav2's local navigation from **Tier 1** (stop & global replan) to **Tier 2** (smooth local dodging using `MPPIController` + proper `collision_monitor` safety zones + admittance safety gating if `admittance:=true`).
3. **Work one step at a time**: Confirm with the user which step to execute next (steps may be adjusted or reordered as we learn from simulation tests).
4. **Document progress AND reasoning (critical)**: After completing or updating any step, **edit this file** under that step's **Progress & Decisions** section to record:
   - What files were changed and what was tested/verified (exact commands and observed results).
   - **Why each decision was made** (e.g., why a particular plugin, parameter value, footprint shape, or critic weight was chosen, what alternatives were rejected, and what trade-offs or failure modes were observed in simulation).

---

## Overall Goal

Enable the RoboDog guide-robot simulation to:
1. Spawn and move simulated people reliably in Gazebo Sim (`gz sim`) so they are visible to the 2D `gpu_lidar` (`z ≈ 0.121 m` above `base_link`).
2. Detect, clear, and stop safely for moving people via `collision_monitor` and costmaps.
3. Smoothly steer around moving people locally using `MPPIController` while respecting the asymmetric **robot + handle + user** footprint (~1.11 m long, ~0.41 m wide), no-reversing / no-in-place-pivoting constraints, comfort velocity/acceleration limits (`0.22 m/s`, `0.4 rad/s`), and narrow `0.75 m` doorways.
4. Ensure `admittance:=true` mode cannot override a `collision_monitor` emergency stop.

---

## Implementation Steps

### Step 1: Add Moving People to the Gazebo World
- **Status:** `[x] Done`
- **Plan:**
  - Create a new world file (e.g., `ros2_ws/src/house_simulation/worlds/house_moving_obstacles.sdf`) copied from `worlds/house.sdf` so the baseline static world stays intact.
  - Add 1–3 moving person `<model>`s (with both `<visual>` and `<collision>` geometry intersecting `z = 0.121 m` so `gpu_lidar` sees them reliably) driven by Gazebo's `gz::sim::systems::TrajectoryFollower` (or `<actor>`s if collision geometry is verified).
  - Verify in `house.launch.py` (`world:=house_moving_obstacles.sdf`) and RViz that `/scan` cleanly sees the moving obstacles and `local_costmap` marks and raytraces them clear.
- **Progress & Decisions (Why):**
  - **World selection (`MO1_office_strip_moving.sdf` instead of `house.sdf`)**: Chose to integrate the larger `MO1_office_strip_moving` office-strip world (`ros2_ws/src/house_simulation/worlds/MO1_office_strip_moving/MO1_office_strip_moving.sdf`) rather than adding people to `house.sdf`, because `house.sdf` has tight rooms/hallways that leave little room for multi-obstacle dodging. The new world includes 6 moving `<model>`s (`mo_new`, `mo_00`..`mo_04`) driven by `benchmark::MovingObjects` (`plugins/lib/libbenchmark-moving-objects-system.so`), each `1.20 m` tall centered at `z = 0.61 m` so they intersect `gpu_lidar` at `z ≈ 0.121 m`.
  - **Files changed/added**:
    - `ros2_ws/src/house_simulation/worlds/MO1_office_strip_moving/MO1_office_strip_moving.sdf`: Set `<world name="house">`, `<max_step_size>0.001</max_step_size>` and `<real_time_update_rate>1000</real_time_update_rate>`, added `gz::sim::systems::ApplyLinkWrench`, and spawned `model://robodog` at `(-11.5, 1, 0.01, 0, 0, 1.570796)`.
    - `ros2_ws/src/house_simulation/launch/house.launch.py`: Appended `/home/ryan/RoboDog/plugins/lib` to `GZ_SIM_SYSTEM_PLUGIN_PATH` so Gazebo loads `libbenchmark-moving-objects-system.so`.
    - `ros2_ws/src/house_simulation/launch/navigation.launch.py`: Added `initial_pose_x` (default `-3.1`), `initial_pose_y` (default `3.45`), and `initial_pose_yaw` (default `0.0`) launch args via `RewrittenYaml`.
    - `ros2_ws/src/house_simulation/maps/mo1_office_strip.yaml` & `.pgm`: Generated static 2D map (`564x316` cells @ `0.05 m`, 18 walls) using `python3 ros2_ws/src/house_simulation/scripts/generate_map_from_sdf.py ... --seed -12 -1 --skip ground_plane robodog mo_new mo_00 mo_01 mo_02 mo_03 mo_04`.
  - **Why these decisions were made**:
    - Kept `<world name="house">` and added `ApplyLinkWrench` so `house.launch.py`'s `/world/house/wrench/...` bridge topics work unchanged.
    - Matched `house.sdf`'s `0.001 s` physics step (`1000 Hz` update rate) instead of the world's original `0.01 s` step to keep RoboDog's torque-actuated wheel joints and damping stable.
    - Passed AMCL `initial_pose` via `navigation.launch.py` args rather than editing `nav2_params.yaml` so `house.sdf` remains 100% backwards-compatible.
    - **Observed failure mode & fix on spawn pose**: Initial spawn at `(-12, -1, yaw=0)` caused Nav2 goals to fail immediately without moving, because the `1.017 m` rear user footprint reached `x = -13.017 m` inside the west wall `outer_w_00` (`x = -13.0`, inner face `-12.90`), and `SmacPlannerHybrid` (`DUBIN`) / RPP (`allow_reversing: false`) cannot reverse/pivot out of a lethal start cell. Moving spawn to `(-11.5, 1, yaw=1.570796)` (facing `+y`) cleared the wall and inflation zone.
  - **Verification**:
    - `colcon build --symlink-install --packages-select house_simulation` succeeded.
    - Tested `ros2 launch house_simulation navigation.launch.py world:=MO1_office_strip_moving/MO1_office_strip_moving.sdf map:=/home/ryan/RoboDog/ros2_ws/src/house_simulation/maps/mo1_office_strip.yaml initial_pose_x:=-11.5 initial_pose_y:=1.0 initial_pose_yaw:=1.570796`: RoboDog spawned cleanly, `/scan` tracked the moving obstacles in `local_costmap`, and navigation goals executed.

---

### Step 2: Fix `collision_monitor` Polygons & Costmap Sensor/Update Rates (Tier 1 Baseline)
- **Status:** `[ ] Pending`
- **Plan:**
  - In `ros2_ws/src/house_simulation/config/nav2_params.yaml`:
    - Resize `PolygonStop` and `PolygonSlow` in `collision_monitor` so they reflect the actual robot+handle+user footprint and forward braking margin (currently `0.1 m`, which is smaller than the robot base).
    - Check `min_points` in `collision_monitor` (lower if needed so narrow leg returns at `z ≈ 0.12 m` aren't ignored).
    - Increase `obstacle_max_range` / `raytrace_max_range` from `2.5 / 3.0` toward `3.5` (matching the LDS LiDAR's `3.5 m` max range).
    - Increase `local_costmap` `update_frequency` (`5.0` → `10.0` Hz to match the 10 Hz `/scan`) and `global_costmap` `update_frequency` (`1.0` → `2.0–3.0` Hz).
  - Test `navigation.launch.py world:=house_moving_obstacles.sdf` to establish a reliable Tier 1 baseline (clean stop + global replan).
- **Progress & Decisions (Why):**
  - *(To be filled in as this step is completed.)*

---

### Step 3: Switch Local Controller from RPP to `MPPIController` (Tier 2 Local Dodging)
- **Status:** `[ ] Pending`
- **Plan:**
  - Verify `ros-jazzy-nav2-mppi-controller` is installed in the environment.
  - Replace `RegulatedPurePursuitController` in `controller_server` (`FollowPath`) in `nav2_params.yaml` with `nav2_mppi_controller::MPPIController`.
  - Configure MPPI for RoboDog's constraints:
    - Forward-only (`vx_min: 0.0`, `vx_max: 0.22`), `wz_max: 0.4`, no lateral motion (`vy_max: 0.0`), `model_dt` aligned with `controller_frequency`.
    - Enable polygon footprint collision checking (`consider_footprint: true` in `ObstaclesCritic`).
    - Tune critics (`GoalCritic`, `GoalAngleCritic`, `PathAlignCritic`, `PathFollowCritic`, `PathAngleCritic`, `ObstaclesCritic`, `PreferForwardCritic`, `TwirlingCritic`) so the robot dodges moving people smoothly without clipping `0.75 m` doorways or oscillating.
- **Progress & Decisions (Why):**
  - *(To be filled in as this step is completed.)*

---

### Step 4: Tune & Stress-Test Edge Cases in Simulation
- **Status:** `[ ] Pending`
- **Plan:**
  - Test multiple scenarios in `house_moving_obstacles.sdf`:
    - Head-on crossing in a hallway/room.
    - Person walking perpendicular across the robot's path.
    - Person temporarily blocking a doorway (verify safe waiting/recovery without getting stuck or reversing into the user).
  - Check AMCL localization stability when a person passes close to the LiDAR (`laser_max_range: 3.5`).
  - Adjust MPPI/costmap/BT parameters as needed and record any trade-offs.
- **Progress & Decisions (Why):**
  - *(To be filled in as this step is completed.)*

---

### Step 5: Admittance Safety Guard (`admittance:=true` Compatibility)
- **Status:** `[ ] Pending`
- **Plan:**
  - Inspect `ros2_ws/src/robodog_control/robodog_control/admittance_node.py` and `collision_monitor_state` output from Nav2.
  - Add a safety guard so that when `collision_monitor` triggers a stop (e.g., person right in front of the robot), a forward handle pull cannot override the stop and drive the robot into the obstacle.
  - Add/update unit tests in `ros2_ws/src/robodog_control/test/` and verify with `navigation.launch.py world:=house_moving_obstacles.sdf admittance:=true`.
- **Progress & Decisions (Why):**
  - *(To be filled in as this step is completed.)*
