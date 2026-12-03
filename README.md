# RoboDog

## Setup Instructions

1. Clone the repository

2. Install dependencies and initialize rosdep if necessary

```
cd RoboDog/ros2_ws

sudo apt update

sudo apt install -y \
    python3-colcon-common-extensions \
    python3-rosdep \
    build-essential \
    ros-jazzy-ros-gz \
    ros-jazzy-turtlebot3* \
    ros-jazzy-cartographer \
    ros-jazzy-cartographer-ros \
    ros-jazzy-navigation2 \
    ros-jazzy-nav2-bringup

if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then
    sudo rosdep init
fi

rosdep update
```

3. Install package dependencies
```
cd ~/RoboDog/ros2_ws

source /opt/ros/jazzy/setup.bash

rosdep install --from-paths src \
    --ignore-src \
    --rosdistro jazzy \
    -r -y
```
4. Build the workspace
```
colcon build --symlink-install
```
5. Configure the environment

Run these commands in each new terminal, or add them to your ~/.bashrc to configure them automatically:
```
source /opt/ros/jazzy/setup.bash
source ~/RoboDog/ros2_ws/install/setup.bash

export TURTLEBOT3_MODEL=waffle

export GZ_SIM_RESOURCE_PATH="/opt/ros/jazzy/share/turtlebot3_gazebo/models${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
```



## Running SLAM

1. Terminal 1 — Gazebo
```
source /opt/ros/jazzy/setup.bash
source ~/RoboDog/ros2_ws/install/setup.bash
export TURTLEBOT3_MODEL=waffle

ros2 launch house_simulation house.launch.py
```
2. Terminal 2 — EKF
```
source /opt/ros/jazzy/setup.bash
source ~/RoboDog/ros2_ws/install/setup.bash

ros2 run robot_localization ekf_node --ros-args --params-file ~/RoboDog/ros2_ws/src/house_simulation/config/ekf.yaml
```
3. Terminal 3 — Cartographer
```
source /opt/ros/jazzy/setup.bash
source ~/RoboDog/ros2_ws/install/setup.bash

ros2 launch turtlebot3_cartographer cartographer.launch.py use_sim_time:=True
```
4. Terminal 4 — Keyboard teleoperation
```
source /opt/ros/jazzy/setup.bash

ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

## Motor model (branch `motor-model`)

The robot is now `model://robodog` (in `house_simulation/models/robodog`): the TurtleBot3 Waffle
with the kinematic `DiffDrive` plugin replaced by torque-actuated wheels (`ApplyJointForce`).
Teleop and SLAM work the same way as before; the launch file starts two extra nodes:

| Node | In | Out |
|---|---|---|
| `motor_driver` | `/cmd_vel`, `/joint_states` | wheel torques → Gazebo, `/motor_state` |
| `wheel_odometry` | `/joint_states` | `/odom` (encoder odometry, replaces DiffDrive's) |

`/motor_state` (`Float64MultiArray`), per wheel, left then right:
`[voltage_V, current_A, speed_rad_s, torque_Nm, speed_ref_rad_s]`. This is the input for the
handle-force disturbance observer.

Motor = DYNAMIXEL XM430-W210 @ 12 V (stall 3.0 N·m / 2.3 A, 77 rpm no-load). The back-EMF term
is applied by the physics engine as wheel-joint `<damping>` (0.372 N·m·s/rad), not by the node.
See `robodog_control/dc_motor.py` for why. **If you change the motor parameters, update that
damping value too**; `motor_driver` logs the required value at startup.

Offline tests (no ROS needed): `cd ros2_ws/src/robodog_control && python3 -m pytest test -q`

Watch it live: `ros2 topic echo /motor_state` while driving with teleop.

## Handle and test pulls

The robot is ballasted to **35 lb** (15.9 kg) and has an orange guide handle that leans
back 60° from the floor, with its grip 0.75 m up and 0.56 m behind the axle. The handle is visual only (no collision, no mass) and hidden from the
LiDAR, so it can't show up as an obstacle.

`handle_pull` applies a scripted force at the grip through Gazebo's `ApplyLinkWrench`
and publishes what it applied on `/handle_force_true` (`WrenchStamped`, base_link frame:
force at the grip, torque about the base origin). That's the ground truth for the
handle-force observer.

```
# sim (or navigation.launch.py) running, then in another terminal:
ros2 launch robodog_control handle_pull.launch.py profile:=step magnitude:=5.0
```

| profile | what it does | knobs |
|---|---|---|
| `step` | 0 → `magnitude`, hold, release | `angle_deg` |
| `ramp` | linear rise to `magnitude` | `ramp_time` |
| `sine` | 0 ↔ `magnitude` | `freq_hz` |
| `ou` | random pull (Ornstein-Uhlenbeck) around `magnitude`, ±45° around straight back | `seed` |

Every profile waits `t_start` (2 s) and releases after `duration` (10 s); `duration:=0`
never releases. `angle_deg` is measured from straight back, + = robot's left. Pulls are
capped at 15 N: the robot tips over at about 23 N pulled straight back (13 N forward).
Ctrl-C clears the force.

## Handle-force control (DOB + admittance)

The handle pull is applied as the equivalent load torque on each wheel joint
(`handle_pull` default `inject:=wheels`). Gazebo's link-wrench path acts ~19x too
strong on this model (wheel/ground contact transmits ~5 % of wheel torque), so
it is not used. `/motor_state` never contains the load: the observer has to find
it in current and wheel speed, like on hardware.

| Node | In | Out |
|---|---|---|
| `dob` | `/motor_state` | `/handle_force_est` (`WrenchStamped`, same convention as `/handle_force_true`) |
| `admittance` | Nav2 on `/cmd_vel_nav_safe` (or a fixed speed), `/handle_force_est` | `/cmd_vel`, `/admittance_state` |

Math: `robodog_control/dob.py` and `admittance.py` (pure Python, tested in
`test/test_dob_admittance.py`). Parameters: `config/motor_params.yaml`
(`dob:` J, b, g and `admittance:` M, B, deadband). **Identify J and b** from
no-pull driving bags with `tools/analyze_bags.py` (runs without ROS:
`pip install rosbags numpy matplotlib`).

```
# straight-line test (sim from house.launch.py running): drive 0.15 m/s, 5 N pull at t=3 s
ros2 launch robodog_control admittance_test.launch.py magnitude:=5.0
# put the robot back at the spawn between runs (3 m of clear floor ahead)
gz service -s /world/house/set_pose --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean \
  --timeout 2000 --req 'name: "robodog", position: {x: -3.1, y: 3.45, z: 0.01}, orientation: {w: 1}'

# with Nav2: the collision monitor feeds the admittance node instead of the motors
ros2 launch house_simulation navigation.launch.py admittance:=true
ros2 launch robodog_control handle_pull.launch.py profile:=step magnitude:=6.0   # while driving

# record anything: tools/rec.sh NAME SECONDS -- command ...
tools/rec.sh adm_step5 16 -- ros2 launch robodog_control admittance_test.launch.py
```

## Autonomous Navigation (Nav2 + AMCL)

The robot localizes with AMCL (2D LiDAR) against a global map of the empty
floor plan and plans/drives with Nav2. One launch file starts everything:
Gazebo + bridge, the EKF, map server, AMCL, Nav2 and RViz.

```
source /opt/ros/jazzy/setup.bash
source ~/RoboDog/ros2_ws/install/setup.bash
export TURTLEBOT3_MODEL=waffle

ros2 launch house_simulation navigation.launch.py
```

AMCL starts at the robot's spawn pose in `house.sdf` (-3.1, 3.45), so no manual
"2D Pose Estimate" is needed. Use **Nav2 Goal** in RViz to send the robot somewhere.

Launch arguments:
- `gui:=false`: run Gazebo without its window (server only)
- `rviz:=false`: don't open RViz
- `map:=<path/to/map.yaml>`: use a different global map
- `params_file:=<path/to/nav2_params.yaml>`: use different Nav2 parameters

TF chain: `map → odom` (AMCL) → `base_footprint` (EKF) → robot links (robot_state_publisher).

### Global map

`maps/house.yaml` / `house.pgm` are generated directly from the wall geometry in
`worlds/house.sdf` (map frame = Gazebo world frame). If you change the walls, regenerate it:

```
cd ~/RoboDog/ros2_ws/src/house_simulation
python3 scripts/generate_map_from_sdf.py worlds/house.sdf maps/house --seed -3.1 3.45
cd ~/RoboDog/ros2_ws && colcon build --symlink-install
```

`--seed` must be a point inside the building; the reachable interior is marked free
and everything outside is unknown.
