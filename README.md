# Rosmaster R2 Simulation

![ROS 2 Humble](https://img.shields.io/badge/ROS%202-Humble-22314E?logo=ros)
![Gazebo Fortress](https://img.shields.io/badge/Gazebo-Fortress-orange)
![Ubuntu 22.04](https://img.shields.io/badge/Ubuntu-22.04-E95420?logo=ubuntu&logoColor=white)
[![License: GPL-3.0](https://img.shields.io/badge/License-GPL--3.0-blue)](LICENSE)

A Gazebo simulation of the Yahboom **Rosmaster R2**, a small Ackermann-steering (car-like) robot, for ROS 2 Humble. It uses the same topics, frames and TF tree as the real robot, so you can develop mapping and navigation code without the hardware.

<!-- DEMO: record the R2 driving in office_room, save it as docs/media/demo.gif, then uncomment:
![The simulated R2 driving in the office_room world](docs/media/demo.gif)
-->

## Features

- **Car-like drive:** `/cmd_vel` in, real Ackermann steering geometry out, with a steering rate limit like a servo's.
- **Simulated sensors:** lidar (YDLIDAR 4ROS), IMU and RGB-D camera (Orbbec Astra Plus).
- **Matches the real robot's interface:** the robot's own Madgwick filter and EKF configs run against the simulation, changing only `use_sim_time`.
- **Three worlds:** an empty world, a test room with obstacles, and a copy of a real 5 × 3 m office.
- **Runs headless:** on an Ubuntu PC, or on the Jetson Orin NX itself.
- **Checked:** scripts compare the simulation with ground truth, and the geometry has unit tests.

## Quick start

### 1. Install the requirements

You need Ubuntu 22.04 and [ROS 2 Humble](https://docs.ros.org/en/humble/Installation.html), then:

```bash
sudo apt install ros-humble-ros-gz ros-humble-xacro \
  ros-humble-robot-state-publisher ros-humble-teleop-twist-keyboard
```

You also need Yahboom's `yahboomcar_description` package, built in a workspace. It holds the robot's meshes and comes with the robot's software. It has no licence file, so it is not copied into this repo.

### 2. Build

```bash
git clone https://github.com/NotAScratch/rosmaster-r2-sim.git
cd rosmaster-r2-sim

source /opt/ros/humble/setup.bash
source ~/yahboomcar_ros2_ws/yahboomcar_ws/install/setup.bash   # your Yahboom workspace
colcon build --symlink-install
source install/setup.bash
```

### 3. Launch

```bash
export ROS_DOMAIN_ID=77 IGN_PARTITION=r2sim   # keeps the simulation away from a real robot
ros2 launch rosmaster_r2_sim sim.launch.py world:=office_room
```

### 4. Drive

In a second terminal:

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=77
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

The R2 steers like a car, so it cannot turn on the spot. Like the real driver, it keeps following the last command until you send a stop.

## Launch options

| Argument | Default | What it does |
|----------|---------|--------------|
| `world` | `empty` | `empty`, `test_room`, `office_room`, or a path to an `.sdf` file |
| `headless` | `false` | Run without the Gazebo window |
| `camera` | `true` | Simulate the depth camera; turn it off to run faster |
| `localization` | `false` | Run the real robot's Madgwick filter and EKF |
| `publish_odom_tf` | `false` | Publish `odom → base_footprint` from wheel odometry; not with `localization` |
| `x`, `y`, `yaw` | `0.0` | Start pose |
| `test_actuators` | `false` | Command the joints directly, for `phase1_check.py` |

`localization:=true` also needs `imu_filter_madgwick`, `yahboomcar_bringup` and Yahboom's build of `robot_localization`, which contains `ekf_x1_x3.yaml`. Source that workspace before the build step:

```bash
source ~/yahboomcar_ros2_ws/software/library_ws/install/setup.bash
```

## Topics

| Topic | Type | Notes |
|-------|------|-------|
| `/cmd_vel` | `geometry_msgs/Twist` | Input: speed and yaw rate |
| `/odom_raw` | `nav_msgs/Odometry` | Wheel odometry |
| `/vel_raw` | `geometry_msgs/Twist` | Measured speed, steering angle (degrees) and yaw rate |
| `/scan` | `sensor_msgs/LaserScan` | Front 180°, like the real robot's config |
| `/imu/data_raw` | `sensor_msgs/Imu` | Raw IMU |
| `/camera/color/image_raw` | `sensor_msgs/Image` | Colour image |
| `/camera/depth/image_raw` | `sensor_msgs/Image` | Depth image |
| `/camera/depth/points` | `sensor_msgs/PointCloud2` | Point cloud |
| `/joint_states` | `sensor_msgs/JointState` | Wheels and steering |
| `/ground_truth/odom` | `nav_msgs/Odometry` | True pose, simulation only |
| `/imu/data`, `/odom` | `sensor_msgs/Imu`, `nav_msgs/Odometry` | Filtered, only with `localization:=true` |

TF: `odom → base_footprint → base_link → laser / imu_link / camera_link`. The `odom` transform needs `localization` or `publish_odom_tf`.

## How close is it to the real robot?

With the robot's own filter and EKF configs running in the simulation, all 16 parity checks pass:

| Compared with ground truth | Error |
|----------------------------|-------|
| EKF distance | +0.9% |
| EKF turning | +2.8% |

These figures compare the EKF with the simulator's ground truth, not with the physical robot. Steering speed and IMU noise are still estimates. The checks also showed that the stock EKF config fuses two absolute yaw sources, which makes the `/odom` heading zig-zag. Details are in the [parity write-up](docs/research/04-phase4-parity.md).

## Tests

```bash
python3 -m pytest rosmaster_r2_sim/test        # unit tests, no ROS needed
```

With the simulation running, use `ros2 run rosmaster_r2_sim <script>`:

| Script | Checks | Launch with |
|--------|--------|-------------|
| `phase1_check.py` | Robot model | `test_actuators:=true` |
| `phase2_check.py` | Drive | defaults |
| `phase3_check.py` | Sensors | `world:=test_room` |
| `phase4_check.py` | Parity | `localization:=true` |
| `office_room_check.py` | Lidar against the room | `world:=office_room`, then again with `yaw:=3.14159` |

`phase4_check.py --passive` runs on the real robot.

## Tested with

| Item | Version |
|------|---------|
| OS | Ubuntu 22.04 (Jetson Linux R36.4.3 on the robot) |
| ROS 2 | Humble |
| Simulator | Gazebo Fortress (gz-sim 6.18) |
| Robot computer | Jetson Orin NX 8 GB (Super) |

## Roadmap

- [x] **Research:** the real robot's software and model ([survey](docs/research/00-system-survey.md))
- [x] **Model:** simulation-ready robot model ([write-up](docs/research/01-phase1-model.md))
- [x] **Drive:** Ackermann steering and odometry ([write-up](docs/research/02-phase2-drive.md))
- [x] **Sensors:** lidar, IMU and depth camera ([write-up](docs/research/03-phase3-sensors.md))
- [x] **Parity:** the real topics, TF tree and EKF config ([write-up](docs/research/04-phase4-parity.md))
- [ ] **SLAM and Nav2:** `slam_toolbox` and Nav2 in simulation, then the same launch files on the robot

## Contributing

Have an R2? Measurements of the real steering speed and IMU noise would help most. Bug reports and pull requests are welcome in [Issues](https://github.com/NotAScratch/rosmaster-r2-sim/issues).

If this saves you some time, a star helps other R2 owners find it.

## Related

[Autonomous-Mapping-and-Navigation](https://github.com/NotAScratch/Autonomous-Mapping-and-Navigation): SLAM and navigation for the same robot.

## Licence

[GPL-3.0](LICENSE). The meshes and base model belong to Yahboom's `yahboomcar_description` package and are not included here.
