# Hardware and sensor inputs

The navigation system consumes ROS 2 sensor data and TF. Start the hardware
drivers on their assigned host before starting mapping or navigation.
Prepare the [host environment](environment.md) in each manual terminal
and check [Ethernet connectivity](network.md) for a distributed deployment.

## Connect a generic mobile base

Use the drivers supplied with the robot. For LiDAR navigation, provide:

| Input or output | What to provide |
|---|---|
| Odometry | A `nav_msgs/msg/Odometry` stream and an `odom`-to-base transform consistent with it |
| LiDAR | A `sensor_msgs/msg/LaserScan` stream and the transform connecting its frame to the robot base |
| Velocity commands | A base controller connected to the common `/cmd_vel_mux` output, with a compatible command type |
| RGB-D for camera-based profiles | Color, aligned depth, CameraInfo and the camera mounting transform required by the perception pipeline |

Select `platform:=generic`. Supply `odom_topic` and `scan_topic` when using
custom topic names. Configure the base frame, footprint and motion limits
for the physical robot. See [mapping and navigation](navigation.md).

## Start the reference G1 hardware

The reference G1 uses ROS 2 Foxy. From its onboard terminal:

```bash
cd ~/g1_ws
bash scripts/launch_g1_hardware.sh hardware livox dogc
```

The first selector chooses the LiDAR source. The second chooses odometry.
Calling `hardware` without selectors uses `livox dogc`.

| LiDAR selector | Input |
|---|---|
| `livox` | Livox MID-360 cloud. The reference script starts the Livox driver and selects `/livox/imu`. |
| `unitree` | Internal Unitree cloud. The reference script selects `/utlidar/imu_livox_mid360`. |

The supplied script also enables the RealSense pipeline and its mounting
TF. In the reference script, `run_mola_lidar_odometry` and
`enable_dog_odom_calibration` are both set to `true` for every odometry
selection. Selecting an odometry source chooses the stream routed to
navigation. Use the manual launch below to control which producers run.

A stationary perception, goal or speech test can run with locomotion
stopped. For a physical navigation trial, start one backend using the
[G1 locomotion guide](locomotion.md).

## Select a G1 odometry source

| Selector | Input to the selector | Producer or trial notes |
|---|---|---|
| `dog` | `/dog_odom_2d` | Baseline planar DOG odometry |
| `dogc` | `/odom_dog_calibrated` | Calibrated DOG used in the project trials to correct underestimated longitudinal velocity |
| `unitree` | `/odom_unitree` | Unitree mode-state odometry from `rt/odommodestate`. Observed with LOCO. The project did not observe this stream with its custom policy. |
| `aocf` | `/odom_aocf` | Requires the configured adaptive DOG producer for longitudinal, lateral and yaw-rate correction |
| `mola` | `/odom_mola_nav` | Requires configured MOLA odometry and its navigation adapter |
| `dogekf` | `/odom_dog_ekf` | Requires a running DOG EKF. A physical trial recipe is pending. |

The reference navigation interface is `/odom` with `odom → base_footprint`.
For externally started producers, verify samples on the selected input
and on `/odom`. In particular, starting MOLA and publishing its adapted
`/odom_mola_nav` output are separate steps.

## Manual G1 launch for LiDAR-only operation

Use this example for profile A with the reference Livox and calibrated DOG
configuration. It starts the robot core and LiDAR pipeline, with explicit
settings for the camera and MOLA. Source the Livox overlay before the
project overlay.

```bash
cd ~/g1_ws
source ~/ros2_ws/install/setup.bash
source install/setup.bash

ros2 launch rl_sar hardware.launch.py \
  network_interface:=eth0 \
  run_robot_core:=true \
  odom_source:=dogc enable_dog_odom_calibration:=true \
  imu_input_topic:=/livox/imu \
  run_lidar_pipeline:=true \
  lidar_source:=livox enable_livox_driver:=true \
  run_mola_lidar_odometry:=false \
  scan_target_frame:=base_footprint \
  scan_min_height:=-0.53 scan_max_height:=0.72 \
  run_realsense_pipeline:=false \
  enable_realsense:=false enable_realsense_tf:=false
```

If an external Livox driver already publishes the cloud, set
`enable_livox_driver:=false`. The reference scan projection keeps points
between −0.53 m and +0.72 m in its planar `base_footprint` frame, whose
origin is at pelvis height on this G1. Recalculate this interval when
the reference frame or sensor mounting height changes.

## Start the reference sensors independently

Use separate terminals for the following components when diagnosing a
sensor or using an external driver. Each physical driver needs one owner.

**1. Livox driver**, when using an externally started MID-360:

```bash
ros2 launch livox_ros_driver2 msg_MID360_launch.py
```

**2. LiDAR conversion**, with the external Livox driver running:

```bash
ros2 launch rl_sar lidar_pipeline.launch.py \
  lidar_source:=livox enable_livox_driver:=false \
  run_mola_lidar_odometry:=false \
  scan_target_frame:=base_footprint \
  scan_min_height:=-0.53 scan_max_height:=0.72
```

For the internal Unitree source, start this conversion directly:

```bash
ros2 launch rl_sar lidar_pipeline.launch.py \
  lidar_source:=unitree enable_livox_driver:=false \
  run_mola_lidar_odometry:=false
```

**3. RealSense acquisition**, for a camera-enabled profile:

```bash
ros2 launch realsense2_camera rs_launch.py \
  enable_color:=true enable_depth:=true \
  align_depth.enable:=true enable_sync:=false
```

**4. Robot core and camera mounting TF**, illustrated with Livox and DOGC:

```bash
ros2 launch rl_sar hardware.launch.py \
  run_robot_core:=true \
  run_lidar_pipeline:=false \
  run_realsense_pipeline:=false \
  enable_realsense:=false enable_realsense_tf:=true \
  lidar_source:=livox imu_input_topic:=/livox/imu \
  odom_source:=dogc enable_dog_odom_calibration:=true
```

Here the external camera driver owns acquisition and the hardware launch
owns the mounting transform. For the Unitree LiDAR configuration, select
`lidar_source:=unitree` and its corresponding IMU input.

## Verify inputs from the navigation host

Run the following checks separately. Replace names and frames for another
platform. Stop each streaming display with Ctrl+C.

```bash
ros2 topic hz /scan
ros2 topic hz /odom
ros2 run tf2_ros tf2_echo odom base_footprint
```

For camera-enabled profiles, also check RGB, aligned depth and CameraInfo
on the host that consumes them. See the [camera deployment matrix](camera-deployment.md).

For the methods used in the reference trials, see
[G1 navigation calibration](https://github.com/JeanMayoko18/g1_navigation_calibration).