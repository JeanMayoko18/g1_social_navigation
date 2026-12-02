# Mapping and autonomous navigation

Use the same [system entry point](../src/social_navigation_bringup/launch/system.launch.py)
for mapping and saved-map navigation. Select `navigation_mode:=slam` to
create a map or `navigation_mode:=nav2` to localize with AMCL and navigate.
The navigation package is [`social_nav2`](../src/social_nav2/).

![Reference navigation architecture, including Nav2, G1 command routing, LiDAR and odometry feedback](../img/architecture/navigation.png)

The figure shows the reference G1 integration. The common command path is
`/cmd_vel` → `/cmd_vel_nav_scaled` → `/cmd_vel_mux`. Command calibration
takes place before multiplexing. With calibration disabled, the calibration
node passes the command through. The G1 adapter forwards the selected
output to `/cmd_vel_rlsar`.

## Prepare the robot and navigation host

1. Start the [sensor drivers](hardware.md). Check scan delivery, odometry
   and the transform from odometry to the base on the navigation host.
2. Install `twist_mux` and build the navigation components on that host.
   See [installation](installation.md).
3. Select `platform:=generic` for another base or `platform:=g1` for the
   reference humanoid. Use a footprint, motion limits and frames appropriate
   to the physical robot.
4. For a LiDAR-only G1 session, use the manual camera-disabled hardware
   recipe. The reference `hardware livox dogc` shortcut enables the camera.

## Configure profile A on the PC

The following Bash array is shared by the mapping and saved-map examples.
Define it in the terminal where you will run the launch. The example uses
a Humble PC and a generic robot publishing `/odom` and `/scan`.

```bash
cd ~/g1_ws
source /opt/ros/humble/setup.bash
source install/setup.bash

platform=generic
odom_topic=/odom
scan_topic=/scan

nav_args=(
  "platform:=$platform"
  "odom_topic:=$odom_topic"
  "scan_topic:=$scan_topic"
  "profile:=A"
  "interaction:=none"
  "deployment:=pc_all"
  "host:=pc"
  "ros_distro:=humble"
  "enable_yolo:=false"
  "start_visual_odometry:=false"
  "enable_locomotion_calibration:=false"
  "enable_visualization:=true"
  "enable_social_rviz:=false"
  "enable_ros4hri_visualization:=false"
  "enable_raw_image_visualization:=false"
)
```

For the reference G1, set `platform=g1` before constructing `nav_args`.
For the reference split deployment, use `deployment:=pc_perception`.
For onboard navigation, select `deployment:=robot_all`, `host:=robot`
and the distribution installed onboard. See [deployment](deployment.md).

### Robot-specific YAML files

The launch exposes `nav2_params_file`, `amcl_params_file` and
`slam_params_file`. Use these inputs for robot-specific settings alongside
the project's social navigation configuration. Typical adjustments include
the footprint, kinematics, frames, sensor topics and AMCL motion model.

For separate Nav2 and AMCL files, append the relevant paths:

```bash
nav_args+=(
  "nav2_params_file:=$HOME/robot_config/nav2.yaml"
  "amcl_params_file:=$HOME/robot_config/amcl.yaml"
)
```

For a file containing both sets of ROS node parameters, use the same path
for both arguments:

```bash
robot_params="$HOME/robot_config/navigation.yaml"
nav_args+=(
  "nav2_params_file:=$robot_params"
  "amcl_params_file:=$robot_params"
)
```

Choose one of these alternatives. Use explicit `odom_topic` and `scan_topic`
values when documenting a deployment with custom topics so the intended
inputs are visible across roles. After launching a social profile, verify
the effective costmap plugins on the running Nav2 host.

## Create and save a map

Start asynchronous mapping:

```bash
ros2 launch social_navigation_bringup system.launch.py \
  "${nav_args[@]}" navigation_mode:=slam
```

If the base uses another TF frame, pass the matching SLAM settings, for
example `slam_base_frame:=base_link`. A custom SLAM Toolbox parameter file
can be supplied with `slam_params_file`.

Set the RViz fixed frame to `map`. Move the robot with its configured
operator control and observe the occupancy grid as it grows. In another
sourced terminal, save it under a fresh name:

```bash
ros2 topic info /map
mkdir -p "$HOME/g1_ws/maps"
ros2 run nav2_map_server map_saver_cli -f "$HOME/g1_ws/maps/site_trial_01"
ls -l "$HOME/g1_ws/maps"/site_trial_01.*
```

Keep the map YAML and its referenced occupancy image together. Stop the
SLAM launch with Ctrl+C before starting AMCL. The sensor drivers can keep
running.

## Navigate on the saved map

From the terminal containing `nav_args`:

```bash
map_file="$HOME/g1_ws/maps/site_trial_01.yaml"

test -r "$map_file" &&
ros2 launch social_navigation_bringup system.launch.py \
  "${nav_args[@]}" \
  navigation_mode:=nav2 map:="$map_file" \
  controller:=dwb navigation_speed:=0.12
```

In RViz, use **2D Pose Estimate** to set the robot's measured position and
heading. Check that the laser scan aligns with the map walls. Then verify
localization and the public navigation action from another terminal:

```bash
# Replace base_footprint with the configured base frame when necessary.
ros2 run tf2_ros tf2_echo map base_footprint

# After stopping the transform display with Ctrl+C:
ros2 action info /navigate_to_pose
```

For a physical trial, send a nearby reachable **Nav2 Goal** and observe
the action result. For a stationary integration test, check goal acceptance
and cancel the goal after the intended observation.

## Check LiDAR-only startup

On a dedicated profile A run, inspect any camera or social nodes visible
in the ROS domain:

```bash
ros2 node list |
  grep -Ei 'realsense|yolo|image_ingress|rgb_network_transport|person_depth|person_tracking|visual_odometry|social_zone_generator'
```

If a node appears, identify whether it belongs to hardware started
separately or to the current system launch. Earlier launcher revisions
could start remote image ingress in A based on host placement. Check the
active launch predicates before applying an older revision-specific patch.

For the reference platform's timing, command and odometry calibration
methods, see [G1 navigation calibration](https://github.com/JeanMayoko18/g1_navigation_calibration).