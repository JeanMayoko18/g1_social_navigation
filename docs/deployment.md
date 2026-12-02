# Launch navigation by deployment

Use `social_navigation_bringup/system.launch.py` to start the software
roles assigned to a host. Start the robot's drivers separately. The
navigation host and the host controlling the physical base can be chosen
independently.

| Argument | What it selects | Examples |
|---|---|---|
| `platform` | Robot integration and velocity command routing | `generic`, `g1` |
| `deployment` | Placement of software roles across machines | `pc_all`, `robot_all`, `pc_perception`, `robot_perception` |
| `host` | Machine running this launch instance | `pc`, `robot` |
| `profile` | Navigation and perception behaviour | `A`, `B`, `C`, `D` |
| `interaction` | Dialogue policy | `none`, `dialogue` |
| `language` | Spoken language for the experiment | `en`, `es`, `fr` in the current configuration |

## Select a deployment

| Deployment | PC | Robot |
|---|---|---|
| `pc_all` | Runs all enabled software roles | Supplies hardware data and accepts base commands |
| `robot_all` | Can run optional visualization | Runs all enabled software roles and the hardware drivers |
| `pc_perception` | Runs vision inference, social perception, decision, navigation, explanation, and dialogue when enabled | Runs speech when required and supplies hardware data |
| `robot_perception` | Runs vision inference, decision, navigation, explanation, and visualization as configured | Runs social perception, speech when required, and hardware drivers |

The profile and interaction policy determine which roles are active.
Camera acquisition and remote image transport can require an additional
process on the camera host. See the [camera placement guide](camera-deployment.md).

In the reference hybrid deployment, the G1 supplies RGB-D data and plays
speech. The Humble PC runs Nav2 and the ROS4HRI dialogue role. Use
`camera_transport:=compressed` on both hosts for remote RGB transport.
Aligned depth uses the depth ingress path. The project's ROS4HRI dialogue
configuration requires a Humble dialogue host.

## Use the experiment script

From the workspace root, choose the topology and host:

| Run from | Inspect the configuration | Start the system |
|---|---|---|
| PC, all software on PC | `bash scripts/launch_social_navigation.sh --show-args pc` | `bash scripts/launch_social_navigation.sh --run pc` |
| Robot, all software onboard | `bash scripts/launch_social_navigation.sh --show-args robot` | `bash scripts/launch_social_navigation.sh --run robot` |
| Robot, reference hybrid run | `bash scripts/launch_social_navigation.sh --show-args hybrid robot` | `bash scripts/launch_social_navigation.sh --run hybrid robot` |
| PC, reference hybrid run | `bash scripts/launch_social_navigation.sh --show-args hybrid pc` | `bash scripts/launch_social_navigation.sh --run hybrid pc` |

The `hybrid` shortcut selects `deployment:=pc_perception`. Start one
instance on each required host and keep its terminal open. For
`robot_perception`, use the ROS launch entry point directly.

Read `RESOLVED EXPERIMENT ARGUMENTS` to see the profile, platform, language,
map and topics selected by the script. The subsequent ROS argument listing
shows the launch defaults. For a Spanish hybrid experiment, both script
instances should report `language:=es`.

## Use another mobile base

Start the base and sensor drivers supplied by your platform. Provide laser
scans, odometry and the transforms linking the odometry, base and laser
frames. Connect the base controller to the selected velocity output. The
common output is `/cmd_vel_mux`; the G1 adapter forwards it to
`/cmd_vel_rlsar` on the reference platform.

For example, to run LiDAR navigation on a Humble PC with a generic base:

```bash
ros2 launch social_navigation_bringup system.launch.py \
  platform:=generic deployment:=pc_all host:=pc ros_distro:=humble \
  profile:=A interaction:=none navigation_mode:=nav2 \
  map:="$HOME/maps/site.yaml" \
  odom_topic:=/base/odom scan_topic:=/front/scan \
  enable_yolo:=false start_visual_odometry:=false \
  enable_locomotion_calibration:=false
```

Replace the map and topics with the ones used by your robot. Configure its
base frame, footprint and motion limits before a physical navigation trial.
Camera-based social profiles also require compatible perception inputs.

## Use the reference G1

Start the sensor pipeline using `scripts/launch_g1_hardware.sh`. For a
stationary goal and speech test, keep locomotion stopped. For a physical
navigation trial, follow the [G1 locomotion procedure](locomotion.md).
Unitree LOCO or the custom policy can run on the G1 or on a suitably
configured PC.

For mapping, select `navigation_mode:=slam` at the same system entry point.
See [mapping and navigation](navigation.md) for map saving and AMCL startup.