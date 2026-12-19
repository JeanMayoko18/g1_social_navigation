# ROS 2 Navigation and Social Navigation

This workspace adds human-aware navigation to a mobile robot running ROS 2.
It combines Nav2 localization and planning with person perception, social
decision-making, spoken announcements and optional dialogue. The Unitree G1
EDU+ is the reference platform. To integrate another mobile robot, use the
`generic` platform and [configure its RGB-D camera](#configure-rgb-d-perception)
independently of its navigation and velocity interfaces.

The system entry point is `social_navigation_bringup/system.launch.py`.
Navigation, localization and mapping are provided by `social_nav2`.

<p align="center">
  <img src="https://img.shields.io/badge/Robot-ROS%202%20Foxy-blue" alt="Robot: ROS 2 Foxy">
  <img src="https://img.shields.io/badge/PC-ROS%202%20Humble-blue" alt="PC: ROS 2 Humble">
  <img src="https://img.shields.io/badge/PC-Ubuntu%2022.04-E95420" alt="PC: Ubuntu 22.04">
  <img src="https://img.shields.io/badge/PC-Python%203.10-yellow" alt="PC: Python 3.10">
  <img src="https://img.shields.io/badge/Nav2-Navigation-success" alt="Nav2 navigation">
</p>

<p align="center">
  <img src="img/g1_23dof.png" width="540" alt="Unitree G1 humanoid, 23-degree-of-freedom model">
</p>

## Choose your platform

| | Generic mobile base | Unitree G1 EDU+ |
|---|---|---|
| Platform setting | `platform:=generic` | `platform:=g1` |
| Robot model | Set `robot_model` to the model name, e.g. `tiago`, `go2` or `rover` | `robot_model:=g1` |
| Camera defaults | TIAGo for unlisted models; Unitree for recognized Unitree models | Unitree |
| Hardware startup | Start your robot's base and sensor drivers using its own bringup | Use `scripts/launch_g1_hardware.sh` |
| Navigation inputs | Supply odometry, a laser scan and the corresponding transforms | The G1 hardware pipeline supplies `/odom`, `/scan` and the robot transforms |
| Native velocity interface | `/cmd_vel` (`geometry_msgs/msg/Twist`) by default | `/cmd_vel_rlsar` (`geometry_msgs/msg/Twist`) |
| Command calibration | Disabled; the calibration node runs in pass-through mode | Optional G1-specific calibration |
| Additional velocity adapter | None by default; the robot's native bringup handles its controller interface | `cmd_vel_qos_adapter` forwards `/cmd_vel_mux` to `/cmd_vel_rlsar` |

### Velocity command routing

Both platforms share the same navigation, calibration and command
multiplexing pipeline. Only the internal navigation command topic and
the final robot interface differ.

| Stage | Generic mobile base | Unitree G1 EDU+ |
|---|---|---|
| Nav2 command output | `/cmd_vel_nav_raw` | `/cmd_vel` |
| Calibration output | `/cmd_vel_nav_scaled` | `/cmd_vel_nav_scaled` |
| Teleoperation input to the social multiplexer | `/cmd_vel_teleop` | `/cmd_vel_teleop` |
| `social_twist_mux` output | `/cmd_vel` | `/cmd_vel_mux` |
| Native robot command | `/cmd_vel` | `/cmd_vel_rlsar` |

On ROS 2 Humble, the Nav2 controller feeds the velocity smoother through
`/cmd_vel_nav`. For generic robots, the smoother output and the
`behavior_server` velocity commands are remapped to
`/cmd_vel_nav_raw`. This prevents a feedback loop between the processed
navigation commands and the final `/cmd_vel` robot interface.

```text
Generic:
Nav2 -> /cmd_vel_nav_raw -> calibration (pass-through)
     -> /cmd_vel_nav_scaled -> social_twist_mux -> /cmd_vel

G1:
Nav2 -> /cmd_vel -> calibration (optional)
     -> /cmd_vel_nav_scaled -> social_twist_mux -> /cmd_vel_mux
     -> cmd_vel_qos_adapter -> /cmd_vel_rlsar
```

With calibration disabled, the calibration node forwards the `Twist`
unchanged. The project multiplexer is named `social_twist_mux` to avoid
a name collision with a robot's native `twist_mux`.

The interface conventions are documented in
[`src/social_nav2/params/common/interfaces.yaml`](src/social_nav2/params/common/interfaces.yaml).
The runtime routing is selected in `robot_bringup.launch.py`, forwarded
through `nav2_localization.launch.py`, and applied in
`nav2_launch_helpers.py`. The ROS distribution-specific velocity remaps
and Goal Gate action remaps are scoped to Nav2.

Tiago's native multiplexer accepts `Twist` on `/cmd_vel` and publishes
`TwistStamped` on `/mobile_base_controller/cmd_vel`. This conversion belongs
to Tiago's own bringup; no additional converter is required in the common
pipeline. The Humble routing has been verified in the Tiago simulation ROS
graph. Full navigation and dialogue trials must be validated separately.
For Go2 and other generic robots, `/cmd_vel` is the default integration
contract, not a guarantee of compatibility with every hardware driver.
Generic Foxy routing also requires runtime validation.

## Install dependencies and build

Follow the [installation guide](docs/installation.md) on each machine that
will run project software. The reference deployment uses ROS 2 Humble on
the PC and ROS 2 Foxy on the G1.

### Install the velocity multiplexer

Install the ROS package **`twist_mux`** on the host that runs the
multiplexer. In the reference hybrid deployment, navigation runs on the PC.
The repository supplies `twist_mux.yaml`, which configures the multiplexer.
The executable is installed separately.

In a terminal with the host's ROS distribution sourced:

```bash
sudo apt update
sudo apt install "ros-${ROS_DISTRO}-twist-mux"
ros2 pkg executables twist_mux
```

For example, the Humble package is `ros-humble-twist-mux`. If all navigation
components run on the robot, install the package on the robot. See the
installation guide for the remaining dependencies of each role.

### Build the components you need

Run these commands from the workspace root. Choose the build that matches
the software you intend to run on that machine.

| Build target | Example |
|---|---|
| Navigation and social packages on the reference PC | `bash scripts/build_packages.sh navigation --ros humble` |
| Navigation and social packages on the reference G1 | `bash scripts/build_packages.sh navigation --ros foxy` |
| G1 locomotion only | `bash scripts/build_packages.sh locomotion --ros foxy` |
| Navigation and G1 locomotion together | `bash scripts/build_packages.sh both --ros foxy` |

Add `--clean` to remove the selected packages' build and install directories
before rebuilding. After a successful build, activate the workspace in the
terminal you will use:

```bash
source install/setup.bash
```

## Quick start with your own mobile base

Start the robot's drivers. For LiDAR navigation, provide:

- Odometry (`nav_msgs/msg/Odometry`) and the transform from the odometry
  frame to the robot base frame.
- A laser scan (`sensor_msgs/msg/LaserScan`) and a transform connecting
  the laser frame to the base.
- A saved map for AMCL navigation. Use SLAM mode when creating a map.

The following example starts LiDAR-only navigation on a Humble PC. Replace
the map path and topic names with those used by your robot.

```bash
ros2 launch social_navigation_bringup system.launch.py \
  platform:=generic \
  deployment:=pc_all host:=pc ros_distro:=humble \
  profile:=A interaction:=none navigation_mode:=nav2 \
  map:="$HOME/maps/site.yaml" \
  odom_topic:=/base/odom scan_topic:=/front/scan \
  enable_yolo:=false start_visual_odometry:=false \
  enable_locomotion_calibration:=false
```

Set the base frame, footprint and motion limits for the physical robot.
The launch exposes `nav2_params_file`, `amcl_params_file` and
`slam_params_file` for platform configuration. Spoken interaction requires
the audio services used by the selected deployment.

### Configure RGB-D perception

Profile **A** uses LiDAR only. Profiles **B, C and D** select camera inputs
from `robot_model` using the [camera registry](src/social_nav2/params/common/interfaces.yaml).
The camera profile does not select the base controller, footprint or motion limits.

| Model | Default camera profile | Remote RGB transport | Depth |
|---|---|---|---|
| G1, Go2, H1, other registered Unitree models and names beginning with `unitree` | `unitree` | Compressed | Driver supplies depth aligned to RGB |
| TIAGo, `generic` and other unlisted models | `tiago` | Raw | The perception host aligns depth to RGB using calibration and TF |

For example, Go2 uses `PLATFORM=generic ROBOT_MODEL=go2` with Unitree camera
defaults. For a new Unitree model, use a name such as `unitree_newmodel`
or specify `profile: unitree` in the camera YAML.

If the defaults match your camera, omit `CAMERA_CONFIG_FILE`. Otherwise,
save only the settings that differ. For example, a robot whose driver
already aligns depth to RGB could use this `~/rover_camera.yaml`:

```yaml
rgb_topic: /front/color/image_raw
depth_topic: /front/aligned_depth/image_raw
camera_info_topic: /front/color/camera_info
camera_optical_frame: front_color_optical_frame
register_depth: false
transport: raw
```

For **unaligned depth**, set `register_depth: true`, point `camera_info_topic`
to the depth calibration, and add `rgb_camera_info_topic` for the RGB
calibration. The two optical frames must be connected by TF.

Preview the resolved inputs without starting nodes:

```bash
PLATFORM=generic ROBOT_MODEL=rover PROFILE=C INTERACTION=dialogue \
  CAMERA_CONFIG_FILE="$HOME/rover_camera.yaml" MAP="$HOME/maps/site.yaml" \
  bash scripts/launch_social_navigation.sh --review pc
```

Check `[CAMERA INTERFACE REVIEW]` against the driver's topics and RGB frame,
then replace `--review` with `--run`. With `ros2 launch`, pass
`camera_config_file:="$HOME/rover_camera.yaml"`. See the
[RGB-D deployment guide](docs/deployment.md#rgb-d-perception-on-another-robot)
for supported depth formats and distributed setups.

### Tiago simulation

Start Tiago's simulator and native base and sensor bringup separately.
Use the workspace navigation launch rather than starting a second Nav2
stack. With the Tiago map available in the workspace, run:

```bash
cd "$HOME/g1_ws"
source install/setup.bash

MAP="$HOME/g1_ws/maps/apartamento_leon/apartamento_leon_gimp_con_mesa_tv.yaml"

PLATFORM=generic ROBOT_MODEL=tiago MAP="$MAP" PROFILE=A INTERACTION=none \
  bash scripts/launch_social_navigation.sh --run pc
```

For social navigation with dialogue, stop the profile A launch, start the
audio services and use the same map. If the simulator publishes different
camera topics from TIAGo's `/head_front_camera` defaults, supply
`CAMERA_CONFIG_FILE` as shown above.

```bash
PLATFORM=generic ROBOT_MODEL=tiago MAP="$MAP" PROFILE=C INTERACTION=dialogue \
  bash scripts/launch_social_navigation.sh --run pc
```

With `--run pc`, TIAGo announcements play on the **PC** through Piper and
`aplay` by default. To use a verified robot speaker, set
`NATIVE_TTS_ACTION=/tts_engine/tts` or another compatible `tts_msgs/action/TTS`
endpoint. A robot can report success even when its speaker is silent; this
does not trigger local fallback. Use `NATIVE_TTS_ACTION=disabled` to return
to host audio. TIAGo's dialogue adapter uses `/social_navigation/dialogue_tts`
to avoid sharing the robot's action name. The initial-pose announcement
follows a new `/initialpose` message; the pre-goal greeting requires a
confirmed social intrusion.

On Humble, verify the internal and final velocity interfaces:

```bash
ros2 node info /velocity_smoother
ros2 node info /behavior_server
ros2 node info /locomotion_calibration_node
ros2 node info /social_twist_mux
ros2 topic info /cmd_vel -v
```

During a Tiago simulation navigation trial, monitor `/cmd_vel` and
`/mobile_base_controller/cmd_vel` in separate terminals. The latter is
Tiago's controller input, not the common output of Social Nav2.

## Common RViz configuration

The navigation launch uses the standard Nav2 RViz launcher with the
project's shared configuration:

[`src/social_nav2/rviz/nav2_view.rviz`](src/social_nav2/rviz/nav2_view.rviz)

This configuration is based on the default Nav2 displays and uses the
`XYOrbit` view controller for interactive 3D visualization. It is shared
by G1 and generic platforms, independent of calibration or QoS adaptation.

The RViz file is installed by `social_nav2/setup.py` and passed to the
Nav2 RViz launcher through its `rviz_config` argument. Enable RViz with
`start_rviz:=true` when using the ROS launch interface, or the corresponding
option in the experiment script.

Use the **Views** panel in RViz to select the camera controller and save
the configuration after changing it. After adding or renaming RViz
configuration files, rebuild the package:

```bash
colcon build --symlink-install --packages-select social_nav2
source install/setup.bash
```

## Quick start with the reference G1

Three scripts cover the usual workflow:

| Script | Purpose |
|---|---|
| `scripts/build_packages.sh` | Build navigation, G1 locomotion or both |
| `scripts/launch_g1_hardware.sh` | Start the G1 sensor pipeline or a selected locomotion backend |
| `scripts/launch_social_navigation.sh` | Inspect an experiment configuration or start its PC, robot or hybrid deployment |

**1. Start the G1 sensors.** On the reference robot, the following selects
the Livox LiDAR and calibrated DOG odometry:

```bash
bash scripts/launch_g1_hardware.sh hardware livox dogc
```

**2. Inspect the experiment on the PC.** Check the profile, interaction,
platform, language, map and topics under `RESOLVED EXPERIMENT ARGUMENTS`.
For an experiment in Spanish, select `es` in the script configuration and
use the same configuration on both hosts.

```bash
bash scripts/launch_social_navigation.sh --show-args hybrid pc
```

**3. Start the hybrid deployment.** Keep both terminals open.

```bash
# On the G1
bash scripts/launch_social_navigation.sh --run hybrid robot
```

```bash
# On the PC
bash scripts/launch_social_navigation.sh --run hybrid pc
```

**4. Select locomotion according to the test.** For a stationary goal and
speech test, keep locomotion stopped. For a physical navigation trial,
follow the [G1 locomotion procedure](docs/locomotion.md) and start one
backend in a separate terminal on the robot:

```bash
# Unitree LOCO
bash scripts/launch_g1_hardware.sh locomotion loco

# Alternative: custom policy
bash scripts/launch_g1_hardware.sh locomotion custom
```

The hardware script uses the reference robot's Foxy environment and `eth0`.
For locomotion hosted on a PC, use the PC procedure and wired-interface
selection in the locomotion guide.

## Test the framework on your G1

| Task | Guide |
| --- | --- |
| Start the sensors and verify scan, odometry and TF | [Hardware and sensor inputs](docs/hardware.md) |
| Select Unitree LOCO or the custom policy for a physical trial | [G1 locomotion](docs/locomotion.md) |
| Create a map or navigate on a saved map with profile A | [Mapping and navigation](docs/navigation.md) |
| Configure profile B, camera obstacles and YOLO standby | [Camera deployment](docs/camera-deployment.md) |
| Test goal announcements, dialogue and encounter handling in C/D | [Social navigation](docs/social-navigation.md) |

## System architecture

![Operational modes and navigation configurations connected through shared coordination, execution validation and the G1 locomotion stack](img/architecture/system-overview.png)

The overview shows the target architecture. Navigation configurations describe how the robot perceives and interacts during travel. High-level operational modes describe how it chooses and supervises actions. Shared OM coordination is part of the [integration roadmap](docs/oms.md). For the current execution paths, see [navigation](docs/navigation.md) and [social navigation](docs/social-navigation.md).

<details>
<summary><strong>Social navigation architecture</strong></summary>

![Human-aware perception, temporal interpretation, collaboration and execution guards, with encounter memory feeding back to temporal interpretation](img/architecture/social-navigation.svg)

[Read the social navigation guide](docs/social-navigation.md#social-navigation-architecture)

</details>

## Workspace at a glance

<details open>
<summary>Explore the project tree (selected paths)</summary>

```text
g1_ws/
├── src/                                        # Selected ROS 2 packages
│   ├── social_navigation_bringup/              # System launch and configuration
│   ├── social_nav2/                            # Navigation, localization, mapping and shared RViz configuration
│   ├── cmd_vel_qos_adapter/                    # Velocity command calibration and QoS adaptation
│   ├── g1_social_common/                       # Shared social navigation resources
│   ├── g1_social_msgs/                         # ROS 2 interfaces for the social stack
│   ├── g1_social_perception/                   # Person tracking, depth fusion and social zones
│   ├── social_costmap/                         # Social costmap plugins
│   ├── g1_dwb_critics/                         # Project DWB controller critics
│   ├── g1_robot_collaboration/                 # Navigation and interaction coordination
│   ├── g1_hri/                                 # Human–robot interaction
│   ├── g1_robot_explainability/                # Robot explanations and speech
│   ├── humanoid_nav_bridge/                    # Real-robot and simulation bridge launches
│   ├── g1_unitree_bridge/                      # Unitree integration and front video pipeline
│   └── rl_sar/src/rl_sar/                      # Reference G1 hardware and locomotion
├── docs/                                       # Installation, deployment and operational guides
├── img/                                        # Documentation figures, research poster and logos
├── maps/                                       # Map YAML files and occupancy images
├── scripts/                                    # Public build, launch, transfer and recording scripts
│   ├── build_packages.sh                       # Build navigation, G1 locomotion or both
│   ├── launch_g1_hardware.sh                   # Start G1 sensors or locomotion
│   ├── launch_social_navigation.sh             # Start or inspect a navigation deployment
│   ├── record_social_trial.sh                  # Record a social navigation trial
│   └── transfer_pkgs.sh                        # Transfer selected source packages
├── tools/                                      # Environment and diagnostic utilities
├── protocol_stationary_person.md               # Stationary-person trial protocol
└── README.md                                   # Project overview and quick start
```

</details>

## Start here

| I want to… | Open |
| --- | --- |
| Connect the PC and G1 over Ethernet | [Wired network setup](docs/network.md) |
| Prepare a Foxy or Humble terminal | [Host environment](docs/environment.md) |
| Launch locomotion from the robot or PC | [Unitree LOCO or custom policy](docs/locomotion.md) |
| Start hardware and select sensors and odometry | [Integrated or separate hardware bring-up](docs/hardware.md) |
| Choose where to launch components | [Robot, PC and hybrid deployment](docs/deployment.md) |
| Connect a new RGB-D camera | [Camera profiles and YAML overrides](#configure-rgb-d-perception) |
| Build a map with SLAM Toolbox or navigate on a saved map | [Mapping and autonomous navigation](docs/navigation.md) |
| Calibrate locomotion commands and odometry | [g1_navigation_calibration](https://github.com/JeanMayoko18/g1_navigation_calibration) |
| Run an encounter with a person and inspect the robot’s response | [Social navigation](docs/social-navigation.md) |
| Follow the planned OM integration | [OM roadmap](docs/oms.md) |


## Choose a launch configuration

Start with the [launch matrix and commands](docs/camera-deployment.md) to choose mapping, LiDAR-only navigation or social navigation, then select the PC, robot or hybrid deployment. For camera-enabled profiles, set `camera_host` to the host running the camera driver (`robot` by default, or `pc`).

## Acknowledgements

This research is funded by the European Union through the Horizon Europe Marie Skłodowska-Curie Actions under the SWEET Industrial Doctoral Network (*Social aWareness for sErvicE roboTs*), grant agreement No. **101168792**. [SWEET project](https://www.sweet.unina.it/) · [EU grant record](https://cordis.europa.eu/project/id/101168792)

<p>
  <a href="https://www.unileon.es/"><img src="img/logos/ule.png" height="64" alt="Universidad de León"></a>
  &nbsp;&nbsp;
  <a href="https://www.sweet.unina.it/"><img src="img/logos/logo-sweet.png" height="64" alt="SWEET Industrial Doctoral Network"></a>
  &nbsp;&nbsp;
  <a href="https://robotica.unileon.es/"><img src="img/logos/robotica.png" height="64" alt="Grupo de Robótica, Universidad de León"></a>
</p>

The locomotion bridge was inspired by [fan-ziqi/rl_sar](https://github.com/fan-ziqi/rl_sar).

## Citation

If you use this workspace or any of its components in your research, please cite the software:

```bibtex
@software{mayokobiong2026g1ws,
  author = {Mayoko Biong, Jean Chrysostome and Sánchez-González, Lidia and Matellán-Olivera, Vicente},
  title  = {{g1\_ws}: Navigation and Social Navigation for the {Unitree G1}},
  url    = {https://github.com/JeanMayoko18/g1_social_navigation},
  year   = {2026}
}
```

**Affiliation**  
Robotics Group, I4 Institute  
Departamento de Ingenierías Mecánica, Informática y Aeroespacial  
Universidad de León, Spain

**Contact**  
jmayb@unileon.es · lidia.sanchez@unileon.es · vicente.matellan@unileon.es
