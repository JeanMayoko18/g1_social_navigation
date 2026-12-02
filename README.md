# ROS 2 Navigation and Social Navigation

This workspace adds human-aware navigation to a mobile robot running ROS 2.
It combines Nav2 localization and planning with person perception, social decision-making, spoken announcements and optional dialogue. The Unitree G1 EDU+ is the project's reference platform. The workspace also provides a `generic` platform configuration for integrating another mobile base.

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
| Hardware startup | Start your robot's base and sensor drivers | Use `scripts/launch_g1_hardware.sh` |
| Navigation inputs | Supply odometry, a laser scan and the corresponding transforms | The G1 hardware pipeline supplies `/odom`, `/scan` and the robot transforms |
| Velocity interface | Connect the base controller to `/cmd_vel_mux` or remap that output to the controller's command topic | The G1 QoS adapter forwards `/cmd_vel_mux` to `/cmd_vel_rlsar` |
| Command calibration | Use `enable_locomotion_calibration:=false` for pass-through | Enable calibration when using the corresponding G1 calibration profile |

For either platform, the navigation command passes from `/cmd_vel` through
`locomotion_calibration_node` to `/cmd_vel_nav_scaled`. `twist_mux` selects
between navigation and teleoperation and publishes the selected command on
`/cmd_vel_mux`. With calibration disabled, the calibration node forwards
the `Twist` unchanged.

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
`slam_params_file` for platform configuration. Camera-based person
perception also requires compatible RGB and aligned depth inputs. Spoken
interaction requires the audio services used by the selected deployment.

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
│   ├── social_nav2/                            # Navigation, localization and mapping
│   ├── cmd_vel_qos_adapter/                    # Velocity command calibration and QoS adaptation
│   ├── g1_social_common/                       # Shared social navigation resources
│   ├── g1_social_msgs/                         # ROS 2 interfaces for the social stack
│   ├── g1_social_perception/                   # Person tracking, depth fusion and social zones
│   ├── g1_social_costmap/                      # Social costmap plugins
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
| Build a map with SLAM Toolbox or navigate on a saved map | [Mapping and autonomous navigation](docs/navigation.md) |
| Calibrate locomotion commands and odometry | [g1_navigation_calibration](https://github.com/JeanMayoko18/g1_navigation_calibration) |
| Run an encounter with a person and inspect the robot’s response | [Social navigation](docs/social-navigation.md) |
| Follow the planned OM integration | [OM roadmap](docs/oms.md) |


## Choose a launch configuration

Start with the [launch matrix and commands](docs/camera-deployment.md) to choose mapping, LiDAR-only navigation or social navigation, then select the PC, robot or hybrid deployment. For camera-enabled profiles, specify where the RealSense driver runs.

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
