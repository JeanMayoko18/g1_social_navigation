# Install and build the social navigation workspace

This guide covers a fresh installation on a ROS 2 mobile robot, a development
PC, or both. The Unitree G1 EDU+ is the project's reference platform. Its
onboard computer runs ROS 2 Foxy on ARM64, and the reference development
PC runs ROS 2 Humble on x86_64.

The system entry point is `social_navigation_bringup/system.launch.py`.
The `social_nav2` package provides navigation, localization and mapping.
The examples use `~/g1_ws` because the reference scripts use that workspace
path.

## 1. Choose what to install on each machine

| What runs on this machine? | What to install or build |
|---|---|
| Navigation on a generic mobile base or PC | Nav2, `twist_mux`, the workspace navigation packages, the velocity pipeline, and the plugins required by the selected controller and profile |
| Social perception | The project perception packages, the selected inference backend and its models. The host must receive compatible sensor data |
| Speech or dialogue | The packages, models and audio resources used by that role. The reference deployment places Piper speech on the G1 and ROS4HRI dialogue and ASR on the Humble PC |
| G1 sensors and robot core | The G1 hardware packages, Unitree dependencies, and drivers for the selected LiDAR and camera |
| G1 locomotion | `rl_sar`, its Unitree dependencies, and the selected locomotion backend for the host architecture |
| Hybrid deployment | The same project revision on both hosts, with each host building its own overlay and installing its role-specific dependencies |

For another mobile base, start its own hardware drivers and use
`platform:=generic`. The base must provide odometry, a laser scan and the
corresponding TF transforms, and accept velocity commands from the common
command output. Camera-based social profiles additionally require suitable
perception inputs.

See [deployment selection](deployment.md) for role placement and
[camera deployment](camera-deployment.md) for image acquisition and transport.

## 2. Obtain the project sources

For a new checkout:

```bash
git clone --recurse-submodules \
  https://github.com/JeanMayoko18/g1_social_navigation.git \
  "$HOME/g1_ws"

cd "$HOME/g1_ws"
```

For an existing Git checkout, select the revision you intend to deploy and
initialize its submodules:

```bash
cd "$HOME/g1_ws"
git submodule update --init --recursive
```

The repository contains three scripts used throughout this guide:

| Script | Purpose |
|---|---|
| `scripts/build_packages.sh` | Build navigation, G1 locomotion, or both |
| `scripts/launch_social_navigation.sh` | Inspect an experiment configuration or launch its PC, robot or hybrid deployment |
| `scripts/launch_g1_hardware.sh` | Start the reference G1 sensor pipeline or a selected G1 locomotion backend |

For a single-host installation, continue with section 4. For a distributed
installation, prepare the sources on the second host before building there.

## 3. Prepare the second host

You can clone the same project revision directly on the second host.
Alternatively, transfer selected sources from the PC. Build on the
destination machine, particularly when moving from an x86_64 Humble PC
to an ARM64 Foxy robot.

### Transfer selected packages from the PC

Open `scripts/transfer_pkgs.sh` and review its `packages` array. Include
the packages needed by the destination roles. The renamed packages are
`social_nav2` and `social_navigation_bringup`. The social costmap and DWB
critic packages retain the names `g1_social_costmap` and `g1_dwb_critics`.

After completing the [wired network setup](network.md), run on the PC:

```bash
cd "$HOME/g1_ws"

read -rp "Robot SSH destination (user@IP): " ROBOT_HOST
read -rp "Absolute workspace path on the robot: " ROBOT_WORKSPACE

ROBOT_HOST="$ROBOT_HOST" ROBOT_WORKSPACE="$ROBOT_WORKSPACE" \
  bash scripts/transfer_pkgs.sh
```

For the reference G1, enter `unitree@` followed by its actual wired IP
address and use `/home/unitree/g1_ws` as the destination workspace.

### Transfer the workspace scripts

The package transfer copies selected source packages. Copy the build and
launch scripts separately when the destination does not already have the
same versions. From the same PC terminal, for the reference G1:

```bash
ssh "$ROBOT_HOST" "mkdir -p '$ROBOT_WORKSPACE/scripts'"

rsync -av \
  scripts/build_packages.sh \
  scripts/launch_social_navigation.sh \
  scripts/launch_g1_hardware.sh \
  "$ROBOT_HOST:$ROBOT_WORKSPACE/scripts/"
```

For a generic robot, transfer the scripts required by its deployment.
`launch_g1_hardware.sh` belongs to the G1 integration.

Also provision resources on the machines that consume them:

- Copy the map YAML **and its referenced occupancy image** to the Nav2 host.
  Preserve their relative paths when the YAML uses a relative `image` path.
- Install inference models on the inference host, voice models on the speech
  host, and ASR models on the dialogue host as applicable.
- Copy any workspace-level environment helpers referenced by the launch
  script. The reference PC uses `tools/source_g1_env.sh`.
- Install architecture-specific drivers, SDKs and inference runtimes on the
  destination. Build `build/` and `install/` locally.

## 4. Prepare the build terminal

Start a fresh Bash terminal on the host being built. Deactivate any active
Conda environment. Source the ROS distribution installed on that host.

**Reference PC — ROS 2 Humble**

```bash
cd "$HOME/g1_ws"
source /opt/ros/humble/setup.bash
```

**Reference G1 — ROS 2 Foxy**

```bash
cd "$HOME/g1_ws"
source /opt/ros/foxy/setup.bash
```

For another robot, select its supported ROS environment. Source any external
overlays that supply dependencies before building the project. During a
fresh-install check, use a terminal that has not sourced an older installation
of this workspace.

The following commands assume ROS 2 and its apt repository are already
configured on the machine:

```bash
sudo apt update
sudo apt install \
  git rsync build-essential cmake \
  python3-colcon-common-extensions python3-rosdep \
  "ros-${ROS_DISTRO}-rmw-cyclonedds-cpp"
```

If `rosdep` has never been initialized on this machine, run once:

```bash
sudo rosdep init
```

Update the dependency index. The reference G1 uses Foxy, so include
end-of-life distributions when updating its index:

```bash
rosdep update --include-eol-distros
```

## 5. Install navigation dependencies on the navigation host

### Nav2, mapping and the velocity multiplexer

Run the following on the machine that starts the respective nodes. In the
reference `pc_perception` deployment, the PC runs Nav2 and `twist_mux`.
For onboard navigation, install them on the robot.

```bash
sudo apt install \
  "ros-${ROS_DISTRO}-navigation2" \
  "ros-${ROS_DISTRO}-nav2-bringup" \
  "ros-${ROS_DISTRO}-twist-mux"
```

For mapping with SLAM Toolbox:

```bash
sudo apt install "ros-${ROS_DISTRO}-slam-toolbox"
```

Verify the multiplexer executable:

```bash
ros2 pkg executables twist_mux
```

The ROS package is **`twist_mux`**. The project already supplies
`twist_mux.yaml`, which configures its command inputs and priorities.
Installing the executable and supplying the YAML are both necessary.

### Workspace velocity pipeline

The navigation host also needs the workspace package `cmd_vel_qos_adapter`.
It provides `locomotion_calibration_node`, which participates in the common
pipeline on both platforms.

| Stage | Interface |
|---|---|
| Navigation command | `/cmd_vel` |
| Calibration or pass-through output | `/cmd_vel_nav_scaled` |
| Navigation and teleoperation arbitration | `twist_mux` selects between `/cmd_vel_nav_scaled` and `/cmd_vel_teleop` |
| Common velocity output | `/cmd_vel_mux` |
| Reference G1 output | The G1 QoS adapter forwards the selected command to `/cmd_vel_rlsar` |

With `enable_locomotion_calibration:=false`, the calibration node forwards
the incoming `geometry_msgs/msg/Twist` unchanged. A generic base can consume
`/cmd_vel_mux` directly or remap that output to the command topic expected
by its base controller.

### Controller and social costmap plugins

Build these packages on the **host running Nav2** when using the corresponding
project configurations:

| Package | Used by |
|---|---|
| `g1_social_costmap` | Profiles that load `g1_social_costmap::SocialLayer` to apply costs around people |
| `g1_dwb_critics` | DWB configurations that load the project's critics |
| `cmd_vel_qos_adapter` | The common calibration/pass-through stage and the reference G1 command adapter |

A plugin has to be available on the host where the Nav2 server loads it.
For example, installing `g1_social_costmap` only on the robot does not
provide the plugin to a controller server running on the PC.

## 6. Prepare G1 hardware dependencies

Complete this section on a host that runs reference G1 hardware or
locomotion components. A generic base uses the dependencies supplied by
its own hardware integration.

### Native dependencies

The reference hardware build uses the following development packages:

```bash
sudo apt install \
  libyaml-cpp-dev libeigen3-dev libboost-all-dev \
  libspdlog-dev libfmt-dev libtbb-dev liblcm-dev
```

### ROS 2 manifests

On a fresh checkout, the vendored `rl_sar`, `robot_msgs` and
`robot_joint_controller` packages provide separate ROS 1 and ROS 2
manifests. If the active manifest is missing, expose the ROS 2 manifest
before running `rosdep` or `colcon`:

```bash
cd "$HOME/g1_ws"

for package in rl_sar robot_msgs robot_joint_controller; do
  package_dir="src/rl_sar/src/$package"

  if [[ ! -e "$package_dir/package.xml" && ! -L "$package_dir/package.xml" ]]; then
    ln -s package.ros2.xml "$package_dir/package.xml"
  fi
done
```

### Unitree SDK, drivers and models

- Provide `unitree_go` and `unitree_hg` as source packages or source the
  external overlay that supplies them.
- The reference onboard robot-core build expects Unitree SDK2 at
  `/home/unitree/unitree_sdk2`. Check the configured SDK location when
  preparing a different host.
- For a custom locomotion policy, install the matching model and inference
  runtime for the host architecture.
- For Livox acquisition, install the Livox driver on the acquisition host.
  The reference G1 hardware script sources `$HOME/ros2_ws/install/setup.bash`.
- For RealSense acquisition, install the camera driver on the camera host.
- The reference G1 uses the Cyclone DDS profile documented in the
  [host environment guide](environment.md).

See the [rl_sar dependency guide](../src/rl_sar/README.md) for the
locomotion bridge and its external dependencies.

## 7. Resolve dependencies for the selected source packages

For a full reference checkout where you intend to prepare all components
on the current machine:

```bash
cd "$HOME/g1_ws"

rosdep install \
  --from-paths src \
  --ignore-src \
  --rosdistro "$ROS_DISTRO" \
  -y
```

For a role-specific installation, give `rosdep` the source directories
selected for that host. For example, the following resolves dependencies
declared by the two navigation packages and three runtime packages covered
in section 5:

```bash
rosdep install \
  --from-paths \
    src/social_navigation_bringup \
    src/social_nav2 \
    src/cmd_vel_qos_adapter \
    src/g1_social_costmap \
    src/g1_dwb_critics \
  --ignore-src \
  --rosdistro "$ROS_DISTRO" \
  -y
```

Extend that list with the source packages assigned to the host, including
project messages, perception, collaboration, speech or dialogue as needed.
When a dependency is supplied by another source package in the checkout,
include that package's source directory in the selected set or provide it
through a sourced overlay.

Review unresolved dependency keys before building. External drivers,
ROS4HRI packages, model files and manufacturer SDKs may require the
installation procedure provided by their respective projects.

Check that the renamed project packages are discoverable:

```bash
colcon list --base-paths src --names-only |
  grep -E '^(social_nav2|social_navigation_bringup)$'
```

Expected package names:

```text
social_nav2
social_navigation_bringup
```

## 8. Build the selected components

Run the build helper from the workspace root. Its first argument selects
the build target. `--ros` selects the distribution.

```bash
cd "$HOME/g1_ws"
bash scripts/build_packages.sh --help
```

### First navigation build on a fresh host

The navigation helper supports incremental development. On a fresh
navigation host, first build the velocity package and the plugins used by
the reference social DWB configuration, including their declared workspace
dependencies:

```bash
colcon build --symlink-install \
  --packages-up-to cmd_vel_qos_adapter g1_social_costmap g1_dwb_critics &&
source install/setup.bash
```

Then run the navigation build for the current host:

```bash
bash scripts/build_packages.sh navigation --ros "$ROS_DISTRO" &&
source install/setup.bash
```

If your deployment uses an additional workspace package that is outside
the helper's selection, build that package and its dependencies with
`colcon build --symlink-install --packages-up-to PACKAGE_NAME` and activate
the resulting overlay.

### Routine builds

Choose one command according to the host's role:

| Purpose | Command |
|---|---|
| Navigation and social software on the reference PC | `bash scripts/build_packages.sh navigation --ros humble` |
| Navigation and social software on the reference G1 | `bash scripts/build_packages.sh navigation --ros foxy` |
| G1 locomotion on the reference robot | `bash scripts/build_packages.sh locomotion --ros foxy` |
| G1 locomotion on a prepared Humble PC | `bash scripts/build_packages.sh locomotion --ros humble` |
| Navigation and G1 locomotion on the reference robot | `bash scripts/build_packages.sh both --ros foxy` |

The locomotion target builds the real-robot configuration of `rl_sar`.
For Unitree locomotion hosted on a PC, install the SDK and inference
dependencies for the PC architecture and select the wired interface
connected to the robot. See [locomotion](locomotion.md).

### Clean rebuild

Use an incremental build for routine source edits. Add `--clean` when
the selected packages need a fresh build:

```bash
bash scripts/build_packages.sh navigation --clean --ros humble
```

For the reference G1 locomotion packages:

```bash
bash scripts/build_packages.sh locomotion --clean --ros foxy
```

After a successful build, activate the workspace in the shell where you
will run ROS commands:

```bash
source "$HOME/g1_ws/install/setup.bash"
```

Running a build script in Bash cannot activate the overlay in its parent
terminal. Repeat the environment setup when opening a new terminal.

## 9. Verify the installation

### Navigation host

```bash
ros2 pkg prefix social_navigation_bringup
ros2 pkg prefix social_nav2

test -r "$(ros2 pkg prefix social_nav2)/share/social_nav2/launch/robot_bringup.launch.py" &&
  echo "Navigation bring-up file found"

ros2 pkg executables twist_mux
ros2 pkg executables cmd_vel_qos_adapter
ros2 launch social_navigation_bringup system.launch.py --show-args
```

For the reference social DWB configuration:

```bash
ros2 pkg prefix g1_social_costmap
ros2 pkg prefix g1_dwb_critics
```

The launch argument listing should include `platform`, `odom_topic`,
`scan_topic`, `nav2_params_file`, `amcl_params_file`, `slam_params_file`,
`profile`, `interaction` and `language`.

### G1 locomotion host

```bash
ros2 pkg executables rl_sar | grep rl_real_g1_edu23_unitree
```

The expected executables are:

- `rl_real_g1_edu23_unitree_loco` for Unitree LOCO.
- `rl_real_g1_edu23_unitree` for the custom policy.

### Inspect the experiment without starting it

On the reference PC:

```bash
bash scripts/launch_social_navigation.sh --show-args hybrid pc
```

On the reference G1:

```bash
bash scripts/launch_social_navigation.sh --show-args hybrid robot
```

Read **`RESOLVED EXPERIMENT ARGUMENTS`** to see what the experiment script
will pass. The ROS argument listing below it describes the available
arguments and their defaults. For a Spanish hybrid experiment, check that
the resolved arguments include `language:=es` on both hosts.

## 10. Continue to the first launch

| Task | Next step |
|---|---|
| Prepare a manual ROS terminal | [Host environment](environment.md) |
| Connect a PC and robot over Ethernet | [Network setup](network.md) |
| Start the reference G1 sensors | `bash scripts/launch_g1_hardware.sh hardware livox dogc` — see [hardware](hardware.md) |
| Start G1 locomotion for a physical trial | [Locomotion procedure](locomotion.md) |
| Start navigation with another mobile base | Start its drivers, then follow the `platform:=generic` example in [deployment](deployment.md) |
| Start the reference hybrid experiment | Run `bash scripts/launch_social_navigation.sh --run hybrid robot` on the G1 and `bash scripts/launch_social_navigation.sh --run hybrid pc` on the PC |
| Create a map or navigate on a saved map | [Mapping and navigation](navigation.md) |
| Check perception, announcements and dialogue | [Social navigation](social-navigation.md) |

After starting a profile that uses personal-space costs, verify the plugin
configuration on the running Nav2 host:

```bash
ros2 param get /local_costmap/local_costmap plugins
ros2 param get /local_costmap/local_costmap social_layer.enabled
```

For such a profile, expect `social_layer` in the plugin list and `true`
for `social_layer.enabled`.