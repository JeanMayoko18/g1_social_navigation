# Prepare a ROS 2 terminal

Prepare each terminal used for manual launches, topic inspection and
diagnostics. If Conda is active, deactivate it before sourcing ROS.
Source the ROS distribution first, any required external overlays next,
and the project workspace last.

## Generic robot or development PC

The example uses Humble. Select the distribution installed on the current
host and replace the workspace path if needed.

```bash
cd ~/g1_ws
source /opt/ros/humble/setup.bash
# Source external overlays required by this host here.
source install/setup.bash
```

For a distributed deployment, configure DDS discovery on both hosts.
The reference installation uses Cyclone DDS, domain 0 and network discovery:

```bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_DOMAIN_ID=0
export ROS_LOCALHOST_ONLY=0
```

A robot with its own DDS configuration should use the interface and
`CYCLONEDDS_URI` appropriate to that installation.

## Reference G1 onboard terminal — Foxy

```bash
cd ~/g1_ws
source /opt/ros/foxy/setup.bash
# When using the separately installed Livox driver:
source ~/ros2_ws/install/setup.bash
source install/setup.bash

export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_DOMAIN_ID=0
export ROS_LOCALHOST_ONLY=0
export CYCLONEDDS_URI="file:///home/unitree/cyclonedds_ws/cyclonedds_g1_optimized.xml"
test -r /home/unitree/cyclonedds_ws/cyclonedds_g1_optimized.xml
```

The [reference Cyclone DDS profile](config/cyclonedds_g1_optimized.xml)
is installed at the path above on the project G1. If your G1 uses another
profile, update the manual environment and the robot-side launcher together.

## Reference G1 development PC — Humble

The project PC uses an environment helper for its additional overlays:

```bash
cd ~/g1_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
source tools/source_g1_env.sh

export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_DOMAIN_ID=0
export ROS_LOCALHOST_ONLY=0
unset CYCLONEDDS_URI
```

## Inspect the scripted launch

`launch_social_navigation.sh` prepares its own environment for the selected
host. Run the matching command on that machine:

```bash
# Reference PC
bash ~/g1_ws/scripts/launch_social_navigation.sh --show-args hybrid pc

# Reference G1
bash ~/g1_ws/scripts/launch_social_navigation.sh --show-args hybrid robot
```

The experiment script writes its launch logs under `logs/experiments/`.
For a distributed run, verify the [wired connection](network.md) before
starting the system.