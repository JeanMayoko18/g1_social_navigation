# Connect a robot and a PC over Ethernet

Use this guide when drivers publish on one machine and navigation or
perception runs on another. It applies to the reference G1 and to another
ROS 2 mobile base. Use the actual interface name, address and scan topic
of your installation.

## Check the wired link

On each host, identify the wired interface and its IPv4 prefix:

```bash
ip -br link
ip -br -4 addr
```

For a direct connection, assign distinct addresses in the same subnet.
A gateway is optional for traffic between those two hosts. On the PC,
check which interface routes traffic to the robot:

```bash
read -rp "Robot wired IPv4 address: " robot_ip
ip route get "$robot_ip"
ping -c 3 "$robot_ip"
```

## Check ROS discovery and sample delivery

Prepare the [host environment](environment.md) on both machines. Use
matching ROS domain IDs and enable network discovery. If a DDS profile
selects a network interface explicitly, verify that the interface exists
on the host loading that profile.

Start the laser driver on the robot. On the PC, use the actual scan topic:

```bash
scan_topic=/scan
ros2 topic info "$scan_topic" --verbose
ros2 topic hz "$scan_topic"
```

The first command shows the discovered publishers and their QoS settings.
The second checks whether scan samples reach the PC. If a publisher is
visible but no samples arrive, check delivery locally on the robot and
compare publisher and subscriber reliability.

For the reference G1, the sensor pipeline exposes `/scan` and `/odom`.
For another platform, use its topics here and pass those names to the
navigation launch as `scan_topic` and `odom_topic`. Check the transform
using the base and odometry frames configured for that robot:

```bash
ros2 run tf2_ros tf2_echo odom base_footprint
```

The Unitree network configuration and `eth0` convention apply to the
reference G1. See the [Unitree ROS 2 setup](../src/unitree_ros2/) when
preparing that platform.