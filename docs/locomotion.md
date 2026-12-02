# Start locomotion on the reference Unitree G1

Choose one host and one backend for the session. The locomotion host is
independent of the host running Nav2. Both the Unitree LOCO executable and
the custom policy can run on the onboard Foxy computer or on a prepared
Humble PC connected to the G1.

For another mobile base, start its own base controller and connect it to
the common `/cmd_vel_mux` output. The reference G1 receives the adapted
command on `/cmd_vel_rlsar`.

For a stationary goal, perception or speech test, leave both G1 locomotion
backends stopped. The [sensor pipeline](hardware.md) can run separately.

## Prepare the selected host

Follow the [installation guide](installation.md) to install the SDK,
models and runtime required by the chosen backend. Build on the machine
that will run the executable:

```bash
cd ~/g1_ws
# Select the distribution installed on the locomotion host.
bash scripts/build_packages.sh locomotion --ros "$ROS_DISTRO"
source install/setup.bash
```

Source the [host environment](environment.md) before using `$ROS_DISTRO`.
For PC-hosted locomotion, complete the [wired network check](network.md).

## Start locomotion on the G1

The reference hardware script prepares the onboard Foxy environment and
uses `eth0`. Run one of the following commands.

**Unitree LOCO**

```bash
cd ~/g1_ws
bash scripts/launch_g1_hardware.sh locomotion loco
```

**Custom policy**

Before launching the custom policy, press **L2 and R2 simultaneously** on
the G1 controller and wait for Debug mode. If there is no audible
confirmation, check the robot's Debug-mode indicator. Then run:

```bash
cd ~/g1_ws
bash scripts/launch_g1_hardware.sh locomotion custom
```

## Start locomotion manually on the PC or robot

Identify the wired interface on the selected host. The reference G1 uses
`eth0`; the PC interface name depends on its network configuration.

```bash
ip -br addr
read -rp "Wired interface connected to the G1: " G1_IFACE
ip -br addr show dev "$G1_IFACE"
```

For Unitree LOCO:

```bash
ros2 run rl_sar rl_real_g1_edu23_unitree_loco \
  "$G1_IFACE" --real \
  --control-backend=unitree_loco \
  --max-motion-duration=0.0
```

For the custom policy, first select Debug mode as described above, then run:

```bash
ros2 run rl_sar rl_real_g1_edu23_unitree \
  "$G1_IFACE" --real
```

## Enter locomotion

In the terminal running the selected backend:

1. Press **0** for **Bring Up**.
2. Wait until bring-up completes and the G1 reaches its ready posture.
3. Press **1** for **Enter Locomotion**.

Keep the terminal available throughout the physical trial. Continue with
[hardware verification](hardware.md) and the selected [navigation deployment](deployment.md).