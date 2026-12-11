# Supplementary material for “Improving Low-Speed Humanoid Navigation through Odometry Correction and Command Compensation”

The study comprises 64 physical navigation trials with the Unitree G1 in two indoor scenarios, *Fire doors* and *Office corridor*. The mission-completion table and figure in the paper report how often each configuration reached the goal. The tables and figures below provide the trajectory measurements, endpoint residuals, and command publication windows used to interpret those outcomes.

## Navigation architecture

The navigation system architecture showing command execution, sensor and state adaptation, and the TF chain from map to LiDAR

![Unitree G1 navigation architecture](figures/g1_navigation_architecture.png)

## Navigation architecture

![Unitree G1 navigation architecture showing command execution, sensor and state adaptation, and the TF chain from map to LiDAR](figures/g1_navigation_architecture.png)

The navigation architecture integrates the Unitree G1 humanoid with the ROS 2 Navigation Stack (Nav2) through a modular closed-loop pipeline. It separates navigation planning, command selection, locomotion execution, sensor processing, state estimation, and localization.

Three complementary adaptation mechanisms are integrated into the architecture:

- **Temporal adaptation ($C_T$):** aligns sensor and state timestamps with ROS time.
- **Odometry correction ($C_O$):** corrects systematic errors in the robot's motion estimate.
- **Velocity-command compensation ($C_U$):** compensates for repeatable lateral and heading deviations during locomotion.

Command compensation and odometry correction can be enabled independently. This allows uncorrected and corrected configurations to be evaluated without redesigning the navigation stack.

### 1. Navigation planning and control

A navigation mission begins with a target pose expressed in the global `map` frame. Nav2 computes a global path and generates local velocity commands using:

- The occupancy map provided by the map server.
- Global localization provided by AMCL.
- Local odometry and estimated robot velocity.
- LiDAR observations integrated into the navigation costmaps.
- The configured planner, controller, and recovery behaviours.

The resulting velocity command is published on `/cmd_vel`.

### 2. Command selection

The command multiplexer (`twist_mux`) manages velocity requests originating from different sources.

| Command source | Topic | Purpose |
|---|---|---|
| Nav2 | `/cmd_vel` | Autonomous navigation |
| Teleoperation | `/cmd_vel_teleop` | Manual robot control |
| Calibration trials | `/cmd_vel_umbmark` | Controlled motion experiments |

The multiplexer selects an active command according to the configured priorities and timeouts. Its output is published on `/cmd_vel_mux`.

This mechanism allows autonomous navigation, manual control, and calibration experiments to share a common locomotion execution interface.

### 3. Optional velocity-command compensation

The velocity-command compensation module ($C_U$) addresses repeatable discrepancies between commanded and executed motion, particularly lateral drift and heading deviation during low-speed locomotion.

The correction modifies the requested velocity before it reaches the locomotion controller.

Depending on the selected calibration profile, the compensation can use:

- Constant correction models.
- Proportional correction models.
- Affine correction models.
- Velocity-dependent scaling of compensation terms.

The corrected command can be expressed generically as:

$$
\mathbf{u}_{c}
=
\mathbf{u}
+
\Delta\mathbf{u}(\mathbf{u};\boldsymbol{\theta}_U)
$$

where $\mathbf{u}$ is the requested velocity, $\Delta\mathbf{u}$ is the estimated compensation, and $\boldsymbol{\theta}_U$ contains the selected calibration parameters.

When command compensation is disabled, the module operates in pass-through mode:

$$
\mathbf{u}_{c} = \mathbf{u}
$$

The output interface `/cmd_vel_nav_scaled` remains available in both configurations, preserving compatibility with the downstream command pipeline.

### 4. Command interface and locomotion execution

The QoS adapter provides a compatible ROS 2 command interface between the navigation pipeline and the locomotion bridge.

The resulting velocity command is forwarded through:

`/cmd_vel_rlsar`

The locomotion bridge translates planar velocity requests into commands compatible with the selected locomotion backend.

Supported backends include:

- Native Unitree LOCO locomotion control.
- Custom reinforcement-learning locomotion policies.

The selected backend manages the robot's balance, joint coordination, stepping, and walking behaviour.

Nav2 remains independent of the internal joint-level locomotion implementation.

### 5. Robot state and sensor acquisition

During motion execution, the robot continuously provides odometry and LiDAR measurements.

These measurements serve two complementary purposes:

- Estimating the robot's motion and position.
- Observing the surrounding environment for localization and obstacle avoidance.

The resulting state and perception information closes the navigation control loop.

### 6. Temporal adaptation

Robot-generated timestamps may originate from a time reference that differs from ROS time.

The temporal adaptation mechanism ($C_T$) converts timestamps into the ROS time reference used by the navigation system.

This supports temporal consistency between:

- Odometry measurements.
- LiDAR observations.
- TF transformations.
- Localization estimates.
- Navigation state feedback.

Temporal adaptation is distinct from spatial odometry correction and velocity-command compensation. It addresses timestamp consistency rather than systematic motion deviations.

### 7. Optional odometry correction

The odometry correction mechanism ($C_O$) addresses systematic errors in the estimated planar motion of the robot.

For the DOG odometry pipeline, the relevant interfaces are:

| Interface | Topic |
|---|---|
| Uncorrected planar odometry | `/dog_odom_2d` |
| Calibrated odometry | `/odom_dog_calibrated` |

The navigation system can use either an uncorrected or a corrected odometry source, depending on the selected experimental configuration.

Odometry correction modifies the estimated motion of the robot. It does not directly modify the velocity commands sent to the locomotion controller.

This distinction allows odometry correction and command compensation to be evaluated independently.

### 8. LiDAR processing

The LiDAR processing pipeline transforms the acquired point cloud into a planar laser scan compatible with the navigation stack.

The resulting scan is published on `/scan` and distributed to:

- AMCL for map-based localization.
- Nav2 costmaps for obstacle detection and avoidance.

Sensor transformations are maintained through the ROS 2 TF framework.

### 9. Localization and navigation feedback

AMCL estimates the global pose of the robot by combining:

- The static occupancy map.
- Local odometry for motion prediction.
- LiDAR observations for measurement updates.

AMCL provides the `map -> odom` transformation, while the selected odometry pipeline provides the local motion estimate associated with `odom -> base_footprint`.

The navigation controller uses the updated localization, velocity estimates, and obstacle observations to continuously adjust its commands until the navigation goal is reached or the mission is terminated.

The complete process therefore operates as a closed-loop navigation system.

### 10. Transformation tree

The transformation chain connects the global navigation reference frame to the robot and its LiDAR sensor.

```text
map
 └── odom
      └── base_footprint
           └── pelvis
                └── torso_link
                     └── mid360_link
                          └── livox_frame
```

This organization enables localization, robot motion estimation, and sensor observations to be expressed in consistent coordinate frames.

### 11. Calibration configurations

The modular architecture supports independent activation of odometry correction and velocity-command compensation.

| Configuration | Odometry correction ($C_O$) | Command compensation ($C_U$) |
|---|:---:|:---:|
| Uncorrected baseline | Disabled | Disabled |
| Odometry-only | Enabled | Disabled |
| Command-only | Disabled | Enabled |
| Combined | Enabled | Enabled |

Temporal adaptation remains applicable whenever timestamp conversion is required by the selected sensor and state interfaces.

All configurations retain the same navigation, localization, and locomotion execution principles, allowing the effects of individual corrections to be investigated.

### 12. Calibration and experimental workflow

The calibration workflow separates parameter identification from runtime application.

1. Select the robot platform, locomotion backend, sensor configuration, and odometry source.
2. Disable the correction mechanisms under investigation to establish an uncorrected reference.
3. Execute controlled translation and rotation trials.
4. Measure discrepancies between commanded motion, executed motion, and odometric estimates.
5. Estimate the corresponding odometry and velocity-command correction parameters.
6. Store the identified parameters in reusable calibration profiles.
7. Enable the selected corrections during navigation.
8. Evaluate navigation performance under repeatable experimental conditions.

Calibration parameters should be associated with the robot platform, locomotion backend, and operating conditions under which they were identified.

The architecture allows previously identified corrections to be reused, disabled, or replaced without repeating the calibration trials for every navigation mission.

### 13. Enabling and disabling calibration

Velocity-command compensation and odometry correction are independently configurable.

#### Velocity-command compensation

The locomotion calibration node uses the following parameter:

| Parameter | Value | Behaviour |
|---|---|---|
| `enable_calibration` | `false` | Unmodified velocity-command forwarding |
| `enable_calibration` | `true` | Apply the selected compensation profile |

The global bringup exposes this setting through:

```text
enable_locomotion_calibration:=false
enable_locomotion_calibration:=true
```

The active configuration can be inspected with:

```bash
ros2 param get /locomotion_calibration_node enable_calibration
```

When disabled, the calibration node preserves its input and output interfaces and forwards the velocity command without applying compensation.

#### Odometry correction

The G1 hardware configuration provides different odometry sources.

| Odometry source | Description |
|---|---|
| `dog` | Uncorrected DOG odometry |
| `dogc` | Calibrated DOG odometry |

Example hardware configurations:

```bash
# Uncorrected DOG odometry
bash scripts/launch_g1_hardware.sh hardware livox dog

# Calibrated DOG odometry
bash scripts/launch_g1_hardware.sh hardware livox dogc
```

The DOG odometry calibration node exposes its correction state through:

```bash
ros2 param get /dog_odom_calibration_node enable_calibration
```

The odometry source and command-compensation setting should be selected independently according to the experimental configuration.

#### Experimental configuration matrix

| Configuration | Odometry source | `enable_locomotion_calibration` |
|---|---|---|
| Uncorrected baseline | `dog` | `false` |
| Odometry-only | `dogc` | `false` |
| Command-only | `dog` | `true` |
| Combined | `dogc` | `true` |

The parameters should be configured before launching the corresponding experiment. Runtime parameter changes should only be used when explicitly supported by the implementation.

## Mission completion

The table below reproduces the mission outcomes reported in the paper. Each entry gives the number of missions that reached the goal over all trials assigned to that condition. Combined and Odom-only use the same calibrated odometry. Command compensation is enabled in Combined and disabled in Odom-only. Dog uses uncorrected odometry, and `g1_nav` is the external navigation baseline.

| Scenario | Nominal forward speed limit (m/s) | Combined | Odom-only | Dog | `g1_nav` |
|---|---:|---:|---:|---:|---:|
| Fire doors | 0.12 | 3/3 | 1/3 | 1/3 | 2/3 |
| Fire doors | 0.30 | 5/5 | 4/5 | 3/5 | 2/5 |
| Office corridor | 0.12 | 3/3 | 2/3 | 2/3 | 0/3 |
| Office corridor | 0.30 | 4/5 | 4/5 | 2/5 | 3/5 |
| **Total** | | **15/16** | **11/16** | **8/16** | **7/16** |
| **Completion rate** | | **93.75%** | **68.75%** | **50.00%** | **43.75%** |

## Supplementary tables

### Table S1. Trajectory diagnostics across all 64 trials

Each row reports group medians of per-trial root mean square errors (RMSEs) over the command publication window. Both metrics were available for all trials, including unsuccessful missions.

- **D_plan** measures the deviation of the AMCL position from the segments of the initial plan. A trial that ends early may cover only a short portion of the route.
- **D_OA** measures position disagreement between navigation odometry and AMCL after initial planar alignment. It describes consistency between the two estimates.

| Scenario | Speed limit (m/s) | Configuration | Trials | D_plan (m) | D_OA (m) |
|---|---:|---|---:|---:|---:|
| Fire doors | 0.12 | Combined | 3 | 0.153 | 0.702 |
| Fire doors | 0.12 | Odom-only | 3 | 0.144 | 0.503 |
| Fire doors | 0.12 | Dog | 3 | 0.311 | 1.174 |
| Fire doors | 0.12 | `g1_nav` | 3 | 0.176 | 1.450 |
| Fire doors | 0.30 | Combined | 5 | 0.207 | 0.804 |
| Fire doors | 0.30 | Odom-only | 5 | 0.247 | 0.815 |
| Fire doors | 0.30 | Dog | 5 | 0.273 | 1.132 |
| Fire doors | 0.30 | `g1_nav` | 5 | 0.954 | 1.360 |
| Office corridor | 0.12 | Combined | 3 | 0.131 | 1.056 |
| Office corridor | 0.12 | Odom-only | 3 | 0.190 | 1.314 |
| Office corridor | 0.12 | Dog | 3 | 0.159 | 2.045 |
| Office corridor | 0.12 | `g1_nav` | 3 | 0.162 | 0.838 |
| Office corridor | 0.30 | Combined | 5 | 0.166 | 1.474 |
| Office corridor | 0.30 | Odom-only | 5 | 0.198 | 1.345 |
| Office corridor | 0.30 | Dog | 5 | 0.228 | 1.757 |
| Office corridor | 0.30 | `g1_nav` | 5 | 0.149 | 1.517 |

[Open Table S1 as CSV](tables/S1_trajectory_diagnostics.csv)

### Table S2. Terminal AMCL residuals relative to the initial-plan endpoint

The terminal pose is the latest AMCL sample at or before the end of the command publication window, with a maximum sample age of 2 s. Position and heading residuals are measured relative to the endpoint of the first recorded plan.

Both medians in each row use the same trials with jointly valid position and heading measurements. The **Valid / total** column gives this count for each condition. Across the campaign, 37 of 64 trials met both validity criteria. The subset includes unsuccessful missions, so a large residual can reflect termination before the robot reached its goal.

| Scenario | Speed limit (m/s) | Configuration | Valid / total | Median position residual (m) | Median heading residual (°) |
|---|---:|---|---:|---:|---:|
| Fire doors | 0.12 | Combined | 1/3 | 0.220 | 9.94 |
| Fire doors | 0.12 | Odom-only | 1/3 | 0.270 | 4.67 |
| Fire doors | 0.12 | Dog | 1/3 | 0.213 | 7.93 |
| Fire doors | 0.12 | `g1_nav` | 3/3 | 0.224 | 21.94 |
| Fire doors | 0.30 | Combined | 4/5 | 0.222 | 8.83 |
| Fire doors | 0.30 | Odom-only | 2/5 | 0.236 | 9.16 |
| Fire doors | 0.30 | Dog | 3/5 | 0.277 | 13.21 |
| Fire doors | 0.30 | `g1_nav` | 4/5 | 5.847 | 28.88 |
| Office corridor | 0.12 | Combined | 2/3 | 0.249 | 4.05 |
| Office corridor | 0.12 | Odom-only | 2/3 | 0.433 | 80.15 |
| Office corridor | 0.12 | Dog | 2/3 | 0.304 | 8.51 |
| Office corridor | 0.12 | `g1_nav` | 1/3 | 4.910 | 112.85 |
| Office corridor | 0.30 | Combined | 1/5 | 0.256 | 6.61 |
| Office corridor | 0.30 | Odom-only | 4/5 | 0.273 | 71.70 |
| Office corridor | 0.30 | Dog | 2/5 | 0.389 | 4.55 |
| Office corridor | 0.30 | `g1_nav` | 4/5 | 0.210 | 19.56 |

[Open Table S2 as CSV](tables/S2_terminal_residuals.csv)

### Table S3. Positioning relative to representative research and software

This table summarizes the approaches discussed in the paper's Related Work section. Of the external systems listed, `g1_nav` was run on the physical G1 in the same corridor scenarios. Its measured outcomes appear in the mission-completion table above.

| Work or software | Technical approach | Relationship to this study |
|---|---|---|
| Hornung et al. | Anytime search for feasible humanoid footsteps under locomotion constraints | Provides a footstep-planning reference. In our trials, the native locomotion controller executed planar velocity commands. |
| `g1_nav` | ROS 2 navigation with Unitree odometry, Nav2, AMCL, and a native locomotion interface | Direct experimental baseline for comparing complete G1 navigation configurations. |
| G1Pilot | G1 path planning, native locomotion control, and MOLA-based odometry integration | Provides an alternative G1 architecture connecting planning, estimation, and locomotion. |
| dimOS G1 | G1 software integration with a documented legacy navigation example | Provides a software reference for G1 navigation integration. |
| HEAD | Learned hand and eye targets coupled with whole-body motion execution | Addresses navigation and manipulation through whole-body control. |
| EgoNav | A trajectory prior learned from human data and receding-horizon control | Provides a learned approach to trajectory generation and local humanoid navigation. |
| MOLA | LiDAR-based odometry, map processing, and localization | Provides an alternative estimation component for a future controlled odometry comparison. |
| **This work** | **Temporal adaptation, odometry correction, and velocity-command compensation within a Nav2–AMCL system using native G1 locomotion** | **Evaluates mission completion in 64 physical trials and isolates the contribution of command compensation with calibrated odometry held fixed.** |

## Trajectory diagnostics

### Figure S1. Deviation from the initial plan

![Per-trial deviation from the initial plan across all mission outcomes](figures/initial_plan_deviation_rmse_m_all_outcomes.png)

Each point gives one trial's RMSE of the distance from the AMCL position to the segments of the initial plan. Horizontal bars show group medians. An unsuccessful mission can have a small deviation if the robot followed only the first part of the route.

### Figure S2. Aligned odometry–AMCL disagreement across all trials

![Per-trial odometry–AMCL position disagreement across all outcomes](figures/used_odom_amcl_rmse_m_all_outcomes.png)

Each point gives the position RMSE between navigation odometry (`/odom`) and AMCL after initial planar alignment. Horizontal bars show group medians. AMCL uses odometric motion information, so this metric describes agreement between two coupled estimates.

### Figure S3. Aligned odometry–AMCL disagreement among successful missions

![Odometry–AMCL position disagreement for trials that reached the goal](figures/used_odom_amcl_rmse_m_success_only.png)

This figure uses the same metric as Figure S2 and includes only trials that reached the goal. Counts give the number of valid measurements among successful trials. A group with no successful trial has no estimate.

## Endpoint diagnostics

The reference is the endpoint of the initial plan. The terminal pose is the latest AMCL sample at or before the end of the command publication window, subject to a maximum age of two seconds. Figures S4 and S5 apply validity filtering separately to position and heading. Table S2 uses the subset with both measurements available, so its counts can differ from those in the figures.

### Figure S4. Terminal position residual

![Terminal AMCL position residual relative to the initial-plan endpoint](figures/final_position_residual_m_all_outcomes.png)

Points show the distance in metres between the terminal AMCL position and the initial-plan endpoint. The figure includes completed and unsuccessful missions with a valid position measurement. A large residual can therefore reflect a mission that ended far from its destination.

### Figure S5. Terminal heading residual

![Terminal AMCL heading residual relative to the initial-plan endpoint orientation](figures/final_orientation_residual_deg_all_outcomes.png)

Points show the terminal heading residual in degrees relative to the orientation of the initial-plan endpoint. Counts give the number of valid heading measurements in each group.

## Command publication windows

### Figure S6. Recorded command activity across all 64 trials

![Command publication windows with trial identifiers and mission outcomes](figures/command_windows_all_outcomes.png)

Each window extends from the first to the last recorded `/cmd_vel` message. It includes zero commands and internal gaps. Numbers identify trials within each group, and marker shapes distinguish reached, aborted, and canceled missions. The duration describes the recorded command stream and can include stationary periods.

## Physical observations

### Figure S7. Physical progress and displayed position with Dog odometry

![Physical robot and RViz display during a Dog-odometry trial](figures/dog_pose_discrepancy_frame.png)

During the second Dog-odometry sequence, the robot passes a corridor landmark while its displayed position in RViz remains behind it. The discrepancy is visible from [1:01 in the supplementary video](https://youtu.be/u7pgh_THB2I?t=61).

### Figure S8. Lateral deviation during straight-walking calibration

[![Six straight-walking calibration trajectories relative to the intended 4 m route](figures/straight_with_pads.png)](figures/straight_with_pads.pdf)

or

[View Figure S8 — Straight-walking calibration trajectories (PDF)](figures/straight_with_pads.pdf)

The six trajectories were reconstructed from ROS bag recordings of straight-walking calibration trials with foot pads and command compensation disabled. Coordinates are relative to each trial's starting position. The dashed line marks the intended 4 m route. The repeated departure to the same side illustrates the lateral deviation that motivated command compensation.