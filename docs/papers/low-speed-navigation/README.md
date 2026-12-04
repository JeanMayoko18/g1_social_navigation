# Supplementary material for “Improving Low-Speed Humanoid Navigation through Odometry Correction and Command Compensation”

The study comprises 64 physical navigation trials with the Unitree G1 in two indoor scenarios, *Fire doors* and *Office corridor*. The mission-completion table and figure in the paper report how often each configuration reached the goal. The tables and figures below provide the trajectory measurements, endpoint residuals, and command publication windows used to interpret those outcomes.

## Navigation architecture

The navigation system architecture showing command execution, sensor and state adaptation, and the TF chain from map to LiDAR

![Unitree G1 navigation architecture](figures/g1_navigation_architecture.png)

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