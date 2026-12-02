# Social navigation

The [system launcher](../src/social_navigation_bringup/launch/system.launch.py)
connects perception, social decisions, collaboration, navigation and speech.
Its [launch directory](../src/social_navigation_bringup/launch/) contains
the individual subsystem entry points.

Prepare a saved map and the [sensor inputs](hardware.md). For the reference
hybrid deployment, the G1 supplies RGB-D and plays speech, while the
Humble PC runs inference, perception, collaboration and Nav2. For another
platform, select `platform:=generic` and connect its sensors, velocity
controller and any audio resources required by the experiment.

## Social navigation architecture

![Social perception, temporal interpretation, collaboration and execution during an encounter](../img/architecture/social-navigation.svg)

Perception produces person tracks and social zones. Temporal interpretation
uses observation freshness and encounter history. The collaboration manager
uses the resulting state and dialogue events to decide when to hold,
replan or resume. The navigation goal gate mediates access to Nav2 for
the social profiles.

| Question | Component |
|---|---|
| Is the person tracked and is usable depth available? | [Social perception](../src/g1_social_perception/) |
| Who decides when to wait, replan or resume? | [Collaboration manager](../src/g1_robot_collaboration/) |
| Which component handles the public navigation goal? | [Navigation goal gate in social_nav2](../src/social_nav2/) |
| Where are dialogue and announcements handled? | [HRI](../src/g1_hri/) and [explainability](../src/g1_robot_explainability/) |
| Where are the social costmap components? | [Social costmap](../src/g1_social_costmap/) |

<details>
<summary>View the research poster and encounter scenarios</summary>

![Research poster on humanoid navigation, verbal interaction and permission-based decisions](../img/architecture/social-navigation-poster.png)

</details>

## Choose the profile and interaction policy

| Example | What to observe |
|---|---|
| `profile:=C interaction:=none` | Detection, intrusion announcement, hold, clearance or replanning, and resumption |
| `profile:=C interaction:=dialogue` | The C navigation configuration with dialogue available during an encounter |
| `profile:=D interaction:=none` | D navigation and camera obstacle inputs with the announcement-only policy |
| `profile:=D interaction:=dialogue` | Negotiation, permission, and any directional constraint used for passing |

Record both settings for each trial. A profile identifies the navigation
configuration. The interaction option determines whether dialogue is
available. Dialogue additionally requires a microphone and ASR on the
dialogue host and a working speech output on the speech host.

## Start the reference experiment with the script

On the G1, start the sensors:

```bash
cd ~/g1_ws
bash scripts/launch_g1_hardware.sh hardware livox dogc
```

Configure `scripts/launch_social_navigation.sh` on both hosts for the
experiment. For the reference Spanish goal-and-speech test, select
profile C, `dialogue`, `modular_cd` on the collaboration host, and
`language:=es` on both hosts. Keep locomotion stopped for this test.

```bash
# G1 terminal: speech and camera transport
bash ~/g1_ws/scripts/launch_social_navigation.sh --show-args hybrid robot
bash ~/g1_ws/scripts/launch_social_navigation.sh --run hybrid robot
```

```bash
# PC terminal: perception, collaboration, dialogue and Nav2
bash ~/g1_ws/scripts/launch_social_navigation.sh --show-args hybrid pc
bash ~/g1_ws/scripts/launch_social_navigation.sh --run hybrid pc
```

Check `RESOLVED EXPERIMENT ARGUMENTS` on each machine. Keep both launch
terminals open during the test.

## Direct ROS launch for a custom C/D run

Use this alternative when selecting the profile, language or interaction
policy directly. The example uses the reference G1 hardware and a map
located on the PC. Set `profile`, `interaction` and `language` consistently
in both terminals. Stop any previous system launch before starting another
instance for the same host.

**G1 terminal**

```bash
profile=C
interaction=dialogue
language=es

ros2 launch social_navigation_bringup system.launch.py \
  platform:=g1 profile:="$profile" interaction:="$interaction" \
  deployment:=pc_perception host:=robot ros_distro:=foxy \
  camera_host:=robot camera_transport:=compressed \
  identity_backend:=yolo_track enable_yolo:=false \
  language:="$language" navigation_mode:=nav2 \
  enable_visualization:=false
```

**Humble PC terminal**

```bash
profile=C
interaction=dialogue
language=es
map_file="$HOME/g1_ws/maps/mic.yaml"

test -r "$map_file" &&
ros2 launch social_navigation_bringup system.launch.py \
  platform:=g1 profile:="$profile" interaction:="$interaction" \
  deployment:=pc_perception host:=pc ros_distro:=humble \
  camera_host:=robot camera_transport:=compressed \
  identity_backend:=yolo_track enable_yolo:=true \
  language:="$language" collaboration_manager_type:=modular_cd \
  demo_robot_only_single_yes:=true anticipatory_planning_enabled:=false \
  navigation_mode:=nav2 map:="$map_file" \
  odom_topic:=/odom scan_topic:=/scan \
  controller:=dwb navigation_speed:=0.30 \
  start_visual_odometry:=true enable_locomotion_calibration:=true \
  forward_lateral_compensation_profile:=affine \
  forward_heading_compensation_profile:=zero \
  enable_visualization:=true enable_social_rviz:=true
```

For C with announcements only, use `interaction=none` on both hosts.
For a negotiated D trial, use `profile=D` and `interaction=dialogue`.
The physical G1 can keep the same RGB-D hardware running between C and D.

## Stationary goal and speech test

1. Keep the G1 locomotion backend stopped. Start hardware and both software
   instances. Check the scan and odometry on the PC.
2. Set the initial pose in RViz. Confirm that the public action
   `/navigate_to_pose` is available.
3. Send a reachable **Nav2 Goal** through the public action. In profile C,
   check that the goal gate receives it.
4. Listen for the goal announcement in the selected language. On the G1,
   check that Piper's `MESSAGES_RX` and `SPOKEN` counters increase.
5. Cancel the goal after observing the announcement. Record goal receipt,
   the spoken language and cancellation as the outcomes of this test.

For diagnosis, observe the text request on `/explainability/text` and
speech status on `/explainability/speech_status`. This distinguishes a
missing announcement request from a request received by the speech host
but not played.

## Observe a physical encounter

Before the trial, use the [locomotion procedure](locomotion.md) for the
reference G1 or start the base controller for the selected platform.
Confirm that RGB and aligned depth reach the perception host and that a
person in view produces detections.

```bash
# Reference PC with compressed remote RGB
ros2 topic hz /perception/transport/color
ros2 topic hz /perception/ingress/aligned_depth/image_raw

# Inspect the active social, speech and interaction topics.
ros2 topic list -t | grep -E 'social_navigation|social_perception|explainability|/hri/'
```

For an announcement-only trial, record the person entering the robot's
path, the stop and announcement, then clearance or replanning and
resumption toward the original goal.

For a dialogue trial, also record the question, recognized response,
permission decision and any agreed passing side. A spoken side preference
and confirmation that a directional costmap mask is operational are
separate events. If the mask is unavailable, the intended fallback is
autonomous route selection once the remaining resume conditions are met.
Verify the actual transition in the recording.

Observe idle and active navigation separately. An intrusion while
navigation is idle and a subsequent goal with the same person still
present represent two different navigation contexts.

Use the [social trial recorder](../scripts/record_social_trial.sh) and the
[stationary-person protocol](../protocol_stationary_person.md) for
repeatable encounters.