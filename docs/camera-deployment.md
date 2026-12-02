# Choose a navigation task and camera deployment

Use `social_navigation_bringup/system.launch.py` for mapping, navigation
and social navigation. Choose the task first, then identify the hosts that
acquire images, run inference and fuse detections with depth.

`platform` selects the robot integration. `deployment` assigns software
roles. `camera_host` identifies the machine running the camera driver.
`host` identifies the machine executing the current launch command.

## Choose a task

| Task | System arguments | Required inputs and checks |
|---|---|---|
| Create a map | `profile:=A navigation_mode:=slam interaction:=none` | Laser scan, odometry and TF. Disable YOLO and visual odometry. Save the map before stopping SLAM. |
| Navigate on a saved map | `profile:=A navigation_mode:=nav2 interaction:=none` | The same LiDAR inputs, a map YAML and an initial pose. |
| Navigate with camera obstacles | `profile:=B navigation_mode:=nav2 interaction:=none` | Start the camera obstacle source. Check the observation topic consumed by the Nav2 costmap. Configure YOLO startup according to the experiment. |
| Run social navigation | `profile:=C navigation_mode:=nav2` | RGB, aligned depth, CameraInfo and person detections. Choose `interaction:=none` or `interaction:=dialogue`. |
| Run social navigation with camera obstacles | `profile:=D navigation_mode:=nav2` | The C perception inputs and the camera obstacle input to Nav2. Choose the interaction policy separately. |

For a generic base, start the robot's drivers and select `platform:=generic`.
For the reference G1, select `platform:=g1` and start the required sensor
pipelines. LiDAR and odometry source selection are independent of camera
placement. See [hardware and sensor inputs](hardware.md).

## Choose camera and processing hosts

Start one driver per physical camera. The following matrix describes C/D
deployments with YOLO on the assigned inference host. “Robot” means the
onboard computer. The reference camera is a RealSense providing RGB and
aligned depth.

| Deployment | Camera driver | YOLO | Depth fusion | Required system launch instances |
|---|---|---|---|---|
| `pc_all` | PC | PC | PC | PC. Camera data stays local. |
| `pc_all` | Robot | PC | PC | Robot for remote RGB transport and PC for processing. |
| `robot_all` | Robot | Robot | Robot | Robot. A PC can additionally run visualization. |
| `robot_all` | PC | Robot | Robot | PC for remote RGB transport and robot for processing. |
| `pc_perception` | PC | PC | PC | PC for processing and robot for speech when required. |
| `pc_perception` | Robot | PC | PC | Robot for RGB transport and speech, PC for perception and navigation. This is the reference hybrid deployment. |
| `robot_perception` | Robot | PC | Robot | PC for YOLO and navigation, robot for fusion and speech. Depth stays onboard. |
| `robot_perception` | PC | PC | Robot | PC for YOLO and navigation, robot for fusion and speech. Aligned depth and CameraInfo must reach the robot. |

### Image transport

| Consumer input | Topic in the reference configuration |
|---|---|
| Local RGB | `/camera/camera/color/image_raw` |
| Local aligned depth | `/camera/camera/aligned_depth_to_color/image_raw` |
| Local aligned-depth CameraInfo | `/camera/camera/aligned_depth_to_color/camera_info` |
| Remote raw RGB | `/perception/ingress/color/image_raw` |
| Decoded remote RGB with `camera_transport:=compressed` | `/perception/transport/color` |
| Remote aligned depth | `/perception/ingress/aligned_depth/image_raw` |
| Remote aligned-depth CameraInfo | `/perception/ingress/aligned_depth/camera_info` |

For remote compressed RGB, use `camera_transport:=compressed` on both
hosts. The camera host encodes RGB and the remote consumer receives the
decoded image. Depth and CameraInfo follow their own ingress paths.
The B/D camera obstacle source also has its own costmap observation topic.

For a different RGB-D camera, connect its color, aligned-depth and
calibration streams to the inputs expected by the selected consumers.
Check the image frame IDs and the camera-to-base transform.

## Start the reference hybrid deployment

Prepare the [host environments](environment.md) and check the
[network connection](network.md). The map YAML and its image must be
accessible on the Nav2 host. For dialogue in the reference deployment,
the Humble PC owns the ROS4HRI dialogue role and the G1 owns speech.

Use these script commands when its configured profile and interaction
match the desired experiment:

```bash
# G1
cd ~/g1_ws
bash scripts/launch_social_navigation.sh --run hybrid robot
```

```bash
# PC
cd ~/g1_ws
bash scripts/launch_social_navigation.sh --show-args hybrid pc
bash scripts/launch_social_navigation.sh --run hybrid pc
```

For another row in the matrix, use the direct entry point. Set the same
`profile`, `interaction`, `platform`, `deployment`, `camera_host`,
`camera_transport` and `language` on both participating hosts. Set `host`
and `ros_distro` for the local machine. See [deployment](deployment.md)
and the [paired social launch example](social-navigation.md).

## Profile B with YOLO in standby

On the reference Humble PC, the following configuration enables the YOLO
worker and requests that inference start in standby. Use it when testing
on-demand inference. Start the camera and its required transport first.

```bash
ros2 launch social_navigation_bringup system.launch.py \
  platform:=g1 profile:=B interaction:=none \
  deployment:=pc_perception host:=pc ros_distro:=humble \
  camera_host:=robot camera_transport:=compressed \
  identity_backend:=yolo_track \
  enable_yolo:=true start_inference_enabled:=false \
  navigation_mode:=nav2 map:="$HOME/g1_ws/maps/mic.yaml" \
  controller:=dwb navigation_speed:=0.30 \
  start_visual_odometry:=true enable_locomotion_calibration:=true \
  forward_lateral_compensation_profile:=affine \
  forward_heading_compensation_profile:=zero \
  enable_visualization:=true enable_social_rviz:=false \
  enable_ros4hri_visualization:=false enable_raw_image_visualization:=false
```

`enable_yolo` and `start_inference_enabled` control different stages.
The first enables the inference component on its assigned host. The second
sets its initial inference state. Check the camera obstacle input separately,
including during a standby experiment.

## Verify the selected route

On the acquisition host, check the original RGB and aligned-depth topics.
On the consumer host, check the topics from the transport table. Run each
streaming check separately and stop it with Ctrl+C.

```bash
# Reference camera host
ros2 topic hz /camera/camera/color/image_raw
ros2 topic hz /camera/camera/aligned_depth_to_color/image_raw

# Reference PC receiving compressed RGB and remote depth
ros2 topic hz /perception/transport/color
ros2 topic hz /perception/ingress/aligned_depth/image_raw
ros2 node info /person_depth_fusion
```

An earlier offline Humble check used `profile:=C`, `deployment:=pc_all`,
`camera_host:=pc`, `identity_backend:=multimodal` and `enable_yolo:=false`.
With the robot powered off, `/person_appearance_extraction` subscribed to
local color and `/person_depth_fusion` subscribed to local aligned depth
and CameraInfo. That check established the local subscription names.

To validate a physical route, check sample delivery on the consumer host.
With a detection source active and a person in view, inspect
`/social_perception/detections_3d`. Record the camera host, deployment and
transport alongside the result.