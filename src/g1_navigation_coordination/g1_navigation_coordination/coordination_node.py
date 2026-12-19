"""ROS entry point for G1 coordination."""

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener
from nav_msgs.msg import Path
from math import isfinite, hypot
from typing import Optional
import json
from uuid import uuid4
from std_msgs.msg import String

from g1_social_msgs.msg import (
    ModeCNavigationResumed,
    PathClearanceObservation,
    PersonDetectionArray,
    ExecutedDetourBlock,
)

from .navigation import (
    LidarTarget,
    LidarTracker,
    BlockedPathObservation,
    LidarTrackingUpdate,
    classify_route_progress,
    RouteProgress,
    Corridor,
    select_path_obstacle,
)

from .ros_adapters import (
    NavigationPathHistory,
    PersonObservationFrame,
    YoloInferenceClient,
    ModeCoordination,
    LidarScanFrame,
    classify_path_scan,
    convert_lidar_scan,
    convert_person_observations,
    observe_path_at_scan,
    NavigationPathObservation,
    DetourGeometryMixin,
)

from .navigation_runtime import NavigationRuntime
from .om_supervisor import (
    NavigationTransition, 
    OMSupervisor,
    DialogueReason, 
    DialogueRequest, 
    SocialModeTransition
)
from .uamm import AssociationPolicy

class CoordinationNode(DetourGeometryMixin, Node):
    """Connect ROS observations to the coordination modules."""

    def __init__(self) -> None:
        super().__init__("g1_coordination")

        self._max_gap_m = self.declare_parameter(
            "lidar.max_gap_m", 0.15
        ).value
        self._min_group_points = self.declare_parameter(
            "lidar.min_group_points", 2
        ).value

        max_scan_age_s = self.declare_parameter(
            "lidar.max_scan_age_s", 0.5
        ).value
        if not isfinite(max_scan_age_s) or max_scan_age_s <= 0:
            raise ValueError("lidar.max_scan_age_s must be finite and positive")

        self._max_scan_age_ns = int(max_scan_age_s * 1_000_000_000)
        association_distance_m = self.declare_parameter(
            "lidar.association_distance_m", 0.35
        ).value
        track_timeout_s = self.declare_parameter(
            "lidar.track_timeout_s", 1.0
        ).value
        history_duration_s = self.declare_parameter(
            "lidar.history_duration_s", 4.0
        ).value

        self._tracker = LidarTracker(
            association_distance_m=association_distance_m,
            track_timeout_ns=int(track_timeout_s * 1_000_000_000),
            history_duration_ns=int(history_duration_s * 1_000_000_000),
        )

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)

        path_topic = self.declare_parameter(
            "path.topic", "transformed_global_plan"
        ).value
        max_path_age_s = self.declare_parameter(
            "path.max_age_s", 0.5
        ).value
        self._max_path_age_ns = int(max_path_age_s * 1_000_000_000)

        self._max_path_distance_m = self.declare_parameter(
            "path.max_robot_distance_m", 0.5
        ).value
        self._lookahead_m = self.declare_parameter(
            "path.lookahead_m", 2.0
        ).value
        self._half_width_m = self.declare_parameter(
            "path.half_width_m", 0.35
        ).value

        self._path_history = NavigationPathHistory()
        self._path_target: Optional[LidarTarget] = None
        self._initial_blocked_path: Optional[BlockedPathObservation] = None
        self._initial_path_obstruction_stamp_ns: Optional[int] = None

        self._path_subscription = self.create_subscription(
            Path,
            path_topic,
            self._path_history.record,
            10,
        )

        self._camera_permitted = self.declare_parameter(
            "verification.camera_permitted", True
        ).value

        self._runtime = self._create_navigation_runtime()
        self._dialogue_permitted = self.declare_parameter(
            "dialogue_permitted", False
        ).value

        self._mode_coordination = ModeCoordination(
            self,
            initial_mode=self._runtime.navigation_mode,
            on_dialogue_requested=self._on_dialogue_requested,
            on_observation_insufficient=(
                self._on_mode_c_observation_insufficient
            ),
        )
        
        self._mode_coordination.bind_dialogue_completion(
            self._runtime.on_dialogue_finished,
            on_directional_recovery=self._runtime.on_directional_recovery,
        )

        self._runtime_timer = self.create_timer(0.1, self._on_runtime_timer)

        self._mode_c_resume: Optional[ModeCNavigationResumed] = None
        self._resume_origin: Optional[NavigationPathObservation] = None
        
        self._route_min_progress_m = self.declare_parameter(
            "route_progress.min_progress_m", 0.25
        ).value
        self._route_on_path_m = self.declare_parameter(
            "route_progress.on_path_m", 0.15
        ).value
        self._route_detour_offset_m = self.declare_parameter(
            "route_progress.detour_offset_m", 0.35
        ).value

        self._route_progress = RouteProgress.INSUFFICIENT
        self._detour_count = 0

        self._engaged_ns = 0
        self._executed_block = None
        self._last_block_image_ns = 0
        self._block_pub = self.create_publisher(
            ExecutedDetourBlock,
            "/coordination/executed_detour_block",
            10,
        )

        self._resume_subscription = self.create_subscription(
            ModeCNavigationResumed,
            "/coordination/mode_c_navigation_resumed",
            self._on_mode_c_navigation_resumed,
            10,
        )
        self._last_tracking_update: Optional[LidarTrackingUpdate] = None
        
        self._path_clearance_pub = self.create_publisher(
            PathClearanceObservation,
            "/coordination/path_clearance",
            10,
        )
        self._scan_subscription = self.create_subscription(
            LaserScan,
            "/scan",
            self._on_scan,
            qos_profile_sensor_data,
        )

        persons_topic = self.declare_parameter(
            "verification.persons_topic",
            "/social_perception/detections_identified_odom",
        ).value

        max_depth_skew_s = self.declare_parameter(
            "association.max_depth_skew_s", 0.10
        ).value
        if not isfinite(max_depth_skew_s) or max_depth_skew_s < 0:
            raise ValueError(
                "association.max_depth_skew_s must be finite and non-negative"
            )

        self._max_depth_skew_ns = int(max_depth_skew_s * 1_000_000_000)
        self._persons_subscription = self.create_subscription(
            PersonDetectionArray,
            persons_topic,
            self._on_person_detections,
            qos_profile_sensor_data,
        )

    def _create_navigation_runtime(self) -> NavigationRuntime:
        """Configure obstacle verification and connect the YOLO service."""
        def seconds_to_ns(name: str, default_s: float) -> int:
            seconds = self.declare_parameter(name, default_s).value
            if not isfinite(seconds) or seconds < 0:
                raise ValueError(f"{name} must be finite and non-negative")
            return int(seconds * 1_000_000_000)

        policy = AssociationPolicy(
            max_distance_m=self.declare_parameter(
                "association.max_distance_m", 0.60
            ).value,
            min_detection_score=self.declare_parameter(
                "association.min_detection_score", 0.70
            ).value,
            max_sensor_skew_ns=seconds_to_ns(
                "association.max_sensor_skew_s", 0.15
            ),
            max_observation_age_ns=seconds_to_ns(
                "association.max_observation_age_s", 2.5
            ),
            max_frame_gap_ns=seconds_to_ns(
                "association.max_frame_gap_s", 1.5
            ),
            required_observations=self.declare_parameter(
                "association.required_observations", 3
            ).value,
        )

        self._max_sensor_skew_ns = policy.max_sensor_skew_ns

        supervisor = OMSupervisor(
            timeout_s=self.declare_parameter(
                "verification.timeout_s", 8.0
            ).value,
            retry_delay_s=self.declare_parameter(
                "verification.retry_delay_s", 5.0
            ).value,
        )

        yolo = YoloInferenceClient(
            self,
            service_name=self.declare_parameter(
                "yolo.service_name",
                "/person_yolo_track_source/set_inference_enabled",
            ).value,
            service_timeout_s=self.declare_parameter(
                "yolo.service_timeout_s", 1.0
            ).value,
        )

        return NavigationRuntime(
            supervisor=supervisor,
            yolo=yolo,
            policy=policy,
            standby_retry_s=self.declare_parameter(
                "yolo.standby_retry_s", 1.0
            ).value,
        )

    def _observe_executed_block(self, msg: PersonDetectionArray) -> None:
        """Associate a post-engagement obstacle on the current route with one person."""
        resume = self._mode_c_resume
        target = self._path_target
        stamp = msg.image_header.stamp
        image_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        now = self.get_clock().now().nanoseconds

        # An old image must not replace newer evidence. A future image cannot
        # contribute a watermark, since that would suppress later valid images.
        if image_ns <= self._last_block_image_ns or image_ns > now:
            return

        self._last_block_image_ns = image_ns
        previous = self._executed_block
        self._executed_block = None

        if (
            resume is None
            or target is None
            or self._detour_count != 2
            or self._route_progress != RouteProgress.DETOUR_ENGAGED
            or self._engaged_ns <= 0
            or min(image_ns, target.scan_stamp_ns) <= self._engaged_ns
            or not 0 <= now - target.scan_stamp_ns <= self._max_scan_age_ns
            or now - image_ns > self._max_scan_age_ns
            or abs(image_ns - target.scan_stamp_ns) > self._max_sensor_skew_ns
            or msg.processing_stage != msg.IDENTITY
            or not msg.identity_evaluated
            or not msg.source_observation_complete
            or msg.source_detection_count != len(msg.candidates)
            or not msg.tracking_session_id
            or msg.header.frame_id != "odom"
        ):
            return

        matches = []
        policy = self._block_association
        for person in msg.candidates:
            position = person.position
            meta = position.metadata
            depth = person.depth_evidence
            position_ns = (
                meta.header.stamp.sec * 1_000_000_000
                + meta.header.stamp.nanosec
            )

            # Incomplete geometry prevents a unique spatial association.
            if (
                meta.status != meta.AVAILABLE
                or meta.header.frame_id != "odom"
                or position_ns != image_ns
                or not meta.quality > 0.0
                or not isfinite(position.value.x)
                or not isfinite(position.value.y)
                or depth.status != depth.AVAILABLE
                or not depth.image_selected
                or abs(depth.image_offset_ns) > self._max_depth_skew_ns
            ):
                return

            distance = hypot(
                position.value.x - target.x_odom_m,
                position.value.y - target.y_odom_m,
            )
            if distance <= policy.max_distance_m:
                matches.append(person)

        if len(matches) != 1:
            return

        person = matches[0]
        if (
            not person.identity_confirmed
            or not person.person_id
            or person.identity_generation <= 0
            or not person.source_detection.score >= policy.min_detection_score
        ):
            return

        same_block = (
            previous is not None
            and previous.start_request_id == resume.start_request_id
            and previous.obstacle_id == target.obstacle_id
            and previous.tracking_session_id == msg.tracking_session_id
            and previous.person_id == person.person_id
            and previous.identity_generation == person.identity_generation
            and 0 < image_ns - previous.image_ns <= self._max_scan_age_ns
        )

        block = ExecutedDetourBlock()
        block.encounter_id = resume.encounter_id
        block.navigation_goal_id = resume.navigation_goal_id
        block.start_request_id = resume.start_request_id
        block.evidence_id = previous.evidence_id if same_block else uuid4().hex
        block.obstacle_id = target.obstacle_id
        block.tracking_session_id = msg.tracking_session_id
        block.person_id = person.person_id
        block.identity_generation = person.identity_generation
        block.scan_ns = target.scan_stamp_ns
        block.image_ns = image_ns
        self._executed_block = block
        self._block_pub.publish(block)

    def _current_executed_block(self, request: DialogueRequest, now: int) -> bool:
        """Require a live reference to the same measured restart and obstruction."""
        block = self._executed_block
        resume = self._mode_c_resume
        return bool(
            block is not None
            and resume is not None
            and self._detour_count == 2
            and self._engaged_ns > 0
            and request.encounter_id == block.encounter_id == resume.encounter_id
            and request.navigation_goal_id
                == block.navigation_goal_id == resume.navigation_goal_id
            and request.start_request_id
                == block.start_request_id == resume.start_request_id
            and request.blockage_evidence_id == block.evidence_id
            and self._engaged_ns < block.scan_ns <= now
            and self._engaged_ns < block.image_ns <= now
            and now - block.scan_ns <= self._max_scan_age_ns
            and now - block.image_ns <= self._max_scan_age_ns
        )
    
    def _on_person_detections(self, msg: PersonDetectionArray) -> None:
        """Forward identity-stage RGB-D evidence for the active attempt."""
        
        if self._runtime.navigation_mode == "N-C":
            self._observe_executed_block(msg)
        
        if self._runtime.active_obstacle_id is None:
            return

        frame = convert_person_observations(
            msg,
            max_depth_skew_ns=self._max_depth_skew_ns,
        )
        self._on_person_frame(frame)

    def _on_mode_c_navigation_resumed(
        self,
        msg: ModeCNavigationResumed,
    ) -> None:
        """Keep the latest confirmed restart for the initial blocked path."""
        blocked_path = self._initial_blocked_path
        if (
            self._runtime.navigation_mode != "N-C"
            or blocked_path is None
            or msg.encounter_id != blocked_path.attempt_id
            or not msg.navigation_goal_id
            or not msg.start_request_id
        ):
            return

        stamp = msg.navigation_stamp
        stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        if stamp_ns <= blocked_path.target.scan_stamp_ns:
            return

        previous = self._mode_c_resume
        if previous is not None:
            if (
                previous.navigation_goal_id != msg.navigation_goal_id
                or previous.start_request_id == msg.start_request_id
            ):
                return

            previous_stamp = previous.navigation_stamp
            previous_ns = previous_stamp.sec * 1_000_000_000 + previous_stamp.nanosec
            if stamp_ns <= previous_ns:
                return

        self._mode_c_resume = msg
        self._resume_origin = None
        self._route_progress = RouteProgress.INSUFFICIENT

        self._engaged_ns = 0
        self._executed_block = None
        self._last_block_image_ns = 0
        self._path_target = None

        self.get_logger().info(
            "[COORDINATION] Navigation restart linked to blocked path | "
            f"encounter={msg.encounter_id} | goal={msg.navigation_goal_id} | "
            f"request={msg.start_request_id}"
        )

    def _on_dialogue_requested(
        self,
        request: DialogueRequest,
    ) -> Optional[SocialModeTransition]:
        """Check measured detour engagement before supervisor admission."""
        minimum_detours = {
            DialogueReason.SECOND_DETOUR_UNAVAILABLE: 1,
            DialogueReason.SECOND_DETOUR_BLOCKED: 2,
        }.get(request.reason)

        if minimum_detours is not None:
            resume = self._mode_c_resume
            if (
                resume is None
                or resume.encounter_id != request.encounter_id
                or self._detour_count < minimum_detours
            ):
                return None

        if request.reason == DialogueReason.SECOND_DETOUR_BLOCKED:
            now = self.get_clock().now().nanoseconds
            if not self._current_executed_block(request, now):
                return None
            
        return self._runtime.on_dialogue_requested(
            request,
            dialogue_permitted=self._dialogue_permitted,
        )
    
    def _on_mode_c_observation_insufficient(
        self,
        encounter_id: str,
    ) -> Optional[SocialModeTransition]:

        transition = (
            self._runtime.on_mode_c_observation_insufficient(
                encounter_id
            )
        )

        if transition is None:
            return None

        if transition.current_mode == "N-A":
            self._reset_encounter_observations()

            self.get_logger().warning(
                "[COORDINATION] Social observation insufficient | "
                f"encounter={encounter_id}"
            )

        return transition
    
    def _on_person_frame(self, frame: PersonObservationFrame) -> None:
        """Match a converted RGB-D frame to the active obstacle at image time."""
        obstacle_id = self._runtime.active_obstacle_id
        if obstacle_id is None:
            return

        target = self._tracker.observation_at(
            obstacle_id,
            frame.image_stamp_ns,
            max_skew_ns=self._max_sensor_skew_ns,
        )
        if target is None:
            return

        transition = self._runtime.on_person_frame(
            frame,
            target=target,
            now_ros_ns=self.get_clock().now().nanoseconds,
        )
        self._on_verification_transition(transition)

    def _reset_encounter_observations(self) -> None:
        """Clear the path, restart and progress evidence for one encounter."""

        self._initial_blocked_path = None
        self._initial_path_obstruction_stamp_ns = None

        self._mode_c_resume = None
        self._resume_origin = None

        self._route_progress = RouteProgress.INSUFFICIENT
        self._detour_count = 0

        self._engaged_ns = 0
        self._executed_block = None
        self._last_block_image_ns = 0
        self._path_target = None

        self._geometry_candidate = None

    def _on_runtime_timer(self) -> None:
        """Advance the verification deadline and the YOLO service client."""
        self._on_verification_transition(self._runtime.on_timer())

    def _on_verification_transition(
        self,
        transition: Optional[NavigationTransition],
    ) -> None:
        """Publish the committed mode and close encounter evidence on return to N-A."""
        if transition is None:
            return

        attempt = transition.attempt
        target = attempt.initial_target

        if transition.current_mode == "N-A":
            self._reset_encounter_observations()
            encounter_id = ""
        else:
            encounter_id = attempt.attempt_id

        self._mode_coordination.publish_state(
            transition.current_mode,
            encounter_id,
            transition.reason,
            confirmed_identity=transition.confirmed_identity,
        )

        self.get_logger().info(
            f"{transition.previous_mode} -> {transition.current_mode} "
            f"obstacle_id={target.obstacle_id} "
            f"attempt_id={attempt.attempt_id} "
            f"classification={transition.classification} "
            f"reason={transition.reason} "
            f"inference_request={transition.inference_request}"
        )
        
    def _record_resume_origin(self, observation: NavigationPathObservation) -> None:
        """Keep the first eligible path observation received after a Mode-C restart."""
        resume = self._mode_c_resume
        if (
            resume is None
            or self._resume_origin is not None
            or self._runtime.navigation_mode != "N-C"
        ):
            return

        stamp = resume.navigation_stamp
        resume_ns = stamp.sec * 1_000_000_000 + stamp.nanosec

        if (
            observation.plan_stamp_ns <= resume_ns
            or observation.scan_stamp_ns <= resume_ns
        ):
            return

        self._resume_origin = observation

    def _observe_route_progress(self, observation: NavigationPathObservation) -> None:
        """Record one geometric detour engagement per coordinated restart."""
        if self._runtime.navigation_mode != "N-C":
            return

        resume = self._mode_c_resume
        origin = self._resume_origin
        blocked = self._initial_blocked_path
        if resume is None or origin is None or blocked is None:
            return

        if resume.encounter_id != blocked.attempt_id:
            return
        if observation.scan_stamp_ns <= origin.scan_stamp_ns:
            return
        if self._route_progress == RouteProgress.DETOUR_ENGAGED:
            return

        result = classify_route_progress(
            initial_path=blocked.remaining_path_odom,
            restart_path=origin.remaining_path_odom,
            restart_position=origin.robot_odom,
            current_position=observation.robot_odom,
            min_progress_m=self._route_min_progress_m,
            on_route_m=self._route_on_path_m,
            detour_offset_m=self._route_detour_offset_m,
        )
        if result == RouteProgress.INSUFFICIENT or result == self._route_progress:
            return

        self._route_progress = result

        if result == RouteProgress.DETOUR_ENGAGED:
            self._detour_count += 1
            self._engaged_ns = observation.scan_stamp_ns

        self.get_logger().info(
            "[COORDINATION] Route progress | "
            f"encounter={resume.encounter_id} | "
            f"goal={resume.navigation_goal_id} | "
            f"request={resume.start_request_id} | "
            f"result={result.value} | detour_count={self._detour_count}"
        )

    def _publish_initial_path_observation(
        self,
        scan: LaserScan,
        frame: LidarScanFrame,
    ) -> None:
        """Publish initial-route state and optional candidate geometry."""
        blocked = self._initial_blocked_path
        if (
            self._runtime.navigation_mode != "N-C"
            or blocked is None
            #or self._mode_c_resume is not None
            or frame.scan_stamp_ns <= blocked.target.scan_stamp_ns
        ):
            return

        state = classify_path_scan(
            frame,
            path_odom=blocked.remaining_path_odom,
            target_odom=(
                blocked.target.x_odom_m,
                blocked.target.y_odom_m,
            ),
            lookahead_m=self._lookahead_m,
            half_width_m=self._half_width_m,
        )

        msg = PathClearanceObservation()
        msg.stamp = scan.header.stamp
        msg.encounter_id = blocked.attempt_id

        if state is Corridor.BLOCKED:
            self._initial_path_obstruction_stamp_ns = frame.scan_stamp_ns
            msg.state = PathClearanceObservation.BLOCKED
            self._assess_detour_geometry(msg, frame, blocked)
        elif state is Corridor.CLEAR:
            msg.state = PathClearanceObservation.CLEAR
        else:
            msg.state = PathClearanceObservation.UNKNOWN

        self._path_clearance_pub.publish(msg)

    
    def _on_scan(self, scan: LaserScan) -> None:
        """Update obstacle tracks and report path evidence from one fresh scan."""
        frame = convert_lidar_scan(
            scan,
            self._tf_buffer,
            max_gap_m=self._max_gap_m,
            min_group_points=1,
        )
        if frame is None:
            self._executed_block = None
            self._path_target = None
            return

        scan_ns = frame.scan_stamp_ns
        now_ns = self.get_clock().now().nanoseconds
        if not 0 <= now_ns - scan_ns <= self._max_scan_age_ns:
            self._executed_block = None
            self._path_target = None
            return

        # A single measured point can obstruct the path.
        # Tracking retains its configured minimum group size.
        tracking_groups = tuple(
            group
            for group in frame.groups_odom
            if len(group) >= self._min_group_points
        )
        update = self._tracker.update(scan_ns, tracking_groups)
        if update is None:
            return

        self._last_tracking_update = update
        self._path_target = None

        for obstacle_id in update.retired_ids:
            transition = self._runtime.on_obstacle_retired(obstacle_id)
            self._on_verification_transition(transition)

        # The stored path can be inspected while DWB is stopped.
        self._publish_initial_path_observation(scan, frame)

        path = self._path_history.at_scan(scan_ns)
        if path is None:
            self._executed_block = None
            self._path_target = None
            return

        observation = observe_path_at_scan(
            path,
            self._tf_buffer,
            scan_ns,
            max_path_age_ns=self._max_path_age_ns,
            max_path_distance_m=self._max_path_distance_m,
        )
        if observation is None:
            self._executed_block = None
            self._path_target = None
            return

        self._record_resume_origin(observation)
        self._observe_route_progress(observation)

        self._path_target = select_path_obstacle(
            observation.remaining_path_odom,
            update.clusters,
            lookahead_m=self._lookahead_m,
            half_width_m=self._half_width_m,
        )
        
        block = self._executed_block
        if block is not None and (
            self._path_target is None
            or self._path_target.obstacle_id != block.obstacle_id
            or scan_ns - block.scan_ns > self._max_scan_age_ns
        ):
            self._executed_block = None

        if self._path_target is None:
            return

        transition = self._runtime.on_lidar_observation(
            self._path_target,
            on_path_in_anticipation_zone=True,
            camera_permitted=self._camera_permitted,
        )
        if transition is None:
            return

        if transition.previous_mode == "N-A" and transition.current_mode == "N-B":
            self._reset_encounter_observations()
            self._initial_blocked_path = BlockedPathObservation(
                attempt_id=transition.attempt.attempt_id,
                plan_stamp_ns=observation.plan_stamp_ns,
                robot_odom=observation.robot_odom,
                remaining_path_odom=observation.remaining_path_odom,
                target=transition.attempt.initial_target,
            )

        self._on_verification_transition(transition)

def main(args=None) -> None:
    rclpy.init(args=args)
    node = CoordinationNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()