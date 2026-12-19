#!/usr/bin/env python3

"""
ROS 2 velocity command QoS adapter.

Purpose
-------
Provide a configurable communication interface between the
command compensation stage and the locomotion bridge.

Default command pipeline
------------------------
    twist_mux
        |
        | /cmd_vel_mux
        v
    locomotion_calibration_node
        |
        | /cmd_vel_nav_scaled
        v
    cmd_vel_qos_adapter
        |
        | /cmd_vel_rlsar
        v
    Locomotion bridge

QoS handling
------------
The adapter supports two input subscriptions:

    1. RELIABLE
    2. BEST_EFFORT

RELIABLE messages are preferred when recently available.
BEST_EFFORT messages provide a fallback.

Output commands are published using RELIABLE QoS.

Command preservation
--------------------
By default, the numerical values of the incoming Twist message
are preserved.

The upstream locomotion calibration node is responsible for
command compensation in the standard navigation architecture.

Optional legacy command correction mechanisms are retained for
experimental compatibility.

Odometry integration
--------------------
A configurable odometry subscription is retained to support
existing and future odometry integration experiments.

Odometry reception and command correction are independently
controlled.
"""

from __future__ import annotations

import math
import time

from typing import Optional, Tuple

import rclpy

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry

from rclpy.node import Node

from rclpy.qos import (
    QoSProfile,
    ReliabilityPolicy,
    HistoryPolicy,
    DurabilityPolicy,
)


# =============================================================================
# MATHEMATICAL UTILITIES
# =============================================================================

def angle_wrap(angle: float) -> float:
    """Normalize an angle to the interval [-pi, pi]."""

    return math.atan2(
        math.sin(angle),
        math.cos(angle),
    )


def yaw_from_quaternion(q) -> float:
    """Extract planar yaw from an orientation quaternion."""

    siny_cosp = 2.0 * (
        q.w * q.z + q.x * q.y
    )

    cosy_cosp = 1.0 - 2.0 * (
        q.y * q.y + q.z * q.z
    )

    return math.atan2(
        siny_cosp,
        cosy_cosp,
    )


def _twist_signature(
    msg: Twist,
) -> Tuple[float, float, float, float, float, float]:
    """Return all six numerical components of a Twist message."""

    return (
        msg.linear.x,
        msg.linear.y,
        msg.linear.z,
        msg.angular.x,
        msg.angular.y,
        msg.angular.z,
    )


def _copy_twist(msg: Twist) -> Twist:
    """
    Create an independent copy of a geometry_msgs/Twist message.

    All six velocity components are preserved to prevent unintended
    modification of the original command.

    This is particularly important when the same incoming message
    is used for diagnostics, command comparison, or passthrough.
    """

    out = Twist()

    out.linear.x = msg.linear.x
    out.linear.y = msg.linear.y
    out.linear.z = msg.linear.z

    out.angular.x = msg.angular.x
    out.angular.y = msg.angular.y
    out.angular.z = msg.angular.z

    return out

# =============================================================================
# VELOCITY COMMAND QOS ADAPTER
# =============================================================================

class CmdVelQoSAdapter(Node):
    """
    Forward velocity commands through a configurable QoS interface.

    Legacy motion correction mechanisms remain available but
    are disabled by default.
    """

    def __init__(self):

        super().__init__("cmd_vel_qos_adapter")

        # =====================================================================
        # COMMAND INTERFACES
        # =====================================================================

        self.declare_parameter(
            "in_topic",
            "/cmd_vel_nav_scaled",
        )

        self.declare_parameter(
            "out_topic",
            "/cmd_vel_rlsar",
        )

        # =====================================================================
        # QOS SOURCE SELECTION
        # =====================================================================

        self.declare_parameter(
            "prefer_reliable_window_sec",
            0.10,
        )

        self.declare_parameter(
            "dedup_window_sec",
            0.0,
        )

        # =====================================================================
        # OPTIONAL ODOMETRY FEEDBACK
        # =====================================================================

        self.declare_parameter(
            "yaw_feedback_odom_topic",
            "/dog_odom_filtered",
        )

        self.declare_parameter(
            "use_yaw_feedback",
            False,
        )

        self.declare_parameter(
            "yaw_feedback_kp",
            0.10,
        )

        self.declare_parameter(
            "yaw_feedback_max_correction",
            0.025,
        )

        # =====================================================================
        # OPTIONAL LEGACY COMMAND CORRECTION
        # =====================================================================
        #
        # Disabled by default.
        #
        # Standard command compensation is performed upstream
        # by locomotion_calibration_node.
        # =====================================================================

        self.declare_parameter(
            "enable_straight_bias_correction",
            False,
        )

        self.declare_parameter(
            "straight_cmd_vx_thresh",
            0.08,
        )

        self.declare_parameter(
            "straight_cmd_wz_thresh",
            0.05,
        )

        self.declare_parameter(
            "straight_wz_bias",
            0.0,
        )

        # =====================================================================
        # IDENTITY COMMAND TRANSFORMATION
        # =====================================================================

        self.declare_parameter("cmd_vx_scale", 1.0)
        self.declare_parameter("cmd_vy_scale", 1.0)
        self.declare_parameter("cmd_wz_scale", 1.0)

        self.declare_parameter("cmd_vx_bias", 0.0)
        self.declare_parameter("cmd_vy_bias", 0.0)
        self.declare_parameter("cmd_wz_bias", 0.0)

        # =====================================================================
        # READ PARAMETERS
        # =====================================================================

        self.in_topic = str(
            self.get_parameter("in_topic").value
        ).strip()

        self.out_topic = str(
            self.get_parameter("out_topic").value
        ).strip()

        self.yaw_feedback_odom_topic = str(
            self.get_parameter(
                "yaw_feedback_odom_topic"
            ).value
        ).strip()

        self.prefer_reliable_window = float(
            self.get_parameter(
                "prefer_reliable_window_sec"
            ).value
        )

        self.dedup_window = float(
            self.get_parameter(
                "dedup_window_sec"
            ).value
        )

        self.enable_straight_bias_correction = bool(
            self.get_parameter(
                "enable_straight_bias_correction"
            ).value
        )

        self.use_yaw_feedback = bool(
            self.get_parameter(
                "use_yaw_feedback"
            ).value
        )

        self.yaw_feedback_kp = float(
            self.get_parameter(
                "yaw_feedback_kp"
            ).value
        )

        self.yaw_feedback_max_correction = float(
            self.get_parameter(
                "yaw_feedback_max_correction"
            ).value
        )

        self.straight_cmd_vx_thresh = float(
            self.get_parameter(
                "straight_cmd_vx_thresh"
            ).value
        )

        self.straight_cmd_wz_thresh = float(
            self.get_parameter(
                "straight_cmd_wz_thresh"
            ).value
        )

        self.straight_wz_bias = float(
            self.get_parameter(
                "straight_wz_bias"
            ).value
        )

        self.cmd_vx_scale = float(
            self.get_parameter("cmd_vx_scale").value
        )

        self.cmd_vy_scale = float(
            self.get_parameter("cmd_vy_scale").value
        )

        self.cmd_wz_scale = float(
            self.get_parameter("cmd_wz_scale").value
        )

        self.cmd_vx_bias = float(
            self.get_parameter("cmd_vx_bias").value
        )

        self.cmd_vy_bias = float(
            self.get_parameter("cmd_vy_bias").value
        )

        self.cmd_wz_bias = float(
            self.get_parameter("cmd_wz_bias").value
        )

        # =====================================================================
        # PARAMETER VALIDATION
        # =====================================================================

        if not self.in_topic:
            raise RuntimeError(
                "in_topic must not be empty."
            )

        if not self.out_topic:
            raise RuntimeError(
                "out_topic must not be empty."
            )

        if not self.yaw_feedback_odom_topic:
            raise RuntimeError(
                "yaw_feedback_odom_topic must not be empty."
            )

        if (
            self.resolve_topic_name(self.in_topic)
            == self.resolve_topic_name(self.out_topic)
        ):
            raise RuntimeError(
                "Input and output topics must be different "
                "to prevent a command feedback loop."
            )

        if (
            not math.isfinite(self.prefer_reliable_window)
            or self.prefer_reliable_window < 0.0
        ):
            raise RuntimeError(
                "prefer_reliable_window_sec must be "
                "finite and non-negative."
            )

        if (
            not math.isfinite(self.dedup_window)
            or self.dedup_window < 0.0
        ):
            raise RuntimeError(
                "dedup_window_sec must be finite "
                "and non-negative."
            )

        if (
            not math.isfinite(self.yaw_feedback_max_correction)
            or self.yaw_feedback_max_correction < 0.0
        ):
            raise RuntimeError(
                "yaw_feedback_max_correction must be "
                "finite and non-negative."
            )

        # =====================================================================
        # INTERNAL STATE
        # =====================================================================

        self._last_reliable_time = 0.0

        self._last_published_time = 0.0

        self._last_published_sig = None

        self.current_yaw: Optional[float] = None

        self.straight_yaw_ref: Optional[float] = None

        self.straight_hold_active = False

        # =====================================================================
        # QOS PROFILES
        # =====================================================================

        qos_reliable = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )

        qos_best_effort = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )

        qos_odom_feedback = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )

        # =====================================================================
        # OUTPUT COMMAND PUBLISHER
        # =====================================================================

        self.pub = self.create_publisher(
            Twist,
            self.out_topic,
            qos_reliable,
        )

        # =====================================================================
        # ODOMETRY FEEDBACK SUBSCRIPTION
        # =====================================================================
        #
        # Retained for compatibility with alternative odometry
        # configurations, including potential AOCF integration.
        #
        # Receiving odometry does not automatically enable
        # command correction.
        # =====================================================================

        self.sub_odom_feedback = self.create_subscription(
            Odometry,
            self.yaw_feedback_odom_topic,
            self._cb_odom_feedback,
            qos_odom_feedback,
        )

        # =====================================================================
        # INPUT COMMAND SUBSCRIPTIONS
        # =====================================================================

        self.sub_rel = self.create_subscription(
            Twist,
            self.in_topic,
            self._cb_rel,
            qos_reliable,
        )

        self.sub_be = self.create_subscription(
            Twist,
            self.in_topic,
            self._cb_be,
            qos_best_effort,
        )

        # =====================================================================
        # STARTUP DIAGNOSTICS
        # =====================================================================

        self.get_logger().info(
            "\n"
            "====================================================\n"
            "           VELOCITY COMMAND QOS ADAPTER\n"
            "====================================================\n"
            f" Input topic         : {self.in_topic}\n"
            f" Output topic        : {self.out_topic}\n"
            f" Input QoS           : RELIABLE / BEST_EFFORT\n"
            f" Output QoS          : RELIABLE\n"
            f" Reliable preference : "
            f"{self.prefer_reliable_window:.3f} s\n"
            f" Deduplication       : "
            f"{self.dedup_window:.3f} s\n"
            f" Odometry topic      : "
            f"{self.yaw_feedback_odom_topic}\n"
            f" Command correction  : "
            f"{self.enable_straight_bias_correction}\n"
            f" Yaw feedback        : "
            f"{self.use_yaw_feedback}\n"
            "===================================================="
        )

        if self.enable_straight_bias_correction:
            self.get_logger().warning(
                "Legacy command correction is enabled. "
                "Check that upstream command compensation "
                "is disabled to avoid double correction."
            )

    # =========================================================================
    # DUPLICATE SUPPRESSION
    # =========================================================================

    def _should_drop_duplicate(
        self,
        sig: Tuple[float, float, float, float, float, float],
        now: float,
    ) -> bool:
        """Check whether an identical command was recently published."""

        if self.dedup_window <= 0.0:
            return False

        if self._last_published_sig is None:
            return False

        if sig != self._last_published_sig:
            return False

        elapsed = now - self._last_published_time

        return elapsed <= self.dedup_window

    # =========================================================================
    # ODOMETRY FEEDBACK
    # =========================================================================

    def _cb_odom_feedback(
        self,
        msg: Odometry,
    ) -> None:
        """
        Update the current yaw from the configured odometry source.

        This callback remains active independently of the
        command correction mechanism.
        """

        yaw = yaw_from_quaternion(
            msg.pose.pose.orientation
        )

        if math.isfinite(yaw):
            self.current_yaw = yaw
        else:
            self.current_yaw = None

    # =========================================================================
    # RESET OPTIONAL HEADING HOLD
    # =========================================================================

    def _reset_heading_hold(self) -> None:
        """
        Reset the heading reference associated with straight walking.

        A new heading reference must be acquired whenever the robot
        starts a new straight-walking segment after stopping, turning,
        or disabling command correction.

        The current odometry measurement is intentionally preserved.
        """

        self.straight_hold_active = False
        self.straight_yaw_ref = None
        
    # =========================================================================
    # OPTIONAL LEGACY COMMAND CORRECTION
    # =========================================================================

    def _apply_straight_bias_correction(
        self,
        msg: Twist,
    ) -> Twist:
        """
        Apply optional command-level motion correction before forwarding
        velocity commands to the locomotion bridge.

        --------------------------------------------------------------------------
        PURPOSE
        --------------------------------------------------------------------------
        This function implements an optional command adaptation mechanism
        originally developed for the Unitree G1 locomotion experiments.

        The implementation is inspired by the DimOS G1 MuJoCo controller
        logic, where velocity commands are adapted before being provided
        to the locomotion policy.

        Example of the original DimOS-inspired adaptation:

            command[0] = command[0] * 2
            command[1] = command[1] * 2
            command[2] += drift_compensation[2]

        The present implementation generalizes this approach through
        configurable scaling factors, additive biases, straight-walking
        compensation, and optional odometry-based heading feedback.

        --------------------------------------------------------------------------
        ARCHITECTURE INTEGRATION
        --------------------------------------------------------------------------
        In the current navigation architecture, velocity commands are first
        selected by twist_mux and subsequently processed by the dedicated
        locomotion calibration node.

        The default command execution pipeline is:

            twist_mux
                |
                | /cmd_vel_mux
                v
            locomotion_calibration_node
                |
                | /cmd_vel_nav_scaled
                v
            cmd_vel_qos_adapter
                |
                | /cmd_vel_rlsar
                v
            Locomotion bridge

        The dedicated locomotion calibration node implements the command
        compensation stage (C_U) of the navigation architecture.

        Consequently, the correction mechanisms implemented in this function
        are disabled by default to prevent the same locomotion deviations
        from being compensated twice.

        They remain available for experimental compatibility, alternative
        locomotion controllers, and odometry feedback investigations.

        --------------------------------------------------------------------------
        MATHEMATICAL MODEL
        --------------------------------------------------------------------------
        Let the incoming planar velocity command be:

            u_in = [vx, vy, wz]^T

        The global affine command transformation is:

            vx_out = vx_in * cmd_vx_scale + cmd_vx_bias
            vy_out = vy_in * cmd_vy_scale + cmd_vy_bias
            wz_out = wz_in * cmd_wz_scale + cmd_wz_bias

        During nominally straight walking, an additional feed-forward
        heading correction may be applied:

            wz_out = wz_out + straight_wz_bias

        When odometry-based heading feedback is enabled:

            yaw_error = wrap(yaw_current - yaw_reference)

            wz_feedback = -Kp * yaw_error

            wz_feedback = clamp(
                wz_feedback,
                -yaw_feedback_max_correction,
                +yaw_feedback_max_correction
            )

            wz_out = wz_out + wz_feedback

        --------------------------------------------------------------------------
        OPERATING MODES
        --------------------------------------------------------------------------
        1. Pure QoS adaptation:

            enable_straight_bias_correction = False

            The original Twist command is forwarded without numerical
            modification.

            u_out = u_in

        2. Global command adaptation:

            enable_straight_bias_correction = True

            Configurable scaling factors and additive biases are applied
            to the planar velocity components.

        3. Straight-walking feed-forward compensation:

            An additional angular velocity bias is applied when the
            incoming command satisfies the straight-walking conditions.

        4. Straight-walking feedback compensation:

            use_yaw_feedback = True

            Heading deviations are estimated from the configured
            odometry source and compensated through bounded proportional
            feedback.

        --------------------------------------------------------------------------
        EXPERIMENTAL CONSIDERATIONS
        --------------------------------------------------------------------------
        - Internal command correction must remain disabled during the
        standard Odom-only and Combined navigation experiments.

        - In Combined mode, command compensation is performed exclusively
        by locomotion_calibration_node.

        - Odometry reception remains available independently of the
        activation of command correction.

        - The feedback odometry source can be configured independently
        to support alternative odometry integration experiments.

        - A complete stop command must remain a complete stop command,
        independently of configured scaling factors and biases.

        - The additional straight-walking corrections are activated only
        when the incoming angular command is sufficiently close to zero.

        --------------------------------------------------------------------------
        PARAMETERS
        --------------------------------------------------------------------------
        msg : Twist
            Velocity command received from the upstream command processing
            stage.

        RETURNS
        --------------------------------------------------------------------------
        Twist
            Independent copy of the input command, optionally modified by
            the enabled command adaptation mechanisms.

        UNITS
        --------------------------------------------------------------------------
        Linear velocity          : m/s
        Angular velocity         : rad/s
        Heading                  : rad
        Heading feedback gain    : 1/s
        """

        # =========================================================================
        # 0) Preserve the original velocity command
        # =========================================================================
        #
        # Always create an independent copy of the incoming Twist message.
        #
        # This prevents unintended modification of the original ROS message
        # and preserves all six velocity components, including those that
        # are not directly used by the planar locomotion controller.
        #
        # When internal command correction is disabled:
        #
        #     u_out = u_in
        #
        # This property is required to maintain a transparent QoS adaptation
        # stage in the standard navigation architecture.
        # =========================================================================

        corrected = _copy_twist(msg)

        # =========================================================================
        # 1) Global command correction switch
        # =========================================================================
        #
        # False:
        #     Pure QoS adapter behavior.
        #
        #     No velocity scaling.
        #     No additive velocity bias.
        #     No straight-walking compensation.
        #     No odometry-based heading correction.
        #
        # True:
        #     Enable the optional command adaptation mechanisms implemented
        #     in the following processing stages.
        #
        # In the standard navigation architecture, this switch remains False
        # because command compensation is managed upstream by the dedicated
        # locomotion calibration node.
        #
        # Resetting the heading-hold state prevents an obsolete heading
        # reference from being reused during a subsequent activation.
        # =========================================================================

        if not self.enable_straight_bias_correction:

            self._reset_heading_hold()

            return corrected

        # =========================================================================
        # 2) Preserve explicit stop commands
        # =========================================================================
        #
        # An explicit zero-velocity command must remain unchanged.
        #
        # Without this condition, a nonzero additive bias could transform
        # a complete stop request into an unintended motion command.
        #
        # Example:
        #
        #     vx_in       = 0.0 m/s
        #     cmd_vx_bias = 0.02 m/s
        #
        # A direct affine transformation would produce:
        #
        #     vx_out = 0.02 m/s
        #
        # This behavior must be avoided when the upstream navigation,
        # teleoperation, or calibration component requests a complete stop.
        #
        # The heading reference is also reset because a subsequent motion
        # may begin with a different robot orientation.
        # =========================================================================

        if all(
            value == 0.0
            for value in _twist_signature(msg)
        ):

            self._reset_heading_hold()

            return corrected

        # =========================================================================
        # 3) Global command adaptation inspired by DimOS
        # =========================================================================
        #
        # This transformation modifies the velocity command distribution
        # received by the locomotion controller.
        #
        # It may be useful when a locomotion policy expects a command space
        # that differs from the velocity commands generated by the navigation
        # system.
        #
        # The transformation is applied independently to each planar
        # velocity component:
        #
        #     vx_out = ax * vx_in + bx
        #     vy_out = ay * vy_in + by
        #     wz_out = az * wz_in + bz
        #
        # where:
        #
        #     ax, ay, az : multiplicative scaling factors.
        #     bx, by, bz : additive velocity biases.
        #
        # Identity transformation:
        #
        #     cmd_vx_scale = 1.0
        #     cmd_vy_scale = 1.0
        #     cmd_wz_scale = 1.0
        #
        #     cmd_vx_bias  = 0.0
        #     cmd_vy_bias  = 0.0
        #     cmd_wz_bias  = 0.0
        #
        # Under these conditions:
        #
        #     vx_out = vx_in
        #     vy_out = vy_in
        #     wz_out = wz_in
        #
        # The original DimOS-inspired simulation configuration uses stronger
        # command transformations. Such values should not be transferred
        # directly to the physical robot without progressive experimental
        # validation.
        #
        # This transformation concerns command execution. Odometry correction
        # is handled independently by the state estimation architecture.
        # =========================================================================

        corrected.linear.x = (
            float(msg.linear.x) * self.cmd_vx_scale
            + self.cmd_vx_bias
        )

        corrected.linear.y = (
            float(msg.linear.y) * self.cmd_vy_scale
            + self.cmd_vy_bias
        )

        corrected.angular.z = (
            float(msg.angular.z) * self.cmd_wz_scale
            + self.cmd_wz_bias
        )

        # =========================================================================
        # 4) Identify nominally straight walking
        # =========================================================================
        #
        # Straight-walking detection must use the incoming command before
        # applying the internal affine transformation.
        #
        # Otherwise, an internally introduced angular bias could be
        # incorrectly interpreted as an intentional rotation command.
        #
        # The following conditions must be satisfied simultaneously:
        #
        #     |vx_in| > straight_cmd_vx_thresh
        #
        #     |wz_in| < straight_cmd_wz_thresh
        #
        # The first condition excludes stationary commands and commands
        # with insufficient longitudinal motion.
        #
        # The second condition distinguishes nominally straight walking
        # from intentional angular motion.
        #
        # Because the absolute longitudinal velocity is used, this legacy
        # criterion also includes backward walking when its magnitude
        # exceeds the configured threshold.
        #
        # Note:
        #     The incoming command may originate from Nav2, teleoperation,
        #     or UMBmark after arbitration by twist_mux.
        # =========================================================================

        raw_cmd_vx = float(msg.linear.x)

        raw_cmd_wz = float(msg.angular.z)

        walking_straight = (
            abs(raw_cmd_vx) > self.straight_cmd_vx_thresh
            and abs(raw_cmd_wz) < self.straight_cmd_wz_thresh
        )

        # =========================================================================
        # 5) Preserve intentional rotation commands
        # =========================================================================
        #
        # When the command does not satisfy the straight-walking conditions,
        # only the optional global affine transformation is retained.
        #
        # The following additional corrections are skipped:
        #
        #     - Straight-walking feed-forward yaw compensation.
        #     - Odometry-based heading feedback.
        #
        # This prevents the heading-hold controller from opposing an
        # intentional rotation requested by the upstream command source.
        #
        # Global angular scaling and bias remain applicable if explicitly
        # configured.
        #
        # The heading reference must be reset because the next straight
        # walking segment may start with a different orientation.
        # =========================================================================

        if not walking_straight:

            self._reset_heading_hold()

            return corrected

        # =========================================================================
        # 6) Straight-walking feed-forward yaw compensation
        # =========================================================================
        #
        # This optional correction compensates for repeatable heading
        # deviations observed during nominally straight locomotion.
        #
        # The correction is independent of the instantaneous odometry
        # measurement and therefore represents a feed-forward mechanism.
        #
        # Mathematical formulation:
        #
        #     wz_ff = straight_wz_bias
        #
        #     wz_out = wz_affine + wz_ff
        #
        # Historical experimental example:
        #
        #     straight_wz_bias = -0.04 rad/s
        #
        # The appropriate correction sign and magnitude depend on the
        # measured locomotion behavior, the selected locomotion backend,
        # the robot configuration, and the experimental conditions.
        #
        # Default configuration:
        #
        #     straight_wz_bias = 0.0
        #
        # The dedicated locomotion calibration node provides the standard
        # profile-based compensation mechanism used by the navigation system.
        # =========================================================================

        wz_out = (
            float(corrected.angular.z)
            + self.straight_wz_bias
        )

        # =========================================================================
        # 7) Optional odometry-based heading feedback
        # =========================================================================
        #
        # This mechanism attempts to maintain the heading measured at the
        # beginning of a nominally straight walking segment.
        #
        # Unlike feed-forward compensation, heading feedback responds to
        # the measured angular deviation of the robot.
        #
        # The odometry source is selected through:
        #
        #     yaw_feedback_odom_topic
        #
        # This interface is retained for compatibility with alternative
        # odometry sources and potential AOCF integration.
        #
        # Activation conditions:
        #
        #     enable_straight_bias_correction = True
        #     use_yaw_feedback               = True
        #     walking_straight               = True
        #     current_yaw                    = available
        #
        # The feedback controller remains inactive when no orientation
        # measurement is available.
        #
        # A measurement freshness check should be implemented before
        # activating this feedback mechanism in physical experiments.
        # =========================================================================

        if self.use_yaw_feedback and self.current_yaw is not None:

            # ---------------------------------------------------------------------
            # 7.1) Initialize the heading reference
            # ---------------------------------------------------------------------
            #
            # Capture the current robot heading when entering a new
            # straight-walking segment.
            #
            # The reference remains constant throughout that segment.
            #
            # It is reset when:
            #
            #     - Command correction is disabled.
            #     - A complete stop is requested.
            #     - An intentional rotation is detected.
            #     - The longitudinal velocity falls below the threshold.
            # ---------------------------------------------------------------------

            if not self.straight_hold_active:

                self.straight_yaw_ref = self.current_yaw

                self.straight_hold_active = True

                self.get_logger().info(
                    f"[YAW_HOLD] "
                    f"reference initialized: "
                    f"{math.degrees(self.straight_yaw_ref):.2f} deg"
                )

            # ---------------------------------------------------------------------
            # 7.2) Compute the heading error
            # ---------------------------------------------------------------------
            #
            #     yaw_error = yaw_current - yaw_reference
            #
            # Normalize the angular difference to [-pi, pi] to prevent
            # discontinuities when crossing the angular representation
            # boundary.
            #
            # Example:
            #
            #     yaw_reference =  179 deg
            #     yaw_current   = -179 deg
            #
            # Direct subtraction:
            #
            #     yaw_error = -358 deg
            #
            # Normalized angular difference:
            #
            #     yaw_error = +2 deg
            # ---------------------------------------------------------------------

            yaw_error = angle_wrap(
                self.current_yaw
                - self.straight_yaw_ref
            )

            # ---------------------------------------------------------------------
            # 7.3) Compute proportional heading feedback
            # ---------------------------------------------------------------------
            #
            #     wz_feedback = -Kp * yaw_error
            #
            # The negative sign produces a correction opposing the
            # measured heading deviation.
            #
            # Assuming the standard ROS angular convention:
            #
            #     Positive heading error -> negative angular correction.
            #     Negative heading error -> positive angular correction.
            # ---------------------------------------------------------------------

            wz_fb = (
                -self.yaw_feedback_kp
                * yaw_error
            )

            # ---------------------------------------------------------------------
            # 7.4) Limit the feedback contribution
            # ---------------------------------------------------------------------
            #
            # Saturate the feedback contribution to prevent excessive
            # angular corrections from dominating the requested motion.
            #
            #     -wz_max <= wz_feedback <= +wz_max
            #
            # This saturation applies only to the feedback contribution.
            # It does not impose a global angular velocity limit on the
            # complete output command.
            # ---------------------------------------------------------------------

            wz_fb = max(
                -self.yaw_feedback_max_correction,
                min(
                    self.yaw_feedback_max_correction,
                    wz_fb,
                ),
            )

            # ---------------------------------------------------------------------
            # 7.5) Combine feed-forward and feedback corrections
            # ---------------------------------------------------------------------
            #
            #     wz_out = wz_affine + wz_ff + wz_feedback
            #
            # where:
            #
            #     wz_affine   : globally adapted angular command.
            #     wz_ff       : constant feed-forward correction.
            #     wz_feedback : bounded odometry-based correction.
            # ---------------------------------------------------------------------

            wz_out += wz_fb

            # ---------------------------------------------------------------------
            # 7.6) Heading feedback diagnostics
            # ---------------------------------------------------------------------
            #
            # Throttled diagnostics provide runtime visibility into the
            # heading controller without logging every incoming command.
            # ---------------------------------------------------------------------

            self.get_logger().info(
                f"[YAW_FB] "
                f"yaw_error={math.degrees(yaw_error):.2f} deg "
                f"cmd_wz_bias={self.cmd_wz_bias:.3f} "
                f"straight_wz_bias={self.straight_wz_bias:.3f} "
                f"wz_fb={wz_fb:.3f} "
                f"wz_out={wz_out:.3f}",
                throttle_duration_sec=0.5,
            )

        # =========================================================================
        # 8) Final angular command assignment
        # =========================================================================
        #
        # Assign the resulting angular velocity after combining all
        # enabled command adaptation mechanisms.
        #
        # Linear velocity components have already been processed by
        # the optional affine transformation.
        #
        # The remaining Twist components retain their original values.
        # =========================================================================

        corrected.angular.z = wz_out

        # =========================================================================
        # 9) Command adaptation diagnostics
        # =========================================================================
        #
        # Compare incoming and outgoing planar commands to facilitate:
        #
        #     - Experimental calibration.
        #     - Analysis of locomotion command deviations.
        #     - Detection of unintended command transformations.
        #     - Verification of feed-forward and feedback contributions.
        #     - Comparison between locomotion backends.
        #
        # Logging is throttled to reduce console overhead.
        # =========================================================================

        self.get_logger().info(
            f"[CMD_ADAPT] "
            f"vx_in={msg.linear.x:.3f} "
            f"vx_out={corrected.linear.x:.3f} "
            f"vy_in={msg.linear.y:.3f} "
            f"vy_out={corrected.linear.y:.3f} "
            f"wz_in={msg.angular.z:.3f} "
            f"wz_out={corrected.angular.z:.3f} "
            f"straight={walking_straight}",
            throttle_duration_sec=0.5,
        )

        return corrected

        # =========================================================================
        # COMMAND PUBLICATION
        # =========================================================================

        def _publish(
            self,
            msg: Twist,
            source: str,
        ) -> None:
            """
            Forward a selected velocity command.

            Numerical command correction is disabled by default.
            """

            now = time.monotonic()

            out_msg = self._apply_straight_bias_correction(
                msg
            )

            out_sig = _twist_signature(
                out_msg
            )

            if self._should_drop_duplicate(
                out_sig,
                now,
            ):
                return

            self.pub.publish(
                out_msg
            )

            self._last_published_time = now

            self._last_published_sig = out_sig

            self.get_logger().debug(
                f"[QOS ADAPTER] "
                f"source={source} | "
                f"vx={out_msg.linear.x:+.3f} | "
                f"vy={out_msg.linear.y:+.3f} | "
                f"wz={out_msg.angular.z:+.3f}"
            )

        # =========================================================================
        # RELIABLE INPUT CALLBACK
        # =========================================================================

        def _cb_rel(
            self,
            msg: Twist,
        ) -> None:
            """Process a command received through RELIABLE QoS."""

            self._last_reliable_time = time.monotonic()

            self._publish(
                msg,
                source="RELIABLE",
            )

        # =========================================================================
        # BEST_EFFORT INPUT CALLBACK
        # =========================================================================

        def _cb_be(
            self,
            msg: Twist,
        ) -> None:
            """
            Process BEST_EFFORT commands when the RELIABLE
            subscription has not recently received a command.
            """

            now = time.monotonic()

            if (
                self._last_reliable_time > 0.0
                and (
                    now - self._last_reliable_time
                    <= self.prefer_reliable_window
                )
            ):
                return

            self._publish(
                msg,
                source="BEST_EFFORT",
            )

# =============================================================================
# ENTRY POINT
# =============================================================================

def main(args=None):

    rclpy.init(args=args)

    node = None

    try:

        node = CmdVelQoSAdapter()

        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:

        if node is not None:
            node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()