"""Control YOLO inference through its asynchronous SetBool service."""

import math
import time
from dataclasses import dataclass
from typing import Optional

from rclpy.node import Node
from rclpy.task import Future
from std_srvs.srv import SetBool


@dataclass(frozen=True)
class YoloCommand:
    """Inference state requested for one verification attempt."""

    attempt_id: str
    enabled: bool


@dataclass(frozen=True)
class YoloServiceResult:
    """Outcome of a service command, correlated with its original attempt."""

    command: YoloCommand
    success: bool
    reason: str
    received_ros_ns: int


@dataclass
class _PendingCall:
    """One request already sent to the YOLO service."""

    command: YoloCommand
    future: Future
    deadline_ns: int


class YoloInferenceClient:
    """Send at most one service request at a time from a serialized ROS timer."""

    def __init__(
        self,
        node: Node,
        *,
        service_name: str = "/person_yolo_track_source/set_inference_enabled",
        service_timeout_s: float = 1.0,
    ) -> None:
        if not math.isfinite(service_timeout_s) or service_timeout_s <= 0:
            raise ValueError("service_timeout_s must be finite and positive")

        self._clock = node.get_clock()
        self._client = node.create_client(SetBool, service_name)
        self._timeout_ns = max(1, int(service_timeout_s * 1e9))

        self._desired: Optional[YoloCommand] = None
        self._pending: Optional[_PendingCall] = None

    def request(self, attempt_id: str, enabled: bool) -> None:
        """Record the latest command requested by the supervisor."""
        if not attempt_id:
            raise ValueError("attempt_id must be provided")

        self._desired = YoloCommand(attempt_id, enabled)

    def poll(self) -> Optional[YoloServiceResult]:
        """Advance the service call without blocking the supervisor timer."""
        if self._pending is not None:
            return self._poll_pending()

        command = self._desired
        if command is None:
            return None

        if not self._client.service_is_ready():
            return self._finish(command, False, "YOLO_SERVICE_UNAVAILABLE")

        request = SetBool.Request()
        request.data = command.enabled

        try:
            future = self._client.call_async(request)
        except Exception as exc:
            return self._finish(command, False, f"YOLO_SEND_FAILED: {exc}")

        self._pending = _PendingCall(
            command=command,
            future=future,
            deadline_ns=time.monotonic_ns() + self._timeout_ns,
        )
        return None

    def _poll_pending(self) -> Optional[YoloServiceResult]:
        """Read a response or report that its service deadline has passed."""
        pending = self._pending

        if pending.future.done():
            self._pending = None
            try:
                response = pending.future.result()
            except Exception as exc:
                return self._finish(
                    pending.command, False, f"YOLO_CALL_FAILED: {exc}"
                )

            if response is None:
                return self._finish(pending.command, False, "YOLO_EMPTY_RESPONSE")

            return self._finish(
                pending.command,
                response.success,
                response.message,
            )

        if time.monotonic_ns() < pending.deadline_ns:
            return None

        self._pending = None
        pending.future.cancel()
        return self._finish(pending.command, False, "YOLO_SERVICE_TIMEOUT")

    def _finish(
        self,
        command: YoloCommand,
        success: bool,
        reason: str,
    ) -> Optional[YoloServiceResult]:
        """Deliver a result only while its command is still requested."""
        if command != self._desired:
            # A newer transition superseded this command.
            # The next poll will send the latest requested state.
            return None

        self._desired = None
        return YoloServiceResult(
            command=command,
            success=success,
            reason=reason,
            received_ros_ns=self._clock.now().nanoseconds,
        )