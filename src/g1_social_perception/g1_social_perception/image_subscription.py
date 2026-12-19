"""Recover a silent camera reader without restarting the perception pipeline."""

import time

from sensor_msgs.msg import Image


class ImageSubscription:
    """Monitor delivery, not inference results or the camera's timestamp."""

    def __init__(self, node, topic, callback, qos):
        self.node = node
        self.topic = topic
        self.callback = callback
        self.qos = qos
        self.last_rx = time.monotonic()
        self.retry_at = self.last_rx + 5.0
        self.delay = 5.0
        self.reader = node.create_subscription(Image, topic, self._receive, qos)
        self.timer = node.create_timer(1.0, self._check)

    def _receive(self, msg):
        self.last_rx = time.monotonic()
        if self.delay > 5.0:
            self.node.get_logger().info(f"Image delivery resumed on {self.topic}")
        self.delay = 5.0
        self.retry_at = self.last_rx + self.delay
        self.callback(msg)

    def _check(self):
        now = time.monotonic()
        if now < self.retry_at:
            return
        self.retry_at = now + self.delay
        self.delay = min(60.0, self.delay * 2)
        if not self.node.count_publishers(self.topic):
            self.node.get_logger().warning(f"No image publisher on {self.topic}")
            return
        self.node.get_logger().warning(
            f"No images on {self.topic} for {now - self.last_rx:.1f}s; reconnecting reader"
        )
        self.node.destroy_subscription(self.reader)
        self.reader = self.node.create_subscription(Image, self.topic, self._receive, self.qos)
