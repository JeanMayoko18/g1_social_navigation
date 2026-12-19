"""On-demand JPEG previews for remote RViz, independent of perception."""

import argparse

import cv2
import numpy as np
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage, Image


def encode(msg):
    if msg.encoding not in ("rgb8", "bgr8") or msg.step < msg.width * 3:
        raise ValueError(f"Expected RGB/BGR preview, got {msg.encoding}")
    frame = np.ndarray((msg.height, msg.width, 3), dtype=np.uint8,
                       buffer=msg.data, strides=(msg.step, 3, 1))
    if msg.encoding == "rgb8":
        frame = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)
    ok, jpeg = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 80])
    if not ok:
        raise ValueError("JPEG encoding failed")
    result = CompressedImage(header=msg.header, format="bgr8; jpeg compressed bgr8")
    result.data.frombytes(jpeg.tobytes())
    return result


def decode(msg):
    frame = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
    if frame is None:
        raise ValueError("Invalid JPEG preview")
    height, width = frame.shape[:2]
    result = Image(header=msg.header, encoding="bgr8", height=height,
                   width=width, step=width * 3)
    result.data.frombytes(frame.tobytes())
    return result


def preview(node, name, raw_topic, sending):
    wire = f"/social_navigation/rviz/{name}/compressed"
    local = f"/visualization/remote/{name}"
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
    if sending:
        source, convert, msg_type = raw_topic, encode, Image
        publisher = node.create_publisher(CompressedImage, wire, qos)
    else:
        source, convert, msg_type = wire, decode, CompressedImage
        publisher = node.create_publisher(Image, local, 1)
    subscription = None

    def relay(msg):
        try:
            publisher.publish(convert(msg))
        except (ValueError, cv2.error) as error:
            node.get_logger().warning(str(error), throttle_duration_sec=5.0)

    def update():
        nonlocal subscription
        if publisher.get_subscription_count():
            if subscription is None:
                subscription = node.create_subscription(msg_type, source, relay, qos)
        elif subscription is not None:
            node.destroy_subscription(subscription)
            subscription = None

    node.create_timer(0.5, update)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("mode", choices=("send", "receive"))
    parser.add_argument("--rgb")
    args, ros_args = parser.parse_known_args()
    sending = args.mode == "send"
    if sending and not args.rgb:
        parser.error("Sender requires --rgb")
    rclpy.init(args=ros_args)
    node = rclpy.create_node("rviz_image_" + args.mode)
    preview(node, "rgb", args.rgb, sending)
    preview(node, "yolo", "/yolo/dbg_image", sending)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
