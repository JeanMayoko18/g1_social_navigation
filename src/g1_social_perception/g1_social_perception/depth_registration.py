"""Reproject millimetre depth onto a rigidly mounted RGB pinhole grid."""

from copy import deepcopy

import numpy as np
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformException, TransformListener

from g1_qos_manager.profiles import reliable_qos, sensor_data_qos
from .image_subscription import ImageSubscription


def projection(depth, color, transform):
    """Cache K_rgb R K_depth^-1 rays and K_rgb t for a rigid camera pair."""
    if any(depth.d) or any(color.d) or min(depth.k[0], depth.k[4], color.k[0], color.k[4]) <= 0:
        raise ValueError("Depth registration requires calibrated pinhole images")
    q = transform.rotation
    x, y, z, w = q.x, q.y, q.z, q.w
    skew = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    rotation = np.eye(3) + 2 * (w * skew + skew @ skew)
    k = np.reshape(color.k, (3, 3))
    matrix = k @ rotation @ np.linalg.inv(np.reshape(depth.k, (3, 3)))
    v, u = np.ogrid[:depth.height, :depth.width]
    rays = np.array([a*u + b*v + c for a, b, c in matrix], dtype=np.float32)
    t = transform.translation
    return rays, (k @ [t.x, t.y, t.z] * 1000).astype(np.float32)


def register(mm, rays, offset, height, width):
    x, y, z = rays * mm + offset[:, None, None]
    valid = (mm > 0) & (z >= 1) & (z < 65535)
    z[~valid] = 1
    u = np.rint(x / z).astype(np.int32)
    v = np.rint(y / z).astype(np.int32)
    valid &= (u >= 0) & (v >= 0) & (u < width) & (v < height)
    # Keep the nearest surface where multiple depth pixels project together.
    result = np.full((height, width), 65535, dtype=np.uint16)
    np.minimum.at(result, (v[valid], u[valid]), np.rint(z[valid]).astype(np.uint16))
    result[result == 65535] = 0
    return result


class DepthRegistration:
    def __init__(self, node, rgb_info):
        self.node = node
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, node)
        self.info = {}
        self.key = None
        self.depth_pub = node.create_publisher(Image, node.depth_output_topic, sensor_data_qos(depth=2))
        self.info_pub = node.create_publisher(CameraInfo, node.camera_info_output_topic, reliable_qos(depth=5))
        for stream, topic in (("depth", node.camera_info_input_topic), ("rgb", rgb_info)):
            node.create_subscription(
                CameraInfo, topic,
                lambda msg, s=stream: self.info.update({s: msg}), sensor_data_qos(depth=1),
            )
        self.depth_reader = ImageSubscription(
            node, node.depth_input_topic, self.on_depth, sensor_data_qos(depth=1),
        )

    def on_depth(self, msg):
        if len(self.info) < 2:
            self.node.get_logger().warning(
                f"Waiting for CameraInfo: {sorted({'depth', 'rgb'} - self.info.keys())}",
                throttle_duration_sec=5.0,
            )
            return
        d, c = self.info["depth"], self.info["rgb"]
        if (msg.encoding not in ("16UC1", "mono16", "32FC1") or msg.header.frame_id != d.header.frame_id
                or (msg.height, msg.width) != (d.height, d.width)):
            self.node.get_logger().warning("Unexpected depth geometry or encoding", throttle_duration_sec=5.0)
            return
        key = tuple((i.header.frame_id, i.height, i.width, tuple(i.k), tuple(i.d)) for i in (d, c))
        if key != self.key:
            try:
                tf = self.tf.lookup_transform(c.header.frame_id, d.header.frame_id, Time())
                self.rays, self.offset = projection(d, c, tf.transform)
            except (TransformException, ValueError, np.linalg.LinAlgError) as exc:
                self.node.get_logger().warning(f"Depth registration: {exc}", throttle_duration_sec=5.0)
                return
            self.key = key
        metres = msg.encoding == "32FC1"
        dtype = np.dtype((">" if msg.is_bigendian else "<") + ("f4" if metres else "u2"))
        mm = np.ndarray((d.height, d.width), dtype=dtype,
                        buffer=msg.data, strides=(msg.step, dtype.itemsize))
        if metres:
            mm = np.where(np.isfinite(mm) & (mm > 0) & (mm < 65.535), mm, 0) * 1000
        aligned = register(mm, self.rays, self.offset, c.height, c.width)
        info = deepcopy(c)
        info.header.stamp = msg.header.stamp
        image = Image(header=info.header, height=c.height, width=c.width,
                      encoding="16UC1", step=c.width * 2)
        image.data.frombytes(aligned.astype("<u2", copy=False).tobytes())
        if self.node.enable_camera_info:
            self.info_pub.publish(info)
        self.depth_pub.publish(image)
