"""Check the live RGB-D messages and optical frames in a simulation container."""

import json
import time
from collections import defaultdict

import numpy as np
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import CameraInfo, Image
from tf2_msgs.msg import TFMessage


def check(node):
    parents = {"wrist_camera": "gripper_end", "overhead_camera": "world"}
    topics = {"color/image_raw": Image, "depth/image_rect_raw": Image,
              "color/camera_info": CameraInfo, "depth/camera_info": CameraInfo}
    cameras = {name: defaultdict(dict) for name in parents}
    frames = {}

    def receive(message, captured, topic):
        stamp = message.header.stamp
        captured[(stamp.sec, stamp.nanosec)][topic] = message

    for name, captured in cameras.items():
        for topic, message_type in topics.items():
            node.create_subscription(message_type, f"/rebotarm/{name}/{topic}",
                                     lambda message, c=captured, t=topic: receive(message, c, t),
                                     QoSProfile(depth=10))
    node.create_subscription(TFMessage, "/tf_static",
                             lambda msg: frames.update((t.child_frame_id, t.header.frame_id) for t in msg.transforms),
                             QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def synchronized(captured):
        return sorted(stamp for stamp, messages in captured.items() if messages.keys() == topics.keys())

    deadline = time.monotonic() + 10.
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=.1)
        if all(len(synchronized(cameras[name])) >= 4 and f"{name}_optical_frame" in frames for name in parents):
            break

    statistics = {}
    for name, captured in cameras.items():
        stamps = synchronized(captured)
        counts = {topic: sum(topic in messages for messages in captured.values()) for topic in topics}
        assert len(stamps) >= 4, f"missing RGB-D pairs for {name}: {counts}, matched={len(stamps)}"
        frame = f"{name}_optical_frame"
        assert frames[frame] == parents[name]
        messages = captured[stamps[-1]]
        assert all(message.header.frame_id == frame for message in messages.values())
        rgb, depth = messages["color/image_raw"], messages["depth/image_rect_raw"]
        assert (rgb.width, rgb.height) == (depth.width, depth.height) == (320, 240)
        assert rgb.encoding == "rgb8" and len(rgb.data) == 320 * 240 * 3
        assert depth.encoding == "32FC1" and len(depth.data) == 320 * 240 * 4
        assert np.ptp(np.frombuffer(rgb.data, dtype=np.uint8)) > 0
        depths = np.frombuffer(depth.data, dtype="<f4")
        valid = depths[np.isfinite(depths)]
        assert valid.size and valid.min() > 0 and np.ptp(valid) > 0.
        color_info, depth_info = messages["color/camera_info"], messages["depth/camera_info"]
        assert np.array_equal(color_info.k, depth_info.k) and color_info.k[0] == color_info.k[4] > 0.
        times = [seconds + ns * 1e-9 for seconds, ns in stamps]
        statistics[name] = dict(pairs=len(stamps), measured_hz=float(1. / np.median(np.diff(times))),
                                optical_parent=frames[frame], focal_px=color_info.k[0],
                                valid_depth_fraction=float(valid.size / depths.size),
                                depth_min_m=float(valid.min()), depth_max_m=float(valid.max()))
    return statistics


if __name__ == "__main__":
    rclpy.init()
    node = rclpy.create_node("b601_camera_check")
    try:
        print(json.dumps(check(node), indent=2))
    finally:
        node.destroy_node()
        rclpy.shutdown()
