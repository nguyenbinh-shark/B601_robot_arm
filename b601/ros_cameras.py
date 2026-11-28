"""RGB-D ROS publishers for the two cameras in the synchronized MuJoCo scene."""

import math
from queue import Empty, Full, Queue
from threading import Event, Thread

import mujoco as mj
import numpy as np
from geometry_msgs.msg import TransformStamped
from rclpy.qos import QoSProfile
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Header
from tf2_ros import StaticTransformBroadcaster

from .grasp_sim import STATE

WIDTH, HEIGHT = 320, 240
VIEWS = (("wrist_rgb", "wrist_camera"), ("overhead_rgb", "overhead_camera"))


class CameraView:
    def __init__(self, node, model, name, prefix):
        self.name = name
        self.frame = f"{prefix}_optical_frame"
        qos = QoSProfile(depth=2)
        self.color = node.create_publisher(Image, f"{prefix}/color/image_raw", qos)
        self.depth = node.create_publisher(Image, f"{prefix}/depth/image_rect_raw", qos)
        self.color_info = node.create_publisher(CameraInfo, f"{prefix}/color/camera_info", qos)
        self.depth_info = node.create_publisher(CameraInfo, f"{prefix}/depth/camera_info", qos)

        camera_id = model.camera(name).id
        focal = HEIGHT / (2. * math.tan(math.radians(model.cam_fovy[camera_id]) / 2.))
        cx, cy = (WIDTH - 1) / 2., (HEIGHT - 1) / 2.
        self.info = CameraInfo(width=WIDTH, height=HEIGHT, distortion_model="plumb_bob", d=[0.] * 5,
                               k=[focal, 0., cx, 0., focal, cy, 0., 0., 1.],
                               r=[1., 0., 0., 0., 1., 0., 0., 0., 1.],
                               p=[focal, 0., cx, 0., 0., focal, cy, 0., 0., 0., 1., 0.])

        parent = model.body(int(model.cam_bodyid[camera_id])).name
        self.transform = TransformStamped(header=Header(stamp=node.get_clock().now().to_msg(), frame_id=parent),
                                          child_frame_id=self.frame)
        translation, rotation = self.transform.transform.translation, self.transform.transform.rotation
        translation.x, translation.y, translation.z = map(float, model.cam_pos[camera_id])
        basis = np.empty(9)
        mj.mju_quat2Mat(basis, model.cam_quat[camera_id])
        # OpenGL camera coordinates use +Y up and look along -Z. ROS optical uses +Y down and +Z forward.
        basis.reshape(3, 3)[:, 1:] *= -1.
        quaternion = np.empty(4)
        mj.mju_mat2Quat(quaternion, basis)
        rotation.w, rotation.x, rotation.y, rotation.z = map(float, quaternion)

    def publish(self, stamp, rgb, depth):
        header = Header(stamp=stamp, frame_id=self.frame)
        self.info.header = header
        self.color_info.publish(self.info)
        self.depth_info.publish(self.info)
        self.color.publish(Image(header=header, width=WIDTH, height=HEIGHT,
                                 encoding="rgb8", step=WIDTH * 3, data=rgb))
        self.depth.publish(Image(header=header, width=WIDTH, height=HEIGHT,
                                 encoding="32FC1", step=WIDTH * 4, data=depth))


class SceneCameras:
    def __init__(self, node, sim):
        self.node, self.sim = node, sim
        self.views = [CameraView(node, sim.model, *view) for view in VIEWS]
        self.transforms = StaticTransformBroadcaster(node)
        self.transforms.sendTransform([view.transform for view in self.views])
        self.requests = Queue(maxsize=1)
        self.frames = Queue(maxsize=1)
        self.stop = Event()
        self.error = None
        self.worker = Thread(target=self.render, name="mujoco-rgbd", daemon=True)
        self.worker.start()
        node.create_timer(.1, self.request)
        node.create_timer(.02, self.publish)

    def request(self):
        if self.stop.is_set() or self.requests.full():
            return
        state = np.empty(self.sim.state_size)
        mj.mj_getState(self.sim.model, self.sim.data, state, STATE)
        self.requests.put_nowait((self.node.get_clock().now().to_msg(), state))

    def render(self):
        model = self.sim.model
        far = float(model.vis.map.zfar * model.stat.extent)
        try:
            data = mj.MjData(model)
            with mj.Renderer(model, HEIGHT, WIDTH) as renderer:
                while not self.stop.is_set():
                    try:
                        stamp, state = self.requests.get(timeout=.2)
                    except Empty:
                        continue
                    mj.mj_setState(model, data, state, STATE)
                    mj.mj_forward(model, data)
                    frames = []
                    for view in self.views:
                        renderer.update_scene(data, camera=view.name)
                        rgb = renderer.render().tobytes()
                        renderer.enable_depth_rendering()
                        depth = renderer.render().astype("<f4", copy=False)
                        renderer.disable_depth_rendering()
                        depth[(depth <= 0.) | (depth >= .995 * far)] = np.nan
                        frames.append((rgb, depth.tobytes()))
                    try:
                        self.frames.put_nowait((stamp, frames))
                    except Full:
                        continue
        except Exception as error:
            self.error = error
            self.stop.set()

    def publish(self):
        if self.error is not None:
            self.node.get_logger().error(f"MuJoCo cameras stopped: {self.error}")
            self.error = None
        try:
            stamp, frames = self.frames.get_nowait()
        except Empty:
            return
        for view, (rgb, depth) in zip(self.views, frames, strict=True):
            view.publish(stamp, rgb, depth)

    def close(self):
        self.stop.set()
        self.worker.join(timeout=2.)
