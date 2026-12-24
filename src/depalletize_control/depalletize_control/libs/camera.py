"""Capture synchronized RGB-D and inspect carton poses without moving the robot."""

from time import monotonic

from cv_bridge import CvBridge
import cv2
from message_filters import ApproximateTimeSynchronizer, Subscriber
import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformListener

from .perception import depth_masks, depth_points, estimate_carton, highest_cartons


class Camera(Node):
    def __init__(self):
        super().__init__('inspect_cartons')
        self.frame = None
        self.intrinsics = None
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.rgb = Subscriber(self, Image, '/camera/image', qos_profile=qos_profile_sensor_data)
        self.depth = Subscriber(self, Image, '/camera/depth_image', qos_profile=qos_profile_sensor_data)
        self.sync = ApproximateTimeSynchronizer([self.rgb, self.depth], queue_size=5, slop=0.05)
        self.sync.registerCallback(self.receive_frame)
        self.info = self.create_subscription(CameraInfo, '/camera/camera_info', self.receive_info,
                                             qos_profile_sensor_data)

    def receive_frame(self, rgb, depth):
        self.frame = (rgb, depth)

    def receive_info(self, info):
        self.intrinsics = np.array(info.k).reshape(3, 3)

    def capture(self, timeout=45):
        deadline = monotonic() + timeout
        while monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.frame is None or self.intrinsics is None:
                continue
            rgb, depth = self.frame
            stamp = Time.from_msg(depth.header.stamp)
            if not self.buffer.can_transform('world', depth.header.frame_id, stamp):
                continue
            tf = self.buffer.lookup_transform('world', depth.header.frame_id, stamp, timeout=Duration(seconds=1))
            q, t = tf.transform.rotation, tf.transform.translation
            transform = np.eye(4)
            transform[:3, :3] = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
            transform[:3, 3] = [t.x, t.y, t.z]
            bridge = CvBridge()
            image = bridge.imgmsg_to_cv2(rgb, desired_encoding='bgr8')
            depths = bridge.imgmsg_to_cv2(depth, desired_encoding='passthrough')
            if depths.dtype == np.uint16:
                depths = depths.astype(np.float32) / 1000
            return image, depths, self.intrinsics, transform
        raise TimeoutError('No synchronized RGB-D, camera intrinsics, or camera transform received.')


def inspect(image, depths, intrinsics, transform, scene, backend='depth'):
    points = depth_points(depths, intrinsics, transform)
    source = next(f for f in scene['fixtures'] if f['name'] == 'source_pallet')
    remote = None
    if backend == 'roboflow':
        from .roboflow import RoboflowModels
        remote = RoboflowModels()
        masks = remote.segment(image)
    elif backend == 'depth':
        masks = depth_masks(points, source)
    else:
        raise ValueError('backend must be depth or roboflow')
    cartons, rejected = [], []
    annotated = image.copy()
    for index, mask in enumerate(masks, 1):
        name = f'detected_{index}'
        try:
            carton = estimate_carton(name, mask, points, scene['carton']['dimensions'])
            x, y, _ = carton.center
            if abs(x-source['position'][0]) > source['size'][0]/2 or abs(y-source['position'][1]) > source['size'][1]/2:
                continue
            cartons.append(carton)
            pixel_y, pixel_x = np.where(mask)
            anchor = (int(np.median(pixel_x)), int(np.median(pixel_y)))
            contours, _ = cv2.findContours(mask.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            cv2.drawContours(annotated, contours, -1, (0, 220, 0), 2)
            cv2.putText(annotated, name, anchor, cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 255), 1)
        except ValueError as error:
            rejected.append({'id': name, 'reason': str(error)})
    candidates = highest_cartons(cartons)
    decision = None
    if candidates:
        decision = remote.select(annotated, candidates) if remote else {
            'selected_id': candidates[0].name, 'reason': 'Depth-only baseline: highest valid top surface.'}
    return annotated, {'backend': backend, 'cartons': [c.to_dict() for c in cartons],
                       'decision': decision, 'rejected': rejected}
