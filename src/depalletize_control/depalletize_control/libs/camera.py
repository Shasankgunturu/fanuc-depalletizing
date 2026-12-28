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

from . import inference
from .perception import clearance, depth_masks, depth_points, estimate_carton, top_surface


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
        self.frame = None
        started = self.get_clock().now()
        deadline = monotonic() + timeout
        while monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.frame is None or self.intrinsics is None:
                continue
            rgb, depth = self.frame
            stamp = Time.from_msg(depth.header.stamp)
            if stamp < started or not self.buffer.can_transform('world', depth.header.frame_id, stamp):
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


def inspect(image, depths, intrinsics, transform, scene, backend='depth', confidence=0.70):
    if image.shape[:2] != depths.shape:
        raise ValueError('RGB and depth must be registered at the same resolution.')
    points = depth_points(depths, intrinsics, transform)
    source = next(f for f in scene['fixtures'] if f['name'] == 'source_pallet')
    annotated = image.copy()
    remote = None
    sam = backend in ('sam3', 'sam3_qwen')
    if sam:
        height, width = depths.shape
        x, y, w, h = scene['camera'].get('source_crop', [0, 0, width, height])
        if min(x, y) < 0 or min(w, h) <= 0 or x+w > width or y+h > height:
            raise ValueError('camera.source_crop must lie inside the RGB-D image.')
        crop = np.s_[y:y+h, x:x+w]
        # Backproject before cropping so the calibrated principal point stays valid.
        points = points[crop]
        masks = inference.segment(image[crop], confidence)
    elif backend == 'roboflow':
        from .roboflow import RoboflowModels
        remote = RoboflowModels()
        masks = remote.segment(image)
    elif backend == 'depth':
        masks = depth_masks(points, source)
    else:
        raise ValueError('backend must be depth, sam3, sam3_qwen or roboflow')
    cartons, rejected = [], []
    view = annotated[crop] if sam else annotated
    pallet_top = source['position'][2] + source['size'][2] / 2
    for index, mask in enumerate(masks, 1):
        name = str(index) if sam else f'detected_{index}'
        try:
            surface = top_surface(mask & (points[:, :, 2] > pallet_top + 0.08), points)
            carton = estimate_carton(name, surface, points, scene['carton']['dimensions'],
                                     upright=not sam)
            x, y, _ = carton.center
            if abs(x-source['position'][0]) > source['size'][0]/2 or abs(y-source['position'][1]) > source['size'][1]/2:
                continue
            if any(np.linalg.norm(np.subtract(c.center, carton.center)) < 0.12 for c in cartons):
                raise ValueError('Duplicate carton candidate.')
            rows, cols = np.where(surface)
            distances = np.linalg.norm(points[surface, :2] - [x, y], axis=1)
            nearest = np.argmin(distances)
            anchor = (int(cols[nearest]), int(rows[nearest]))
            scale = float(transform[2, 3] - carton.top) / max(intrinsics[0, 0], intrinsics[1, 1])
            carton.clearance = clearance(surface, anchor, float(scale), distances[nearest])
            cartons.append(carton)
            contours, _ = cv2.findContours(surface.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            cv2.drawContours(view, contours, -1, (0, 220, 0), 1)
            if sam:
                cv2.circle(view, anchor, 10, (0, 0, 190), -1)
                cv2.putText(view, name, (anchor[0]-5, anchor[1]+5), cv2.FONT_HERSHEY_SIMPLEX,
                            0.45, (255, 255, 255), 1, cv2.LINE_AA)
            else:
                cv2.putText(view, name, anchor, cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 255), 1)
        except ValueError as error:
            rejected.append({'id': name, 'reason': str(error)})
    # Keep obstructed cartons in the collision scene, but not in the pick list.
    highest = max((c.top for c in cartons), default=0.0)
    candidates = [c for c in cartons if c.top >= highest - 0.025 and c.clearance >= 0.050]
    decision = None
    if candidates:
        if backend == 'sam3_qwen':
            decision = inference.select(view, candidates)
        elif remote:
            decision = remote.select(annotated, candidates)
        else:
            target = max(candidates, key=lambda c: c.top)
            decision = {'selected_id': target.name, 'reason': 'Highest valid top surface.'}
    return annotated, {'backend': backend, 'cartons': [c.to_dict() for c in cartons],
                       'decision': decision, 'rejected': rejected}
