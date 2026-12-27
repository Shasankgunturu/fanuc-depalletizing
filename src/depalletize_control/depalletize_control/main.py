import json
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
import cv2
from moveit_msgs.msg import PlanningScene
from moveit_msgs.srv import ApplyPlanningScene
import numpy as np
import rclpy
from rclpy.node import Node

from .libs.camera import Camera, inspect
from .libs.scene import collision_box, read_scene


def main(args=None):
    rclpy.init(args=args)
    node = Camera()
    default = str(Path(get_package_share_directory('depalletize_description')) / 'config/scene.yaml')
    path = node.declare_parameter('scene_file', default).value
    backend = node.declare_parameter('backend', 'depth').value
    confidence = node.declare_parameter('confidence', 0.70).value
    output = node.declare_parameter('output', '').value
    try:
        scene = read_scene(path)
        image, depths, intrinsics, transform = node.capture()
        annotated, result = inspect(image, depths, intrinsics, transform, scene, backend, confidence)
        node.get_logger().info(f'{len(result["cartons"])} carton poses; decision={result["decision"]}')
        if output:
            folder = Path(output)
            folder.mkdir(parents=True, exist_ok=True)
            cv2.imwrite(str(folder / 'rgb.png'), image)
            cv2.imwrite(str(folder / 'detections.png'), annotated)
            np.savez_compressed(folder / 'rgbd.npz', depth=depths, K=intrinsics, world_from_camera=transform)
            (folder / 'detections.json').write_text(json.dumps(result, indent=2))
            node.get_logger().info(f'Saved camera output to {folder}')
    finally:
        node.destroy_node()
        rclpy.shutdown()


def load_scene(args=None):
    rclpy.init(args=args)
    node = Node('load_workcell_scene')
    default = str(Path(get_package_share_directory('depalletize_description')) / 'config/scene.yaml')
    path = node.declare_parameter('scene_file', default).value
    arrangement = node.declare_parameter('arrangement', 'a').value
    include_cartons = node.declare_parameter('include_cartons', True).value
    scene = read_scene(path, arrangement)
    objects = [collision_box(f['name'], f['size'], f['position']) for f in scene['fixtures']]
    if include_cartons:
        objects += [collision_box(c['name'], scene['carton']['dimensions'], c['position'], c['yaw'])
                    for c in scene['cartons']]
        node.get_logger().info('Bootstrap scene uses configured carton poses; this is not perception.')
    client = node.create_client(ApplyPlanningScene, '/apply_planning_scene')
    try:
        if not client.wait_for_service(timeout_sec=60):
            raise RuntimeError('MoveIt planning scene service did not start.')
        request = ApplyPlanningScene.Request(scene=PlanningScene(is_diff=True))
        request.scene.world.collision_objects = objects
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=15)
        if not future.done() or future.result() is None or not future.result().success:
            raise RuntimeError('MoveIt did not accept the workcell scene.')
        node.get_logger().info(f'Loaded {len(objects)} collision objects, arrangement {arrangement}.')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
