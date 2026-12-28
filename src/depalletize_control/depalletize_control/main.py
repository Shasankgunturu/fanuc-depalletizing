import json
from math import pi, remainder
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
import cv2
from moveit_msgs.msg import AttachedCollisionObject, CollisionObject
from std_srvs.srv import SetBool
import numpy as np
import rclpy
from rclpy.node import Node

from .libs.camera import Camera, inspect
from .libs.motion import Motion
from .libs.scene import Scene, collision_box, read_scene


def main(args=None):
    rclpy.init(args=args)
    node = Camera()
    default = str(Path(get_package_share_directory('depalletize_description')) / 'config/scene.yaml')
    path = node.declare_parameter('scene_file', default).value
    backend = node.declare_parameter('backend', 'depth').value
    confidence = node.declare_parameter('confidence', 0.45).value
    output = node.declare_parameter('output', '').value
    update_scene = node.declare_parameter('update_scene', False).value
    try:
        scene = read_scene(path)
        image, depths, intrinsics, transform = node.capture()
        annotated, result = inspect(image, depths, intrinsics, transform, scene, backend, confidence)
        node.get_logger().info(f'{len(result["cartons"])} carton poses; decision={result["decision"]}')
        if update_scene and result['cartons']:
            source = next(f for f in scene['fixtures'] if f['name'] == 'source_pallet')
            Scene(node).observe(result['cartons'], source)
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
    try:
        Scene(node).update(objects, contact=('pedestal', 'floor', True))
        node.get_logger().info(f'Loaded {len(objects)} collision objects, arrangement {arrangement}.')
    finally:
        node.destroy_node()
        rclpy.shutdown()


def transfer(args=None):
    rclpy.init(args=args)
    node = Camera()
    try:
        default = str(Path(get_package_share_directory('depalletize_description')) / 'config/scene.yaml')
        scene = read_scene(node.declare_parameter('scene_file', default).value)
        backend = node.declare_parameter('backend', 'sam3_qwen').value
        confidence = node.declare_parameter('confidence', 0.45).value
        fixtures = {item['name']: item for item in scene['fixtures']}
        source, destination = fixtures['source_pallet'], fixtures['destination_pallet']
        world = Scene(node)
        arm = Motion(node)
        suction = node.create_client(SetBool, '/suction/set')
        if not node.get_parameter('use_sim_time').value or not suction.wait_for_service(timeout_sec=10):
            raise RuntimeError('Transfer requires Gazebo and simulated suction')
        count = node.declare_parameter('count', 1).value
        if not 1 <= count <= 5:
            raise ValueError('Choose between one and five cartons')
        objects = {c.id for c in world.current().world.collision_objects}
        if not fixtures.keys() <= objects:
            raise RuntimeError('MoveIt fixtures are missing')
        if any(name.startswith('placed_') for name in objects):
            raise RuntimeError('Start with an empty destination pallet')
        log = node.get_logger().info
        px, py, pz = destination['position']
        width, depth, thickness = destination['size']
        # Three columns, two rows; leave the farthest corner out of reach empty.
        pallet_top = source['position'][2] + source['size'][2]/2
        slots = [(0, -1), (-1, -1), (1, 1), (0, 1), (-1, 1)]
        for index, (column, row) in enumerate(slots[:count]):
            _, result = inspect(*node.capture(), scene, backend, confidence)
            if not result['decision']:
                raise RuntimeError('No accessible carton')
            log(f'Pick {index + 1}: {result["decision"]}')
            target = next(c for c in result['cartons'] if c['name'] == result['decision']['selected_id'])
            short, long, height = target['dimensions']
            if short + 0.02 > width/3 or long + 0.02 > depth/2:
                raise RuntimeError('Carton does not fit the destination grid')
            # Each exposed top represents one column of aligned cartons.
            cartons = result['cartons']
            layers = [(c['top'] - pallet_top) / c['dimensions'][2] for c in cartons]
            if any(abs(n - round(n)) > 0.05 or n < 0.95 for n in layers) or sum(map(round, layers)) != 5 - index:
                raise RuntimeError('Observed stacks do not account for all remaining cartons')
            world.observe(cartons, source)
            name = 'box_' + target['name']
            x, y, top = target['top_center']
            dx = px + column * width/3
            dy = py + row * depth/4
            base = pz + thickness/2
            release = base + height + 0.005
            turn = remainder(-target['yaw'], pi)
            log(f'Approach {name} at {x:.3f}, {y:.3f}, {top:.3f}')
            arm.move(x, y, top + 0.12, 0.0)
            world.update(contact=('vacuum_gripper', name, True))
            try:
                arm.line(x, y, top - 0.001, 0.0)
                arm.vacuum(suction, True)
                payload = AttachedCollisionObject(link_name='vacuum_gripper', touch_links=['vacuum_gripper'],
                                                  object=CollisionObject(id=name, operation=CollisionObject.ADD))
                world.update(payload=payload)
                log('Lift and transfer')
                carry = max(top + 0.12, base + 2*height + 0.08)
                arm.line(x, y, carry, 0.0)
                # Clear neighboring stacks before rotating the payload.
                if any(c is not target and c['top'] >= carry - height for c in cartons):
                    arm.line(x, 0.0, carry, 0.0)
                arm.line(dx, dy, carry, turn)
                arm.line(dx, dy, release, turn)
                arm.vacuum(suction, False)
                payload.object.operation = CollisionObject.REMOVE
                world.update(payload=payload)
                arm.line(dx, dy, release + 0.15, turn)
                placed = collision_box(f'placed_{index + 1}', (short, long, height),
                                       (dx, dy, base + height/2))
                world.update([CollisionObject(id=name, operation=CollisionObject.REMOVE), placed])
            finally:
                world.update(contact=('vacuum_gripper', name, False))
            log(f'Released carton {index + 1} and retreated')
            if index + 1 < count:
                arm.home()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
