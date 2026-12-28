"""Shared workcell configuration for Gazebo and MoveIt's collision scene."""

from math import cos, isfinite, sin
from pathlib import Path
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Pose
from moveit_msgs.msg import (AllowedCollisionEntry, CollisionObject,
                             PlanningScene, PlanningSceneComponents)
from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene
import rclpy
from shape_msgs.msg import SolidPrimitive
import yaml


def read_scene(path, arrangement=None):
    scene = yaml.safe_load(Path(path).read_text())
    dimensions = scene['carton']['dimensions']
    if len(dimensions) != 3 or any(not isfinite(x) or x <= 0 for x in dimensions):
        raise ValueError('Carton dimensions must be three positive metres.')
    if not isfinite(scene['carton']['mass']) or scene['carton']['mass'] <= 0:
        raise ValueError('Carton mass must be positive.')
    if arrangement is None:
        return scene
    if arrangement not in scene['arrangements']:
        raise ValueError(f'Unknown arrangement: {arrangement}')
    cartons = scene['arrangements'][arrangement]
    if len(cartons) != 5 or len({box['name'] for box in cartons}) != 5:
        raise ValueError('Each arrangement needs five uniquely named cartons.')
    for box in cartons:
        if len(box['position']) != 3 or not all(isfinite(x) for x in box['position'] + [box['yaw']]):
            raise ValueError(f'Invalid pose: {box["name"]}')
    scene['cartons'] = cartons
    return scene


def quaternion(yaw):
    return (0.0, 0.0, sin(yaw / 2), cos(yaw / 2))


def collision_box(name, size, position, yaw=0.0):
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = map(float, position)
    pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = quaternion(yaw)
    obj = CollisionObject()
    obj.header.frame_id = 'world'
    obj.id = name
    obj.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=list(map(float, size)))]
    obj.primitive_poses = [pose]
    obj.operation = CollisionObject.ADD
    return obj


class Scene:
    def __init__(self, node):
        self.node = node
        self.read = node.create_client(GetPlanningScene, '/get_planning_scene')
        self.apply = node.create_client(ApplyPlanningScene, '/apply_planning_scene')
        for client in (self.read, self.apply):
            if not client.wait_for_service(timeout_sec=30):
                raise RuntimeError(f'{client.srv_name} unavailable')

    def current(self):
        request = GetPlanningScene.Request()
        request.components.components = (PlanningSceneComponents.WORLD_OBJECT_NAMES |
                                         PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS |
                                         PlanningSceneComponents.ALLOWED_COLLISION_MATRIX)
        future = self.read.call_async(request)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=10)
        if not future.done():
            raise RuntimeError('MoveIt scene query timed out')
        return future.result().scene

    def update(self, objects=(), payload=None, contact=None):
        scene = PlanningScene(is_diff=True)
        scene.robot_state.is_diff = True
        scene.world.collision_objects = list(objects)
        if payload is not None:
            scene.robot_state.attached_collision_objects = [payload]
        if contact is not None:
            first, second, allowed = contact
            matrix = self.current().allowed_collision_matrix
            for name in (first, second):
                if name not in matrix.entry_names:
                    matrix.entry_names.append(name)
                    for row in matrix.entry_values:
                        row.enabled.append(False)
                    matrix.entry_values.append(AllowedCollisionEntry(enabled=[False]*len(matrix.entry_names)))
            i, j = matrix.entry_names.index(first), matrix.entry_names.index(second)
            matrix.entry_values[i].enabled[j] = matrix.entry_values[j].enabled[i] = allowed
            scene.allowed_collision_matrix = matrix
        future = self.apply.call_async(ApplyPlanningScene.Request(scene=scene))
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=10)
        if not future.done() or not future.result().success:
            raise RuntimeError('MoveIt rejected the scene update')

    def observe(self, cartons, pallet):
        current = self.current()
        if current.robot_state.attached_collision_objects:
            raise RuntimeError('Cannot replace the scene while carrying a carton')
        previous = [obj.id for obj in current.world.collision_objects
                    if obj.id.startswith(('carton_', 'box_', 'support_'))]
        objects = [CollisionObject(id=name, operation=CollisionObject.REMOVE) for name in previous]
        floor = pallet['position'][2] + pallet['size'][2]/2
        for carton in cartons:
            name = carton['name']
            x, y, z = carton['center']
            w, d, h = carton['dimensions']
            yaw = carton['yaw']
            objects.append(collision_box('box_' + name, (w, d, h), (x, y, z), yaw))
            # Occupied space below a raised carton, not a guessed hidden pose.
            gap = z - h/2 - floor
            if gap > 0.01:
                objects.append(collision_box('support_' + name, (w, d, gap),
                                             (x, y, floor + gap/2), yaw))
        self.update(objects, contact=('pedestal', 'floor', True))


def _text(parent, tag, value):
    ET.SubElement(parent, tag).text = str(value)


def _box(world, name, position, size, color):
    model = ET.SubElement(world, 'model', name=name)
    _text(model, 'static', 'true')
    _text(model, 'pose', ' '.join(map(str, [*position, 0, 0, 0])))
    link = ET.SubElement(model, 'link', name='body')
    for kind in ('visual', 'collision'):
        element = ET.SubElement(link, kind, name=kind)
        geometry = ET.SubElement(element, 'geometry')
        _text(ET.SubElement(geometry, 'box'), 'size', ' '.join(map(str, size)))
        if kind == 'visual':
            material = ET.SubElement(element, 'material')
            _text(material, 'ambient', color)
            _text(material, 'diffuse', color)


def write_world(scene, path):
    assets = Path(get_package_share_directory('depalletize_description'))
    sdf = ET.parse(assets / 'worlds/warehouse.sdf').getroot()
    world = sdf.find('world')
    for fixture in scene['fixtures']:
        color = '0.32 0.22 0.12 1' if 'pallet' in fixture['name'] else '0.6 0.65 0.65 1'
        _box(world, fixture['name'], fixture['position'], fixture['size'], color)
    carton_dir = assets / 'models/carton'
    for index, carton in enumerate(scene['cartons']):
        model = ET.parse(carton_dir / 'model.sdf').getroot().find('model')
        # The assembled world lives in a temporary directory, not beside the textures.
        model.find('.//albedo_map').text = str(carton_dir / f'edge{index}.png')
        model.set('name', carton['name'])
        model.find('pose').text = ' '.join(map(str, [*carton['position'], 0, 0, carton['yaw']]))
        x, y, z = scene['carton']['dimensions']
        mass = scene['carton']['mass']
        for size in model.findall('.//box/size'):
            size.text = f'{x} {y} {z}'
        inertial = model.find('link/inertial')
        inertial.find('mass').text = str(mass)
        for axis, value in {'ixx': mass*(y*y+z*z)/12, 'iyy': mass*(x*x+z*z)/12,
                            'izz': mass*(x*x+y*y)/12}.items():
            inertial.find(f'inertia/{axis}').text = str(value)
        world.append(model)
    camera = scene['camera']
    model = ET.parse(assets / 'models/overhead_camera/model.sdf').getroot().find('model')
    model.find('pose').text = ' '.join(map(str, [*camera['position'], 0, 1.57079632679, 0]))
    camera_element = model.find('link/sensor/camera')
    camera_element.find('horizontal_fov').text = str(camera['horizontal_fov'])
    camera_element.find('image/width').text = str(camera['width'])
    camera_element.find('image/height').text = str(camera['height'])
    world.append(model)
    ET.indent(sdf)
    ET.ElementTree(sdf).write(path, encoding='unicode', xml_declaration=True)
    return Path(path)
