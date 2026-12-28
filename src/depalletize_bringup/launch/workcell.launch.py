from pathlib import Path
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro
import yaml

from depalletize_control.libs.scene import read_scene, write_world


def start(context):
    simulation = LaunchConfiguration('simulation').perform(context)
    if simulation not in ('mock', 'gazebo'):
        raise ValueError('simulation must be mock or gazebo')
    arrangement = LaunchConfiguration('arrangement').perform(context)
    gui = LaunchConfiguration('gui').perform(context).lower() == 'true'
    rviz = LaunchConfiguration('rviz').perform(context).lower() == 'true'
    include_cartons = LaunchConfiguration('include_cartons').perform(context).lower() == 'true'
    description = Path(get_package_share_directory('depalletize_description'))
    config = description / 'config/moveit'
    scene_file = LaunchConfiguration('scene_file').perform(context) or str(description / 'config/scene.yaml')
    scene = read_scene(scene_file, arrangement)
    controllers = str(description / 'config/ros2_controllers.yaml')
    urdf = xacro.process_file(str(description / 'urdf/workcell.urdf.xacro'),
                              mappings={'simulation': simulation, 'controllers_file': controllers}).toxml()
    use_sim_time = simulation == 'gazebo'
    moveit = {
        'robot_description': urdf,
        'robot_description_semantic': (config / 'workcell.srdf').read_text(),
        'robot_description_kinematics': yaml.safe_load((config / 'kinematics.yaml').read_text()),
        'robot_description_planning': yaml.safe_load((config / 'joint_limits.yaml').read_text()),
        'planning_pipelines': ['ompl'],
        'default_planning_pipeline': 'ompl',
        'ompl': yaml.safe_load((config / 'ompl_planning.yaml').read_text()),
        **yaml.safe_load((config / 'moveit_controllers.yaml').read_text()),
        'publish_robot_description_semantic': True,
        'publish_planning_scene': True,
        'publish_geometry_updates': True,
        'publish_state_updates': True,
        'publish_transforms_updates': True,
        'use_sim_time': use_sim_time,
    }
    nodes = [Node(package='robot_state_publisher', executable='robot_state_publisher',
                  parameters=[{'robot_description': urdf, 'use_sim_time': use_sim_time}]),
             Node(package='moveit_ros_move_group', executable='move_group', parameters=[moveit], output='screen')]
    if simulation == 'mock':
        nodes.append(Node(package='controller_manager', executable='ros2_control_node',
                          parameters=[controllers], remappings=[('~/robot_description', '/robot_description')],
                          output='screen'))
    else:
        directory = Path(tempfile.mkdtemp(prefix='depalletize-'))
        world = write_world(scene, directory / 'warehouse.sdf')
        gazebo = Path(get_package_share_directory('ros_gz_sim')) / 'launch/gz_sim.launch.py'
        nodes += [
            AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH',
                                      str(Path(get_package_share_directory('fanuc_crx_description')).parent)),
            IncludeLaunchDescription(PythonLaunchDescriptionSource(str(gazebo)),
                                     launch_arguments={'gz_args': f'-r {"" if gui else "-s --headless-rendering"} {world}'}.items()),
            Node(package='ros_gz_sim', executable='create',
                 arguments=['-world', 'warehouse', '-name', 'crx', '-topic', '/robot_description'], output='screen'),
            Node(package='depalletize_control', executable='vacuum', parameters=[{
                'use_sim_time': True, 'cartons': [c['name'] for c in scene['cartons']],
            }], output='screen'),
            Node(package='ros_gz_bridge', executable='parameter_bridge', parameters=[{
                'config_file': str(description / 'config/ros_gz_bridge.yaml'),
                'override_frame_id': 'camera_optical_frame',
            }]),
        ]
    for controller in ('joint_state_broadcaster', 'arm_controller'):
        nodes.append(Node(package='controller_manager', executable='spawner',
                          arguments=[controller, '--controller-manager-timeout', '120'], output='screen'))
    camera = scene['camera']['position']
    nodes.append(Node(package='tf2_ros', executable='static_transform_publisher', arguments=[
        '--x', str(camera[0]), '--y', str(camera[1]), '--z', str(camera[2]),
        '--qx', '0.7071067811865476', '--qy', '-0.7071067811865476', '--qz', '0', '--qw', '0',
        '--frame-id', 'world', '--child-frame-id', 'camera_optical_frame']))
    nodes.append(Node(package='depalletize_control', executable='load_scene', parameters=[
        {'scene_file': scene_file, 'arrangement': arrangement, 'include_cartons': include_cartons,
         'use_sim_time': use_sim_time}], output='screen'))
    if rviz:
        nodes.append(Node(package='rviz2', executable='rviz2', arguments=['-d', str(description / 'rviz/moveit.rviz')],
                          parameters=[moveit]))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('simulation', default_value='mock', choices=['mock', 'gazebo']),
        DeclareLaunchArgument('arrangement', default_value='a'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('include_cartons', default_value='false',
                                      description='Load configured carton poses into MoveIt before inspection.'),
        DeclareLaunchArgument('scene_file', default_value=''),
        OpaqueFunction(function=start),
    ])
