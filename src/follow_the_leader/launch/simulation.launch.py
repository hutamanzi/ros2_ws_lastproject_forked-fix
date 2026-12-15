"""Launch Gazebo Harmonic with two namespaced TurtleBot3 Burger robots.

Leader:   tb3_1 at x = 1.0 m  (topics: /tb3_1/cmd_vel, /tb3_1/odom, /tb3_1/scan)
Follower: tb3_2 at x = 0.0 m  (topics: /tb3_2/cmd_vel, /tb3_2/odom, /tb3_2/scan)
"""

import os
import shutil
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, ExecuteProcess, RegisterEventHandler
from launch.event_handlers import OnShutdown
from launch_ros.actions import Node


def _set_child_text(parent: ET.Element, tag: str, value: str) -> None:
    child = parent.find(tag)
    if child is None:
        child = ET.SubElement(parent, tag)
    child.text = str(value)


def generate_launch_description() -> LaunchDescription:
    share = Path(get_package_share_directory('turtlebot3_gazebo'))
    model_path = share / 'models/turtlebot3_burger/model.sdf'
    raw_urdf = (share / 'urdf/turtlebot3_burger.urdf').read_text(encoding='utf-8')

    # Strip unexpanded ${namespace} placeholders in Jazzy turtlebot3_burger.urdf
    # because robot_state_publisher applies frame_prefix=f'{ns}/' cleanly.
    urdf = raw_urdf.replace('${namespace}', '')

    world_file = share / 'worlds/empty_world.world'
    world_tree = ET.parse(world_file)
    world_tree.getroot().set('version', '1.8')
    world = world_tree.getroot().find('world')
    assert world is not None, 'No <world> element found in empty_world.world'

    temp_dir = tempfile.mkdtemp(prefix='follow_leader_')

    actions = [
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', str(share / 'models')),
    ]

    bridge_args = [
        '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
    ]

    # Leader (tb3_1) at x = 1.0 m, Follower (tb3_2) at x = 0.0 m
    for ns, start_x in [('tb3_1', 1.0), ('tb3_2', 0.0)]:
        model = ET.parse(model_path).getroot().find('model')
        assert model is not None, f'No <model> element found in {model_path}'
        model.set('name', ns)

        # Resolve model:// URIs to absolute paths so Gazebo finds meshes reliably
        for uri in model.findall('.//uri'):
            if uri.text and uri.text.startswith('model://'):
                relative = uri.text.replace('model://', '', 1)
                mesh_path = (share / 'models' / relative).resolve()
                if not mesh_path.is_file():
                    raise FileNotFoundError(f'Missing TurtleBot3 mesh: {mesh_path}')
                uri.text = str(mesh_path)

        _set_child_text(model, 'pose', f'{start_x} 0 0.01 0 0 0')

        drive = next(
            p for p in model.findall('plugin') if 'DiffDrive' in p.get('name', '')
        )
        joints = next(
            p for p in model.findall('plugin') if 'JointStatePublisher' in p.get('name', '')
        )
        lidar = next(
            s for s in model.findall('.//sensor') if s.get('type') in ('gpu_lidar', 'lidar')
        )

        # Namespaced DiffDrive, Odometry, and TF frame IDs
        drive_cfg = {
            'topic': f'/{ns}/cmd_vel',
            'odom_topic': f'/{ns}/odom',
            'tf_topic': f'/{ns}/tf_gz',
            'frame_id': f'{ns}/odom',
            'child_frame_id': f'{ns}/base_footprint',
        }
        for key, val in drive_cfg.items():
            _set_child_text(drive, key, val)

        _set_child_text(joints, 'topic', f'/{ns}/joint_states')

        # Set BOTH gz_frame_id and frame_id so Gazebo Harmonic stamps tb3_X/base_scan
        _set_child_text(lidar, 'topic', f'/{ns}/scan')
        _set_child_text(lidar, 'gz_frame_id', f'{ns}/base_scan')
        _set_child_text(lidar, 'frame_id', f'{ns}/base_scan')

        for sensor in model.findall('.//sensor'):
            if sensor is not lidar:
                topic = sensor.findtext('topic') or sensor.get('name', 'sensor')
                _set_child_text(sensor, 'topic', f'/{ns}/{topic.lstrip("/")}')

        world.append(model)

        # Bridge cmd_vel as geometry_msgs/msg/Twist so teleop_twist_keyboard and
        # follower_controller (use_twist_stamped:=false) work directly out of the box.
        bridge_args += [
            f'/{ns}/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            f'/{ns}/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            f'/{ns}/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            f'/{ns}/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
            f'/{ns}/imu@sensor_msgs/msg/Imu[gz.msgs.IMU',
            f'/{ns}/tf_gz@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
        ]

        actions.append(
            Node(
                package='robot_state_publisher',
                executable='robot_state_publisher',
                namespace=ns,
                parameters=[{
                    'robot_description': urdf,
                    'frame_prefix': f'{ns}/',
                    'use_sim_time': True,
                }],
                remappings=[
                    ('/tf', '/tf'),
                    ('/tf_static', '/tf_static'),
                ],
                output='screen',
            )
        )

    sdf_file = os.path.join(temp_dir, 'two_burgers.sdf')
    world_tree.write(sdf_file, encoding='utf-8', xml_declaration=True)

    actions += [
        ExecuteProcess(
            cmd=['gz', 'sim', '-r', sdf_file],
            output='screen',
        ),
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            arguments=bridge_args,
            remappings=[
                ('/tb3_1/tf_gz', '/tf'),
                ('/tb3_2/tf_gz', '/tf'),
            ],
            output='screen',
        ),
        RegisterEventHandler(
            OnShutdown(
                on_shutdown=lambda event, context: shutil.rmtree(
                    temp_dir, ignore_errors=True
                )
            )
        ),
    ]

    return LaunchDescription(actions)
