from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    # Static TF: camera mounted top-down, 0.8 m above panda_link0, looking down.
    # Rotation maps OpenCV camera axes (x-right, y-down, z-forward) onto base
    # axes (x-forward, y-left, z-up) for a downward-looking mount.
    # Quaternion: 180 deg about base Y axis then 90 deg about base Z -> (0.707, 0.707, 0, 0)
    # For simplicity here we use a top-down pose: camera z points down (base -z).
    static_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='camera_link_tf',
        arguments=[
            '--x', '0.45', '--y', '0.0', '--z', '0.80',
            '--roll', '3.14159', '--pitch', '0.0', '--yaw', '1.5708',
            '--frame-id', 'panda_link0',
            '--child-frame-id', 'camera_link',
        ],
    )

    vision = Node(
        package='twa_vision',
        executable='vision_node.py',
        name='vision_node',
        output='screen',
        emulate_tty=True,
    )

    controller = Node(
        package='twa_vision',
        executable='moveit_controller',
        name='moveit_controller',
        output='screen',
        emulate_tty=True,
    )

    return LaunchDescription([static_tf, vision, controller])
