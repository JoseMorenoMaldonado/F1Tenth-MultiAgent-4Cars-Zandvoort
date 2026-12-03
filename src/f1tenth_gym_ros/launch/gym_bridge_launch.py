from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import Command
from ament_index_python.packages import get_package_share_directory
import os, yaml

def generate_launch_description():
    ld = LaunchDescription()
    pkg_dir = get_package_share_directory('f1tenth_gym_ros')
    config = os.path.join(pkg_dir, 'config', 'sim.yaml')
    config_dict = yaml.safe_load(open(config, 'r'))
    num_agent = config_dict['bridge']['ros__parameters']['num_agent']

    ld.add_action(Node(
        package='rviz2', executable='rviz2', name='rviz',
        arguments=['-d', os.path.join(pkg_dir, 'launch', 'gym_bridge.rviz')]
    ))
    ld.add_action(Node(
        package='f1tenth_gym_ros', executable='gym_bridge', name='bridge', parameters=[config]
    ))
    ld.add_action(Node(
        package='nav2_map_server', executable='map_server',
        parameters=[{'yaml_filename': config_dict['bridge']['ros__parameters']['map_path'] + '.yaml'},
                    {'topic': 'map'}, {'frame_id': 'map'}, {'output': 'screen'}, {'use_sim_time': True}]
    ))
    ld.add_action(Node(
        package='nav2_lifecycle_manager', executable='lifecycle_manager',
        name='lifecycle_manager_localization', output='screen',
        parameters=[{'use_sim_time': True}, {'autostart': True}, {'node_names': ['map_server']}]
    ))

    robots = [
        ('ego', 'ego_racecar.xacro', 'ego_robot_description'),
        ('opp', 'opp_racecar.xacro', 'opp_robot_description'),
        ('opp2', 'opp2_racecar.xacro', 'opp2_robot_description'),
        ('opp3', 'opp3_racecar.xacro', 'opp3_robot_description'),
    ]
    for idx in range(num_agent):
        prefix, xacro_file, desc_topic = robots[idx]
        ld.add_action(Node(
            package='robot_state_publisher', executable='robot_state_publisher',
            name=f'{prefix}_robot_state_publisher',
            parameters=[{'robot_description': Command(['xacro ', os.path.join(pkg_dir, 'launch', xacro_file)])}],
            remappings=[('/robot_description', desc_topic)]
        ))
    return ld
