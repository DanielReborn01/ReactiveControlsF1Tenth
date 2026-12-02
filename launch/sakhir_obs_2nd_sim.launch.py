import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('follow_the_gap_pkg')
    gym_share = get_package_share_directory('f1tenth_gym_ros')

    map_path = os.path.join(pkg_share, 'maps', 'Sakhir_map_obs_2nd')
    sim_yaml = os.path.join(pkg_share, 'maps', 'sim_obs_2nd.yaml')

    custom_rviz = os.path.join(pkg_share, 'launch', 'gym_bridge_4cars.rviz')
    rviz_config = custom_rviz if os.path.exists(custom_rviz) else os.path.join(gym_share, 'launch', 'gym_bridge.rviz')

    ego_xacro = os.path.join(gym_share, 'launch', 'ego_racecar.xacro')
    opp_xacro = os.path.join(gym_share, 'launch', 'opp_racecar.xacro')

    ego_urdf = os.popen(f'xacro {ego_xacro}').read()
    opp1_urdf = os.popen(f'xacro {opp_xacro}').read()
    opp2_urdf = opp1_urdf.replace('opp_racecar', 'opp2_racecar')
    opp3_urdf = opp1_urdf.replace('opp_racecar', 'opp3_racecar')

    num_agent_arg = DeclareLaunchArgument(
        'num_agent',
        default_value='4',
        description='Numero de vehiculos en pista (1 a 4)'
    )

    bridge_node = Node(
        package='follow_the_gap_pkg',
        executable='multi_gym_bridge',
        name='bridge',
        parameters=[
            sim_yaml,
            {
                'map_path': map_path,
                'num_agent': LaunchConfiguration('num_agent'),
            }
        ],
        output='screen'
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz',
        arguments=['-d', rviz_config]
    )

    map_server_node = Node(
        package='nav2_map_server',
        executable='map_server',
        parameters=[
            {'yaml_filename': map_path + '.yaml'},
            {'topic': 'map'},
            {'frame_id': 'map'},
            {'output': 'screen'},
            {'use_sim_time': True}
        ]
    )

    nav_lifecycle_node = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_localization',
        output='screen',
        parameters=[
            {'use_sim_time': True},
            {'autostart': True},
            {'node_names': ['map_server']}
        ]
    )

    ego_robot_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='ego_robot_state_publisher',
        parameters=[{'robot_description': ego_urdf}],
        remappings=[('/robot_description', 'ego_robot_description')]
    )

    opp1_robot_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='opp_robot_state_publisher',
        parameters=[{'robot_description': opp1_urdf}],
        remappings=[('/robot_description', 'opp_robot_description')]
    )

    opp2_robot_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='opp2_robot_state_publisher',
        parameters=[{'robot_description': opp2_urdf}],
        remappings=[('/robot_description', 'opp2_robot_description')]
    )

    opp3_robot_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='opp3_robot_state_publisher',
        parameters=[{'robot_description': opp3_urdf}],
        remappings=[('/robot_description', 'opp3_robot_description')]
    )

    return LaunchDescription([
        num_agent_arg,
        rviz_node,
        bridge_node,
        nav_lifecycle_node,
        map_server_node,
        ego_robot_publisher,
        opp1_robot_publisher,
        opp2_robot_publisher,
        opp3_robot_publisher,
    ])
