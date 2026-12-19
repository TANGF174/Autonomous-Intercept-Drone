from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    mode_arg = DeclareLaunchArgument(
        'motion_mode',
        default_value='circle',
        description='Target motion mode: linear, linear_one_way, circle, sinusoidal, random_walk'
    )
    prefix_arg = DeclareLaunchArgument(
        'px4_topic_prefix', default_value='/px4_2/fmu',
        description='PX4 ROS topic prefix for the target aircraft')
    target_system_arg = DeclareLaunchArgument(
        'target_system', default_value='3',
        description='MAVLink system id of the target aircraft')
    altitude_arg = DeclareLaunchArgument(
        'target_altitude_m', default_value='5.0',
        description='Positive altitude above the spawn point in metres')
    path_length_arg = DeclareLaunchArgument(
        'linear_path_length',
        default_value='20.0',
        description='Total endpoint-to-endpoint straight path length in metres'
    )
    speed_arg = DeclareLaunchArgument(
        'linear_max_speed',
        default_value='3.0',
        description='Maximum target speed in m/s'
    )
    acceleration_arg = DeclareLaunchArgument(
        'linear_acceleration',
        default_value='2.0',
        description='Acceleration and braking magnitude in m/s^2'
    )
    axis_arg = DeclareLaunchArgument(
        'linear_axis', default_value='x',
        description='One-way path definition: north, east, or heading/course for a 2D diagonal')
    direction_arg = DeclareLaunchArgument(
        'linear_direction', default_value='-1.0',
        description='One-way path direction on target local NED X: -1 or +1')
    yaw_arg = DeclareLaunchArgument(
        'linear_yaw_deg', default_value='180.0',
        description='Fixed target yaw during straight flight in degrees')
    position_tolerance_arg = DeclareLaunchArgument(
        'staging_position_tolerance',
        default_value='0.35',
        description='3D staging position tolerance in metres'
    )
    velocity_tolerance_arg = DeclareLaunchArgument(
        'staging_velocity_tolerance',
        default_value='0.25',
        description='3D staging speed tolerance in m/s'
    )
    stable_duration_arg = DeclareLaunchArgument(
        'staging_stable_duration',
        default_value='1.0',
        description='Continuous stable duration before motion starts in seconds'
    )

    target_node = Node(
        package='uav_target_sim',
        executable='uav_target_sim',
        name='uav_target_sim',
        output='screen',
        parameters=[{
            'motion_mode': LaunchConfiguration('motion_mode'),
            'px4_topic_prefix': LaunchConfiguration('px4_topic_prefix'),
            'target_system': LaunchConfiguration('target_system'),
            'target_altitude_m': LaunchConfiguration('target_altitude_m'),
            'linear_path_length': LaunchConfiguration('linear_path_length'),
            'linear_max_speed': LaunchConfiguration('linear_max_speed'),
            'linear_acceleration': LaunchConfiguration('linear_acceleration'),
            'linear_axis': ParameterValue(
                LaunchConfiguration('linear_axis'), value_type=str),
            'linear_direction': LaunchConfiguration('linear_direction'),
            'linear_yaw_deg': LaunchConfiguration('linear_yaw_deg'),
            'staging_position_tolerance': LaunchConfiguration('staging_position_tolerance'),
            'staging_velocity_tolerance': LaunchConfiguration('staging_velocity_tolerance'),
            'staging_stable_duration': LaunchConfiguration('staging_stable_duration'),
        }],
    )

    return LaunchDescription([
        mode_arg,
        prefix_arg,
        target_system_arg,
        altitude_arg,
        path_length_arg,
        speed_arg,
        acceleration_arg,
        axis_arg,
        direction_arg,
        yaw_arg,
        position_tolerance_arg,
        velocity_tolerance_arg,
        stable_duration_arg,
        target_node,
    ])
