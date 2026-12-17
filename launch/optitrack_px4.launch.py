from launch import LaunchDescription                                                                                
from launch.actions import DeclareLaunchArgument                                                                    
from launch.actions import SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


LAUNCH_ARGUMENTS = (
    ('server_address', '0.0.0.0'),
    ('local_address', '0.0.0.0'),
    ('rigid_body_id', '-1'),
)


def _launch_arguments() -> list[DeclareLaunchArgument]:
    return [
        DeclareLaunchArgument(name, default_value=default) 
        for name, default in LAUNCH_ARGUMENTS
    ]



def generate_launch_description() -> LaunchDescription:                                                             
    # MOCAP4ROS2 2.0 OptiTrack driver. It configures and activates itself (autostart),
    # and converts Motive's default Y-up stream to Z-up (up_axis).
    driver_node = Node(
        package='mocap4r2_optitrack_driver',
        executable='optitrack_driver',
        name='optitrack_driver',
        namespace='',
        output='screen',
        parameters=[
            {
                'autostart': 'activate',
                'up_axis': 'y',
                'connection_type': 'multicast',
                'server_address': LaunchConfiguration('server_address'),
                'local_address': LaunchConfiguration('local_address'),
                'multicast_address': '239.255.42.99',
                'server_command_port': 1510,
                'server_data_port': 1511,
            }
        ],
    )

    adapter_node = Node(
        package='mocap_to_px4',
        executable='mocap_to_px4',
        name='mocap_to_px4',
        output='screen',
        parameters=[
            {
                'rigid_body_id': ParameterValue(LaunchConfiguration('rigid_body_id'), value_type=str)
            }
        ],
    )

    return LaunchDescription(
        [
            SetEnvironmentVariable('RCUTILS_LOGGING_USE_STDOUT', '1'),
            SetEnvironmentVariable('RCUTILS_LOGGING_BUFFERED_STREAM', '1'),
            *_launch_arguments(),
            driver_node,
            adapter_node,
        ]
    )

