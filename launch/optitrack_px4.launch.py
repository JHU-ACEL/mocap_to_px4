from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import EmitEvent
from launch.actions import RegisterEventHandler
from launch.actions import SetEnvironmentVariable
from launch.events.matchers import matches_action
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode
from launch_ros.actions import Node
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from launch_ros.parameter_descriptions import ParameterValue
from lifecycle_msgs.msg import Transition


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
    driver_node = LifecycleNode(
        package='mocap4r2_optitrack_driver',
        executable='mocap4r2_optitrack_driver_main',
        name='mocap4r2_optitrack_driver_node',
        namespace='',
        output='screen',
        parameters=[
            {
                'connection_type': 'Multicast',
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

    configure_driver = EmitEvent(
        event=ChangeState(
            lifecycle_node_matcher=matches_action(driver_node),
            transition_id=Transition.TRANSITION_CONFIGURE,
        )
    )

    activate_driver = RegisterEventHandler(
        OnStateTransition(
            target_lifecycle_node=driver_node,
            goal_state='inactive',
            entities=[
                EmitEvent(
                    event=ChangeState(
                        lifecycle_node_matcher=matches_action(driver_node),
                        transition_id=Transition.TRANSITION_ACTIVATE,
                    )
                )
            ],
        )
    )

    return LaunchDescription(
        [
            SetEnvironmentVariable('RCUTILS_LOGGING_USE_STDOUT', '1'),
            SetEnvironmentVariable('RCUTILS_LOGGING_BUFFERED_STREAM', '1'),
            *_launch_arguments(),
            driver_node,
            adapter_node,
            activate_driver,
            configure_driver,
        ]
    )
