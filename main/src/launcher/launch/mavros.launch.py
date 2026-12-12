from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction, ExecuteProcess
from launch.launch_description_sources import AnyLaunchDescriptionSource, PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():
    return LaunchDescription([
        IncludeLaunchDescription(
            AnyLaunchDescriptionSource([
                PathJoinSubstitution([
                    FindPackageShare('mavros'), 'launch', 'apm.launch'
                ])
            ]),
            launch_arguments={
                'fcu_url': '/dev/ttyACM0:115200',
                'gcs_url': 'tcp-l://0.0.0.0:5760'
            }.items()
        ),
        
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                PathJoinSubstitution([
                    FindPackageShare('launcher'), 'launch', 'rosbridge.launch.py'
                ])
            ])
        ),
        
        TimerAction(
            period=60.0,
            actions=[
                ExecuteProcess(
                    cmd=['ros2', 'param', 'set', '/mavros/param', 'SYSID_MYGCS', '1'],
                    output='screen'
                ),
                ExecuteProcess(
                    cmd=['ros2', 'param', 'set', '/mavros/param', 'WP_RADIUS', '2'],
                    output='screen'
                ),
                ExecuteProcess(
                    cmd=['ros2', 'param', 'set', '/mavros/param', 'WP_SPEED', '2'], # speed wp
                    output='screen'
                ),
                ExecuteProcess(
                    cmd=['ros2', 'param', 'set', '/mavros/param', 'WP_ACCEL', '2'], # speed wp
                    output='screen'
                )
            ]
        )
    ])