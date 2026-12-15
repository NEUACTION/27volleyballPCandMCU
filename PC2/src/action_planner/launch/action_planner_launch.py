from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    declared_mode = DeclareLaunchArgument(
        'mode',
        default_value='run',
        description='Application mode: run/self-check/re_area2/re_area3/test')
    declared_upper_task = DeclareLaunchArgument(
        'upper_task',
        default_value='leg_vel',
        description='Upper task: plate/slide/arm/serve/leg_pos/leg_pvt/leg_vel/leg_test')
    declared_serve_mode = DeclareLaunchArgument(
        'serve_mode',
        default_value='high',
        description='Serve mode: high/highdown/low/lowup')

    action_planner_node = Node(
        package='action_planner',
        executable='action_planner',
        name='actionPlannerNode',
        output='screen',
        parameters=[{
            'mode': LaunchConfiguration('mode'),
            'upper_task': LaunchConfiguration('upper_task'),
            'serve_mode': LaunchConfiguration('serve_mode'),
        }])

    return LaunchDescription([
        declared_mode,
        declared_upper_task,
        declared_serve_mode,
        action_planner_node,
    ])
