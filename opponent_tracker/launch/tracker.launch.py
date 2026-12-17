from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def launch_tracker(context):
    overrides = {
        'isRed': ParameterValue(LaunchConfiguration('isRed'), value_type=bool),
        'prior_map_path': ParameterValue(LaunchConfiguration('prior_map_path'), value_type=str),
    }
    voxel_size = LaunchConfiguration('voxel_size').perform(context)
    if voxel_size:
        overrides['extraction.voxel_size'] = float(voxel_size)
    return [Node(
        package='opponent_tracker', executable='opponent_tracker', output='screen',
        parameters=[LaunchConfiguration('params_file'), overrides],
    )]


def generate_launch_description():
    share = FindPackageShare('opponent_tracker')
    return LaunchDescription([
        DeclareLaunchArgument('isRed', choices=['true', 'false'], description='红方 true，蓝方 false'),
        DeclareLaunchArgument('rviz', default_value='false', description='显示点云提取结果'),
        DeclareLaunchArgument('params_file', default_value=PathJoinSubstitution(
            [share, 'config', 'tracker.yaml'])),
        DeclareLaunchArgument('prior_map_path', default_value=PathJoinSubstitution(
            [share, 'maps', 'XYZI.pcd'])),
        DeclareLaunchArgument('voxel_size', default_value='',
                              description='差分体素边长 (m)，留空使用 YAML 配置'),
        OpaqueFunction(function=launch_tracker),
        Node(
            package='rviz2', executable='rviz2', output='screen',
            condition=IfCondition(LaunchConfiguration('rviz')),
            arguments=['-d', PathJoinSubstitution([share, 'config', 'tracker.rviz'])],
        ),
    ])
