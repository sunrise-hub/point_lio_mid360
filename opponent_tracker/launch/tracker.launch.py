from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def launch_tracker(context):
    overrides = {
        'prior_map_path': ParameterValue(LaunchConfiguration('prior_map_path'), value_type=str),
    }
    is_red = LaunchConfiguration('isRed').perform(context)
    if is_red:
        overrides['isRed'] = is_red == 'true'
    voxel_size = LaunchConfiguration('voxel_size').perform(context)
    if voxel_size:
        overrides['extraction.voxel_size'] = float(voxel_size)
    dilation = LaunchConfiguration('background_dilation').perform(context)
    if dilation:
        overrides['extraction.background_dilation'] = int(dilation)
    return [Node(
        package='opponent_tracker', executable='opponent_tracker', output='screen',
        parameters=[LaunchConfiguration('params_file'), overrides],
    )]


def generate_launch_description():
    share = FindPackageShare('opponent_tracker')
    return LaunchDescription([
        DeclareLaunchArgument('isRed', default_value='', choices=['', 'true', 'false'],
                              description='红方 true，蓝方 false，留空使用 YAML 配置'),
        DeclareLaunchArgument('rviz', default_value='false', description='显示点云提取结果'),
        DeclareLaunchArgument('params_file', default_value=PathJoinSubstitution(
            [share, 'config', 'tracker.yaml'])),
        DeclareLaunchArgument('prior_map_path', default_value=PathJoinSubstitution(
            [share, 'maps', 'XYZI.pcd'])),
        DeclareLaunchArgument('voxel_size', default_value='',
                              description='差分体素边长 (m)，留空使用 YAML 配置'),
        DeclareLaunchArgument('background_dilation', default_value='', choices=['', '0', '1', '2'],
                              description='共用背景膨胀格数，0 关闭，留空使用 YAML 配置'),
        OpaqueFunction(function=launch_tracker),
        Node(
            package='rviz2', executable='rviz2', output='screen',
            condition=IfCondition(LaunchConfiguration('rviz')),
            arguments=['-d', PathJoinSubstitution([share, 'config', 'tracker.rviz'])],
        ),
    ])
