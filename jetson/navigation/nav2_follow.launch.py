"""Start the isolated controller and the single-goal replanning navigator."""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(package='nav2_controller', executable='controller_server',
             name='controller_server', parameters=['/results/nav2_follow.yaml'],
             remappings=[('cmd_vel', '/nav2_follow_cmd')], output='screen'),
        Node(package='nav2_bt_navigator', executable='bt_navigator', name='bt_navigator',
             parameters=[{
                 'global_frame': 'map',
                 'robot_base_frame': 'base_link',
                 'odom_topic': '/odom_lidar',
                 'transform_tolerance': 0.4,
                 'default_nav_to_pose_bt_xml': '/results/replan_to_pose.xml',
                 'default_nav_through_poses_bt_xml': '/results/replan_to_pose.xml',
                 'plugin_lib_names': [
                     'nav2_compute_path_to_pose_action_bt_node',
                     'nav2_follow_path_action_bt_node',
                     'nav2_rate_controller_bt_node',
                     'nav2_pipeline_sequence_bt_node',
                     'nav2_recovery_node_bt_node',
                 ],
             }], output='screen'),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_follow', parameters=[{
                 'autostart': True,
                 'node_names': ['controller_server', 'bt_navigator'],
             }], output='screen'),
    ])
