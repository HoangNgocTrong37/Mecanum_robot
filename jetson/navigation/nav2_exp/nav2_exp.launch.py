"""Launch RPLIDAR (/scan_raw), RF2O (/scan_raw -> /odom_lidar), scan_gate (/scan_raw -> /scan),
map_server, AMCL (OmniMotionModel), planner_server, controller_server, bt_navigator."""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    cfg = "/results/nav2_exp_20261215/nav2_exp.yaml"
    return LaunchDescription([
        Node(package="tf2_ros", executable="static_transform_publisher", name="base_to_laser",
             arguments=["--x", "0.06", "--y", "0", "--z", "0.165",
                        "--yaw", "3.141592653589793", "--pitch", "0", "--roll", "0",
                        "--frame-id", "base_link", "--child-frame-id", "laser"]),
        Node(package="rplidar_ros", executable="rplidar_node", name="rplidar_node",
             parameters=[{"serial_port": "/dev/rplidar", "serial_baudrate": 115200,
                          "frame_id": "laser", "angle_compensate": True, "scan_mode": "Sensitivity"}],
             remappings=[("scan", "/scan_raw")], output="screen"),
        Node(package="rf2o_laser_odometry", executable="rf2o_laser_odometry_node", name="rf2o_laser_odometry",
             parameters=[{"laser_scan_topic": "/scan_raw", "odom_topic": "/odom_lidar",
                          "publish_tf": True, "base_frame_id": "base_link", "odom_frame_id": "odom",
                          "init_pose_from_topic": "", "freq": 10.0}], output="screen"),
        Node(package="nav2_map_server", executable="map_server", name="map_server",
             parameters=[cfg], output="screen"),
        Node(package="nav2_amcl", executable="amcl", name="amcl",
             parameters=[cfg], output="screen"),
        Node(package="nav2_planner", executable="planner_server", name="planner_server",
             parameters=[cfg], output="screen"),
        Node(package="nav2_controller", executable="controller_server", name="controller_server",
             parameters=[cfg], remappings=[("cmd_vel", "/nav2_follow_cmd")], output="screen"),
        Node(package="nav2_bt_navigator", executable="bt_navigator", name="bt_navigator",
             parameters=[{
                 "global_frame": "map", "robot_base_frame": "base_link",
                 "odom_topic": "/odom_lidar", "transform_tolerance": 0.4,
                 "default_nav_to_pose_bt_xml": "/results/replan_to_pose.xml",
                 "default_nav_through_poses_bt_xml": "/results/replan_to_pose.xml",
                 "plugin_lib_names": [
                     "nav2_compute_path_to_pose_action_bt_node",
                     "nav2_follow_path_action_bt_node",
                     "nav2_rate_controller_bt_node",
                     "nav2_pipeline_sequence_bt_node",
                     "nav2_recovery_node_bt_node",
                 ],
             }], output="screen"),
        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager",
             name="lifecycle_manager_nav2_exp",
             parameters=[{
                 "use_sim_time": False, "autostart": True,
                 "node_names": ["map_server", "amcl", "planner_server", "controller_server", "bt_navigator"],
             }], output="screen"),
    ])
