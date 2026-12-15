from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    cfg = "/results/m01_m02_20261215/M02_amcl/m02_amcl.yaml"
    return LaunchDescription([
        Node(package="nav2_map_server", executable="map_server", name="map_server", output="screen", parameters=[cfg]),
        Node(package="nav2_amcl", executable="amcl", name="amcl", output="screen", parameters=[cfg]),
        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager", name="lifecycle_manager_localization",
             output="screen", parameters=[{"use_sim_time": False, "autostart": True, "node_names": ["map_server", "amcl"]}]),
    ])
