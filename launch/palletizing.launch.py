from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
import os

def generate_launch_description():
    pkg_share = get_package_share_directory('ur3_palletizing')
    cfg = os.path.join(pkg_share, 'config', 'palletizing.yaml')

    node = Node(
        package='ur3_palletizing',
        executable='palletizing_node',
        name='palletizing_node',
        output='screen',
        parameters=[{
            'config_file': cfg,
            'csv_log_path': '/tmp/palletizing_log.csv',
            'home_pose': [0.0, 0.30, 0.20],
            'feed_pose': [0.20, 0.30, 0.10],
            'planner_id': 'RRTConnectkConfigDefault',
        }]
    )
    return LaunchDescription([node])
