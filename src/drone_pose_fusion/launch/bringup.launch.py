# launch/bringup.launch.py
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    # ZED wrapper launch (uses the wrapper package’s launch file)
    zed_share = get_package_share_directory('zed_wrapper')
    zed_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(zed_share, 'launch', 'zed_camera.launch.py')),
        launch_arguments={
            'camera_model': 'zed',
            'publish_tf': 'true',
            'publish_map_tf': 'false'  # No persistence/map needed
        }.items()
    )

    # PX4 vehicle_odometry -> nav_msgs/Odometry (ENU/FLU)
    px4_conv = Node(
        package='drone_pose_fusion',
        executable='px4_odom_to_enu',
        name='px4_odom_to_enu',
        output='screen'
    )

    # Robot Localization EKF
    ekf = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[os.path.join(
            get_package_share_directory('drone_pose_fusion'),
            'config', 'ekf.yaml'
        )]
    )

    return LaunchDescription([zed_launch, px4_conv, ekf])
