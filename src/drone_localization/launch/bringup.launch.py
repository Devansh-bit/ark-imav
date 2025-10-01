from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch_ros.actions import Node
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    # ZED wrapper launch
    zed_share = get_package_share_directory('zed_wrapper')
    zed_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(zed_share, 'launch', 'zed_camera.launch.py')
        ),
        launch_arguments={
            'camera_model': 'zed',
            'publish_tf': 'true',
            'publish_map_tf': 'true',
            'config_path': os.path.join(
                get_package_share_directory('drone_localization'),
                'config', 'zed_params.yaml'
            )
        }.items()
    )

    # Robot Localization EKF
    ekf = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[os.path.join(
            get_package_share_directory('drone_localization'),
            'config', 'ekf.yaml'
        )]
    )

    # Static TFs (example: base_link to a lidar frame)
    static_tf_lidar = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        arguments=[
            '--x','0.0','--y','0.0','--z','0.0',
            '--roll','0.0','--pitch','0.0','--yaw','0.0',
            '--frame-id','base_link','--child-frame-id','lidar_frame'
        ],
        output='screen'
    )

    # PX4 external vision publisher (converts Odometry to VehicleVisualOdometry)
    px4_vio_pub = Node(
        package='drone_localization',
        executable='px4_vio_pub',
        name='px4_vio_pub',
        output='screen',
        parameters=[{
            'input_odom_topic': '/odometry/filtered',   # or '/zed/zed_node/odom'
            'publish_rate_hz': 30.0,
            'px4_topic': '/fmu/in/vehicle_visual_odometry'
        }]
    )

    # Area Memory helper (optional utility to save/load area file)
    area_db = Node(
        package='drone_localization',
        executable='area_db_manager',
        name='area_db_manager',
        output='screen',
        parameters=[{
            'zed_ns': '/zed/zed_node',
            'area_path': '/home/ubuntu/areas/indoor.area',
            'auto_load': True,
            'auto_save_on_shutdown': True
        }]
    )

    return LaunchDescription([
        zed_launch,
        ekf,
        static_tf_lidar,
        px4_vio_pub,
        area_db
    ])
