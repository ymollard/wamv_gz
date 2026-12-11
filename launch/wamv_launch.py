import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import SetEnvironmentVariable, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg_ros_gz_sim = FindPackageShare('ros_gz_sim')
    pkg_wamv_gz = FindPackageShare('wamv_gz')
    gz_launch_path = PathJoinSubstitution([pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py'])

    # robot_state_publisher reads the SDF directly (thanks to the sdformat_urdf plugin)
    sdf_path = os.path.join(get_package_share_directory('wamv_gz'), 'models', 'wamv', 'wamv.sdf')
    with open(sdf_path) as sdf_file:
        robot_description = sdf_file.read()
    # RViz does not know Gazebo's "model://" URIs, but knows "package://" ones
    robot_description = robot_description.replace('model://', 'package://wamv_gz/models/')

    return LaunchDescription([
        SetEnvironmentVariable(
            'GZ_SIM_RESOURCE_PATH',
            PathJoinSubstitution([pkg_wamv_gz, 'models'])
        ),
        SetEnvironmentVariable(
            'GZ_SIM_PLUGIN_PATH',
            PathJoinSubstitution([pkg_wamv_gz, 'plugins'])
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(gz_launch_path),
            launch_arguments={
                # -r: start the simulation directly (no need to click "play")
                'gz_args': ['-r ', PathJoinSubstitution([pkg_wamv_gz, 'worlds/wamv_world.sdf'])],
                'on_exit_shutdown': 'True'
            }.items(),
        ),
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            # '@' = both directions, '[' = Gazebo -> ROS only
            arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
                       '/model/wamv/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
                       '/world/wamv_world/model/wamv/joint_state@sensor_msgs/msg/JointState[gz.msgs.Model',
                       '/world/wamv_world/model/wamv/link/wamv/imu_wamv_link/sensor/imu_wamv_sensor/imu@sensor_msgs/msg/Imu@gz.msgs.IMU',
                       '/world/wamv_world/model/wamv/link/wamv/gps_wamv_link/sensor/navsat/navsat@sensor_msgs/msg/NavSatFix@gz.msgs.NavSat',
                       '/model/wamv/odometry@nav_msgs/msg/Odometry@gz.msgs.Odometry',
                       '/model/wamv/joint/left_engine_propeller_joint/cmd_thrust@std_msgs/msg/Float64@gz.msgs.Double',
                       '/model/wamv/joint/right_engine_propeller_joint/cmd_thrust@std_msgs/msg/Float64@gz.msgs.Double',
                       '/debug/wind/speed@std_msgs/msg/Float32@gz.msgs.Float',
                       '/debug/wind/direction@std_msgs/msg/Float32@gz.msgs.Float',
                       '/world/wamv_world/model/wamv/link/wamv/base_link/sensor/front_camera_sensor/image@sensor_msgs/msg/Image@gz.msgs.Image',
                       '/world/wamv_world/model/wamv/link/wamv/base_link/sensor/front_camera_sensor/camera_info@sensor_msgs/msg/CameraInfo@gz.msgs.CameraInfo',
                       '/world/wamv_world/model/wamv/link/wamv/base_link/sensor/lidar_wamv_sensor/scan@sensor_msgs/msg/LaserScan@gz.msgs.LaserScan',
                       '/world/wamv_world/model/wamv/link/wamv/base_link/sensor/lidar_wamv_sensor/scan/points@sensor_msgs/msg/PointCloud2@gz.msgs.PointCloudPacked',
                       ],
            remappings=[
                # TF map -> wamv/base_link from the Gazebo OdometryPublisher
                ('/model/wamv/tf', '/tf'),
                ('/world/wamv_world/model/wamv/joint_state', '/joint_states'),
                ('/world/wamv_world/model/wamv/link/wamv/imu_wamv_link/sensor/imu_wamv_sensor/imu',
                 '/wamv/sensors/imu/imu/data'),
                ('/world/wamv_world/model/wamv/link/wamv/gps_wamv_link/sensor/navsat/navsat',
                 '/wamv/sensors/gps/gps/fix'),
                ('/model/wamv/joint/left_engine_propeller_joint/cmd_thrust',
                 '/wamv/thrusters/left/thrust'),
                ('/model/wamv/joint/right_engine_propeller_joint/cmd_thrust',
                 '/wamv/thrusters/right/thrust'),
                ('/model/wamv/odometry', '/wamv/ground_truth/odometry'),
                ('/world/wamv_world/model/wamv/link/wamv/base_link/sensor/front_camera_sensor/image',
                 '/wamv/sensors/camera/front/image'),
                ('/world/wamv_world/model/wamv/link/wamv/base_link/sensor/front_camera_sensor/camera_info',
                 '/wamv/sensors/camera/front/camera_info'),
                ('/world/wamv_world/model/wamv/link/wamv/base_link/sensor/lidar_wamv_sensor/scan',
                 '/wamv/sensors/front_lidar/scan'),
                ('/world/wamv_world/model/wamv/link/wamv/base_link/sensor/lidar_wamv_sensor/scan/points',
                 '/wamv/sensors/front_lidar/points'),
            ],
            output='screen'
        ),
        # TF wamv/base_link -> all the other links (engines, propellers, GPS, IMU...)
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
            output='screen'
        ),
        # Camera and lidar are not links but sensors placed on base_link:
        # same position as their <pose> in wamv.sdf
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            arguments=['--x', '0.75', '--y', '0.1', '--z', '1.5', '--pitch', '0.261799',
                       '--frame-id', 'wamv/base_link', '--child-frame-id', 'wamv/front_camera_sensor'],
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            arguments=['--x', '0.7', '--y', '0', '--z', '1.8',
                       '--frame-id', 'wamv/base_link', '--child-frame-id', 'wamv/lidar_wamv_sensor'],
        ),
    ])
