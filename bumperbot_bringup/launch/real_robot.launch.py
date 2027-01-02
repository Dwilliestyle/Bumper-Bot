import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    use_slam = LaunchConfiguration("use_slam")
    use_visual_slam = LaunchConfiguration("use_visual_slam")
    use_3d_map = LaunchConfiguration("use_3d_map")

    use_slam_arg = DeclareLaunchArgument(
        "use_slam",
        default_value="false",
        description="Map with the lidar (slam_toolbox)"
    )

    use_visual_slam_arg = DeclareLaunchArgument(
        "use_visual_slam",
        default_value="false",
        description="Map with the stereo camera (RTAB-Map)"
    )

    use_camera_arg = DeclareLaunchArgument(
        "use_camera", default_value="false",
        description="Start the stereo camera"
    )
    use_3d_map_arg = DeclareLaunchArgument(
        "use_3d_map", default_value="false",
        description="Build a 3D point cloud map (also starts the stereo camera)"
    )
    use_ekf_arg = DeclareLaunchArgument(
        "use_ekf", default_value="true",
        description="Start the EKF for local localization"
    )

    # True only when NEITHER kind of SLAM is running -> use the saved map + AMCL.
    # Only one node may publish map -> odom, so localization and both SLAMs
    # must never run together.
    no_slam = PythonExpression([
        "not ('", use_slam, "'.lower() == 'true' or '",
        use_visual_slam, "'.lower() == 'true')"
    ])

    # Lidar SLAM wins if both are set by mistake, so they never run together
    lidar_slam_only = PythonExpression([
        "'", use_slam, "'.lower() == 'true'"
    ])
    visual_slam_only = PythonExpression([
        "'", use_visual_slam, "'.lower() == 'true' and '",
        use_slam, "'.lower() != 'true'"
    ])

    # The 3D map needs the camera, so it starts the camera by itself
    start_camera = PythonExpression([
        "'", LaunchConfiguration("use_camera"), "'.lower() == 'true' or '",
        use_3d_map, "'.lower() == 'true'"
    ])
    # Stereo SLAM already rectifies the images and makes its own 3D map
    start_3d_map = PythonExpression([
        "'", use_3d_map, "'.lower() == 'true' and '",
        use_visual_slam, "'.lower() != 'true'"
    ])

    hardware_interface = IncludeLaunchDescription(
        os.path.join(
            get_package_share_directory("bumperbot_firmware"),
            "launch",
            "hardware_interface.launch.py"
        ),
    )

    stereo_camera = IncludeLaunchDescription(
        os.path.join(
            get_package_share_directory("bumperbot_vision"),
            "launch",
            "stereo_camera.launch.py"
        ),
        condition=IfCondition(start_camera),
    )

    # Left + right images -> calibrated color point cloud on /camera/points
    stereo_points = IncludeLaunchDescription(
        os.path.join(
            get_package_share_directory("bumperbot_vision"),
            "launch",
            "stereo_vision.launch.py"
        ),
        condition=IfCondition(start_3d_map),
    )

    # Stitches the point clouds together into /merged_cloud
    depth_reconstruction = Node(
        package="bumperbot_mapping",
        executable="depth_reconstruction.py",
        name="depth_reconstruction",
        output="screen",
        remappings=[("point_cloud", "/camera/points")],
        condition=IfCondition(start_3d_map),
    )

    laser_driver = Node(
        package="rplidar_ros",
        executable="rplidar_composition",
        name="rplidar_node",
        parameters=[os.path.join(
            get_package_share_directory("bumperbot_bringup"),
            "config",
            "rplidar_a1.yaml"
        )],
        output="screen"
    )

    controller = IncludeLaunchDescription(
        os.path.join(
            get_package_share_directory("bumperbot_controller"),
            "launch",
            "controller.launch.py"
        ),
        launch_arguments={
            "use_simple_controller": "False",
            "use_python": "False",
            "use_sim_time": "False"
        }.items(),
    )

    joystick = IncludeLaunchDescription(
        os.path.join(
            get_package_share_directory("bumperbot_controller"),
            "launch",
            "joystick_teleop.launch.py"
        ),
        launch_arguments={
            "use_sim_time": "False"
        }.items()
    )

    localization = IncludeLaunchDescription(
        os.path.join(
            get_package_share_directory("bumperbot_localization"),
            "launch",
            "global_localization.launch.py"
        ),
        launch_arguments={"use_sim_time": "False"}.items(),
        condition=IfCondition(no_slam)
    )

    local_localization = IncludeLaunchDescription(
        os.path.join(
            get_package_share_directory("bumperbot_localization"),
            "launch",
            "local_localization.launch.py"
        ),
        launch_arguments={"use_sim_time": "False"}.items(),
        condition=IfCondition(LaunchConfiguration("use_ekf")),
    )

    slam = IncludeLaunchDescription(
        os.path.join(
            get_package_share_directory("bumperbot_mapping"),
            "launch",
            "slam.launch.py"
        ),
        launch_arguments={"use_sim_time": "False"}.items(),
        condition=IfCondition(lidar_slam_only)
    )

    # Stereo RTAB-Map. Same launch file as the simulation, but with real time.
    visual_slam = IncludeLaunchDescription(
        os.path.join(
            get_package_share_directory("bumperbot_mapping"),
            "launch",
            "visual_slam.launch.py"
        ),
        launch_arguments={"use_sim_time": "False"}.items(),
        condition=IfCondition(visual_slam_only)
    )

    navigation = IncludeLaunchDescription(
        os.path.join(
            get_package_share_directory("bumperbot_navigation"),
            "launch",
            "navigation.launch.py"
        ),
        launch_arguments={"use_sim_time": "False"}.items(),
    )

    # Wheel odometry publishes wheel_odom -> base_footprint, but AMCL and Nav2
    # need odom. Join them, except when stereo SLAM publishes odom itself.

    odom_link = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="odom_to_wheel_odom",
        arguments=["--frame-id", "odom", "--child-frame-id", "wheel_odom"],
        condition=UnlessCondition(visual_slam_only),
    )

    return LaunchDescription([
        use_slam_arg,
        use_visual_slam_arg,
        use_camera_arg,
        use_3d_map_arg,
        use_ekf_arg,
        hardware_interface,
        stereo_camera,
        stereo_points,
        depth_reconstruction,
        laser_driver,
        controller,
        odom_link,
        joystick,
        localization,
        local_localization,
        slam,
        visual_slam,
        navigation,
    ])