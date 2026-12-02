from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node


def generate_launch_description():
    urdf_path = '/home/simonjaramilloh/ros2_ws/src/Trabajo_final/urdf/autel_evo_max.urdf'
    world_path = '/home/simonjaramilloh/ros2_ws/src/Trabajo_final/worlds/stn_500kv.sdf'

    with open(urdf_path, 'r') as infp:
        robot_desc = infp.read()

    gz_sim = ExecuteProcess(
        cmd=['gz', 'sim', '-r', world_path],
        output='screen'
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_desc,
            'use_sim_time': True
        }]
    )

    spawn_drone = Node(
        package='ros_gz_sim',
        executable='create',
        output='screen',
        arguments=[
            '-string', robot_desc,
            '-name', 'autel_evo_max',
            '-x', '0.0',
            '-y', '22.0',
            '-z', '0.5'
        ]
    )

    # Puente ROS 2 <-> Gazebo Harmonic con Sensores y Control de Inclinación
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        output='screen',
        arguments=[
            '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            '/drone/pitch_cmd@std_msgs/msg/Float64]gz.msgs.Double',
            '/drone/roll_cmd@std_msgs/msg/Float64]gz.msgs.Double',
            '/drone/gimbal_pitch_cmd@std_msgs/msg/Float64]gz.msgs.Double',
            '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            '/imu/data_raw@sensor_msgs/msg/Imu[gz.msgs.IMU',
            '/magnetometer@sensor_msgs/msg/MagneticField[gz.msgs.Magnetometer',
            '/gps/fix@sensor_msgs/msg/NavSatFix[gz.msgs.NavSat',
            '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            '/scan_top@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            '/camera_4t/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'
        ]
    )

    return LaunchDescription([
        gz_sim,
        robot_state_publisher,
        spawn_drone,
        bridge
    ])
