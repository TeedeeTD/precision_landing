from launch import LaunchDescription
from launch_ros.actions import Node

from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    pkg_share = get_package_share_directory('precision_landing')
    detect_params_file = os.path.join(pkg_share, 'config', 'detect_params.yaml')
    control_params_file = os.path.join(pkg_share, 'config', 'control_params.yaml')



    image_bridge_node = Node(
        package='ros_gz_image',
        executable='image_bridge',
        arguments=['/world/fractal_aruco_landing/model/x500_gimbal_0/link/camera_link/sensor/camera/image'],
        remappings=[
            ('/world/fractal_aruco_landing/model/x500_gimbal_0/link/camera_link/sensor/camera/image', '/gimbal_camera')
        ],
        parameters=[{'use_sim_time': True}],
        output='screen'
    )

    clock_bridge_node = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
        output='screen'
    )

    camera_info_bridge_node = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/world/fractal_aruco_landing/model/x500_gimbal_0/link/camera_link/sensor/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo'
        ],
        remappings=[
            ('/world/fractal_aruco_landing/model/x500_gimbal_0/link/camera_link/sensor/camera/camera_info', '/gimbal_camera/camera_info')
        ],
        parameters=[{'use_sim_time': True}],
        output='screen'
    )

    detect_node = Node(
        package='precision_landing',
        executable='detect_node',
        name='detect_node',
        parameters=[
            detect_params_file,
            {
                'marker_configuration': os.path.join(
                    pkg_share,
                    'config',
                    'custom_fractal.yml'
                ),
                'use_sim_time': True,
            }
        ],
        remappings=[
            ('image_input_topic', '/gimbal_camera'),
            ('camera_info_topic', '/gimbal_camera/camera_info'),
            ('image_output_topic', '/landing/annotated_image'),
            ('poses_output_topic', '/aruco_fractal_tracker/poses'),
            ('target_output_topic', '/landing/target_camera')
        ],
        output='screen'
    )

    control_node = Node(
        package='precision_landing',
        executable='control_node',
        name='control_node',
        parameters=[
            control_params_file,
            {
                'use_sim_time': True,
                'align_yaw_to_tag': True
            }
        ],
        output='screen'
    )

    return LaunchDescription([
        image_bridge_node,
        clock_bridge_node,
        camera_info_bridge_node,
        detect_node,
        control_node
    ])
