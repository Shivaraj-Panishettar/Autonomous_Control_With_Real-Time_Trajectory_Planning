from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    rgb_topic = LaunchConfiguration('rgb_topic')
    depth_topic = LaunchConfiguration('depth_topic')
    detections_topic = LaunchConfiguration('detections_topic')
    avoidance_vis_topic = LaunchConfiguration('avoidance_vis_topic')
    steering_topic = LaunchConfiguration('steering_topic')
    throttle_topic = LaunchConfiguration('throttle_topic')
    brake_topic = LaunchConfiguration('brake_topic')
    indicator_topic = LaunchConfiguration('indicator_topic')
    distance_threshold = LaunchConfiguration('distance_threshold')
    max_steering_angle = LaunchConfiguration('max_steering_angle')
    cruise_speed = LaunchConfiguration('cruise_speed')

    return LaunchDescription([
        DeclareLaunchArgument(
            'rgb_topic',
            default_value='/camera/camera/color/image_raw',
            description='RGB image topic for detection node.'
        ),
        DeclareLaunchArgument(
            'depth_topic',
            default_value='/camera/camera/depth/image_rect_raw',
            description='Depth image topic for detection and avoidance nodes.'
        ),
        DeclareLaunchArgument(
            'detections_topic',
            default_value='/object_detection/detections',
            description='Topic where detection metadata is published.'
        ),
        DeclareLaunchArgument(
            'avoidance_vis_topic',
            default_value='/object_avoidance/visualization',
            description='Topic where avoidance visualization is published.'
        ),
        DeclareLaunchArgument(
            'steering_topic',
            default_value='/dbw/auto/cmd_steer',
            description='Steering command topic.'
        ),
        DeclareLaunchArgument(
            'throttle_topic',
            default_value='/dbw/auto/cmd_vel',
            description='Throttle / speed command topic.'
        ),
        DeclareLaunchArgument(
            'brake_topic',
            default_value='/dbw/auto/brake',
            description='Brake command topic.'
        ),
        DeclareLaunchArgument(
            'indicator_topic',
            default_value='/dbw/auto/indicator',
            description='Indicator / turn signal topic.'
        ),
        DeclareLaunchArgument(
            'distance_threshold',
            default_value='3.0',
            description='Minimum distance in meters before stopping.'
        ),
        DeclareLaunchArgument(
            'max_steering_angle',
            default_value='0.5',
            description='Max steering angle (radians) for avoidance.'
        ),
        DeclareLaunchArgument(
            'cruise_speed',
            default_value='2.0',
            description='Nominal speed command when path is clear.'
        ),

        Node(
            package='object_detection_pkg',
            executable='object_detection_node',
            name='object_detection_node',
            output='screen',
        ),
        Node(
            package='object_detection_pkg',
            executable='object_avoidance_node',
            name='object_avoidance_node',
            output='screen',
            parameters=[{
                'distance_threshold': distance_threshold,
                'max_steering_angle': max_steering_angle,
                'cruise_speed': cruise_speed,
            }]
        ),
        Node(
            package='object_detection_pkg',
            executable='object_monitor_gui',
            name='object_monitor_gui',
            output='screen',
            parameters=[{
                'rgb_topic': LaunchConfiguration('rgb_topic'),
                'depth_topic': LaunchConfiguration('depth_topic'),
                'detections_topic': LaunchConfiguration('detections_topic'),
                'avoidance_topic': LaunchConfiguration('avoidance_vis_topic'),
                'steering_topic': LaunchConfiguration('steering_topic'),
                'throttle_topic': LaunchConfiguration('throttle_topic'),
                'brake_topic': LaunchConfiguration('brake_topic'),
                'indicator_topic': LaunchConfiguration('indicator_topic'),
            }]
        ),
    ])

