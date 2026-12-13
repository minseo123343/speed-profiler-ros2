from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='speed_profiler',
            executable='speed_profiler_node',
            name='speed_profiler',
            output='screen',
            parameters=[{
                'a_lat_max': 3.0,        # 최대 횡가속도 [m/s^2]
                'a_lon_accel_max': 3.0,  # 최대 가속도 [m/s^2]
                'a_lon_decel_max': 5.0,  # 최대 감속도 [m/s^2]
                'v_max': 5.0,            # 최고 속도 [m/s]
                'epsilon_kappa': 1e-6,   # 곡률 0 나눗셈 방지
            }]
        )
    ])
