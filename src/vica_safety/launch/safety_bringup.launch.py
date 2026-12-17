from launch import LaunchDescription
from launch.actions import SetEnvironmentVariable
from launch_ros.actions import Node


def generate_launch_description():
    """Start the independent VICA software safety layer without the motor."""
    return LaunchDescription([
        SetEnvironmentVariable("RCUTILS_COLORIZED_OUTPUT", "1"),
        Node(
            package="vica_safety",
            executable="emergency_stop_node",
            name="emergency_stop_node",
            output="screen",
            parameters=[{
                "input_mode": "can_f1",
                "can_iface": "can1",
                "driver_response_id": 0x701,
                # F1 원본 줄(초당 5줄)은 끈다. 하루 로그의 40 %를 차지해 진짜 경고가 묻혔다
                # (2026-12-15). 누름·해제·원인·CAN 오류는 이 값과 무관하게 그대로 남는다.
                # 원본이 필요하면 True 로 바꿔 다시 띄운다.
                "log_f1_frames": False,
            }],
        ),
        Node(
            package="vica_safety",
            executable="safety_supervisor_node",
            name="safety_supervisor_node",
            output="screen",
        ),
        Node(
            package="vica_safety",
            executable="app_emergency_node",
            name="app_emergency_node",
            output="screen",
        ),
    ])
