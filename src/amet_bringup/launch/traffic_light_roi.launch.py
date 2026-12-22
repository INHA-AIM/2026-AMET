"""Run the ROI traffic-light detector alongside 원태's, without replacing it.

By default this publishes to /traffic_light/green_flag_roi, so it can be run at
the same time as traffic_light_node and compared on the same drive.  Only pass
green_flag_topic:=/traffic_light/green_flag once the two have been watched side
by side, and only with 원태's node stopped -- two publishers on that topic would
let either one launch the car.

    ros2 launch amet_bringup traffic_light_roi.launch.py
    ros2 topic echo /traffic_light/green_flag_roi
    ros2 run rqt_image_view rqt_image_view /traffic_light/debug_roi/compressed

Re-measure the ROI on a new start box before trusting the default:

    python3 tools/perception/traffic_light/replay_traffic_light.py --locate
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    arguments = [
        DeclareLaunchArgument(
            "green_flag_topic", default_value="/traffic_light/green_flag_roi",
            description="set to /traffic_light/green_flag to actually drive on this node"),
        DeclareLaunchArgument(
            "hsv_preset", default_value="measured",
            choices=["measured", "wontae"],
            description=(
                "초록불 HSV 구간. measured=08-25 bag 실측(H 26~88 S>=150 V>=185), "
                "wontae=원태가 손으로 딴 값(H 20~78 S>=152 V>=205). 둘 다 같은 "
                "시각에 latch 하고, wontae 쪽이 조금 더 보수적이다"),
        ),
        DeclareLaunchArgument(
            "roi_preset", default_value="current",
            choices=["current", "wide", "wider"],
            description=(
                "신호등을 찾는 창. current=08-25 실측 램프 위치에 맞춘 좁은 창"
                "(기본, 오검 최소). 새 세팅에서 램프가 창을 벗어나 인식이 안 되면 "
                "wide 로 넓힌다 — 넓히면 관중석과 형광 라바콘이 같이 들어와 "
                "오검이 19 -> 48 프레임으로 는다. roi 를 직접 주면 그쪽이 이긴다"),
        ),
        DeclareLaunchArgument(
            "roi", default_value="[]",
            description="x0, y0, x1, y1 in 480x360 pixels around the start-line lamp"),
        DeclareLaunchArgument(
            "confirm_frames", default_value="2",
            description="green frames before the flag latches; 1 is faster, 2 is glitch-proof"),
        DeclareLaunchArgument(
            "publish_debug", default_value="true",
            description="publish /traffic_light/debug_roi/compressed"),
    ]
    return LaunchDescription(arguments + [
        Node(
            package="amet_perception",
            executable="traffic_light_roi_node",
            name="traffic_light_roi",
            output="screen",
            parameters=[{
                "green_flag_topic": LaunchConfiguration("green_flag_topic"),
                "roi_preset": LaunchConfiguration("roi_preset"),
                "hsv_preset": LaunchConfiguration("hsv_preset"),
                "roi": LaunchConfiguration("roi"),
                "confirm_frames": LaunchConfiguration("confirm_frames"),
                "publish_debug": LaunchConfiguration("publish_debug"),
            }],
        ),
    ])
