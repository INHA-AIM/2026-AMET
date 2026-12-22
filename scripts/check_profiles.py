"""Inspect installed ROS launch actions without starting any ROS processes."""

import importlib.util
from pathlib import Path
from unittest.mock import patch

from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument


share = Path(get_package_share_directory("amet_bringup"))
spec = importlib.util.spec_from_file_location("amet_launch", share / "launch/amet.launch.py")
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


def nodes(**args):
    context = LaunchContext()
    context.launch_configurations.update(args)
    for action in module.generate_launch_description().entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    assert context.launch_configurations["enable_motion"] == "false"
    with patch.object(module, "Node", side_effect=lambda **kw: kw):
        return {item["executable"]: item for item in module._launch_nodes(context)}


vehicle = nodes()
assert set(vehicle) == {"road_sem_node", "traffic_light_node", "camera_pose_hold",
                        "lidar_obstacle_node", "control_node"}
params = vehicle["road_sem_node"]["parameters"]
assert Path(params[0]) == share / "config/vehicle/road_sem.yaml"
assert Path(params[1]["model_path"], "model.ncnn.bin").is_file()
assert params[1]["output_topic"] == "/amet/perception/planning_lane"
assert vehicle["control_node"]["remappings"] == []
mock = nodes(profile="mock")
assert set(mock) == {"amet_mock_sensors", "perception_node", "lidar_obstacle_node", "control_node"}
assert mock["control_node"]["remappings"] == [("/cmd_vel", "/amet/mock/cmd_vel")]
for args in (dict(profile="sim"), dict(road_source="cv")):
    try:
        nodes(**args)
    except RuntimeError:
        continue
    raise AssertionError(f"unsupported launch arguments accepted: {args}")
print("Vehicle and mock launch contracts verified")
